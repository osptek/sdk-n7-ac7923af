#include "lcd_driver.h"
#include "lcd_config.h"

#if TCFG_LCD_MIPI_CO5300_262x928_ROTATE_270

#include "generic/typedef.h"
#include "asm/dsi.h"
#include "asm/dsi_api.h"
#include "gpio.h"

#define CO5300_LCD_W                 LCD_W
#define CO5300_LCD_H                 LCD_H
#define CO5300_LCD_ID                LCD_ID

#define CO5300_PANEL_HACT_PIXEL        262
/* CO6300 面板 GRAM 的有效窗口为 X=4..265；结束地址随宽度自动同步。 */
#define CO5300_PANEL_X_OFFSET          4
#define CO5300_PANEL_X_END             (CO5300_PANEL_X_OFFSET + \
                                        CO5300_PANEL_HACT_PIXEL - 1)
/* 这是 262 宽本地 framebuffer 内的坐标，不是面板 GRAM 的列偏移。 */
#define CO5300_FRAMEBUFFER_X_OFFSET    0
#define CO5300_TARGET_XRES             CO5300_LCD_W
#define CO5300_TARGET_YRES             CO5300_LCD_H

#define CO5300_OUTPUT_ROTATE            ROTATE_270
#define CO5300_LCD_LOGO                 "MIPI_262x928_CO5300_ROTATE270"

#if CO5300_PANEL_X_END > 0xffff
#error "CO5300 DCS X window exceeds the 16-bit column address"
#endif

/*
 * 实物主控为 CO6300；暂时沿用现有 CO5300 驱动注册名，避免扩大切屏改动。
 * 下列 FE90/FE40 私有寄存器来自该屏厂家初始化代码，属于正式初始化参数。
 */
static const u8 co5300_init_cmd_list[] = {
    _W, DELAY(0),   PACKET_DCS, SIZE(2), 0xFE, 0x20,
    _W, DELAY(0),   PACKET_DCS, SIZE(2), 0xF4, 0x5A,
    _W, DELAY(0),   PACKET_DCS, SIZE(2), 0xF5, 0x59,
    _W, DELAY(0),   PACKET_DCS, SIZE(2), 0xFE, 0x80,
    _W, DELAY(0),   PACKET_DCS, SIZE(2), 0x03, 0x00,
    _W, DELAY(0),   PACKET_DCS, SIZE(2), 0xFE, 0x90,
    _W, DELAY(0),   PACKET_DCS, SIZE(2), 0x17, 0x00,
    _W, DELAY(0),   PACKET_DCS, SIZE(2), 0xFE, 0x90,
    _W, DELAY(0),   PACKET_DCS, SIZE(2), 0x4E, 0x00,
    _W, DELAY(0),   PACKET_DCS, SIZE(2), 0xFE, 0x40,
    _W, DELAY(0),   PACKET_DCS, SIZE(2), 0x54, 0xAF,

    _W, DELAY(0),   PACKET_DCS, SIZE(2), 0xFE, 0x00,
    _W, DELAY(0),   PACKET_DCS, SIZE(2), 0x35, 0x00,
    _W, DELAY(0),   PACKET_DCS, SIZE(2), 0x3A, 0x55, /* RGB565 */
    _W, DELAY(0),   PACKET_DCS, SIZE(2), 0x53, 0x20,
    _W, DELAY(0),   PACKET_DCS, SIZE(2), 0x51, 0xFF,
    _W, DELAY(0),   PACKET_DCS, SIZE(2), 0x63, 0xFF,
    /* 原生 262 列窗口整体右移 4：起点 4，结束地址同步为 265。 */
    _W, DELAY(0),   PACKET_DCS, SIZE(5), 0x2A,
        (CO5300_PANEL_X_OFFSET >> 8) & 0xff, CO5300_PANEL_X_OFFSET & 0xff,
        (CO5300_PANEL_X_END >> 8) & 0xff, CO5300_PANEL_X_END & 0xff,
    _W, DELAY(0),   PACKET_DCS, SIZE(5), 0x2B, 0x00, 0x00, 0x03, 0x9F, /* Y: 0..927 */
    _W, DELAY(120), PACKET_DCS, SIZE(1), 0x11,
    _W, DELAY(0),   PACKET_DCS, SIZE(1), 0x29,
};

/* 该模组当前使用的正式 RGB565 视频时序。 */
#define CO5300_LANE_RATE_MHZ          300
#define CO5300_BPP                    16

#define CO5300_VSA_LINE               4
#define CO5300_VBP_LINE               8
#define CO5300_VACT_LINE              928
#define CO5300_VFP_LINE               8

#define CO5300_HSA_PIXEL              4
#define CO5300_HBP_PIXEL              32
#define CO5300_HACT_PIXEL             CO5300_PANEL_HACT_PIXEL
#define CO5300_HFP_PIXEL              32

/*
 * 杰里 DSI 的 HSA 寄存器填写的是扣除 10 字节包开销后的长度。
 * 4 像素 RGB565 只有 8 字节，直接套 SDK 公式会下溢成 65534；钳位到 0
 * 表示采用控制器可表达的最短 HSA，避免首次点屏被错误的超长行同步阻塞。
 */
#define CO5300_HSA_PAYLOAD_BYTES \
    ((((CO5300_BPP * CO5300_HSA_PIXEL) / 8) > 10) ? \
     (((CO5300_BPP * CO5300_HSA_PIXEL) / 8) - 10) : 0)

REGISTER_MIPI_DEVICE_BEGIN(mipi_co5300_262x928_dev) = {
    .info = {
        .test_mode       = false,

        /* LVGL 输出 928x262，底层旋转后形成原生 262x928 物理帧。 */
        .x               = CO5300_FRAMEBUFFER_X_OFFSET,
        .y               = 0,
        .xres            = CO5300_LCD_W,
        .yres            = CO5300_LCD_H,
        .target_xres     = CO5300_TARGET_XRES,
        .target_yres     = CO5300_TARGET_YRES,
        .interpolation_en = 0,

        .test_mode_color = 0x0000ff,
        .bg_color        = 0x000000,
        .format          = FORMAT_RGB565,
        .len             = LEN_256,
        .interlaced_mode = INTERLACED_NONE,
        .rotate          = CO5300_OUTPUT_ROTATE,

        .adjust = {
            .r_gain          = 1.0,
            .g_gain          = 1.0,
            .b_gain          = 1.0,
            .bright_gain     = 1.0,
            .contrast_gain   = 1.0,
            .saturation_gain = 1.0,
            .mean            = 128,
            .angle           = 0,
            .mode            = 0,
        },

        .in_rbs    = false,
        .out_rbs   = TCFG_LCD_MIPI_CO5300_262X928_OUT_RBS,
        .in_fmt    = TCFG_LCD_INPUT_FORMAT,
        .out_fmt   = LCD_OUT_RGB565,
        .dither_en = false,
        .in_bt601  = false,
        .out_bt601 = false,
    },

    /*
     * 官方 1-lane 转接法：物理 D1P/N 承担逻辑 D0，物理 D2P/N 承担 CLK。
     * x0..x4 对应芯片的五组物理 MIPI 差分对，而不是逻辑 Lane 编号。
     */
    .lane_mapping = {
        .x0_lane = MIPI_LANE_DIS,
        .x1_lane = MIPI_LANE_EN | MIPI_LANE_D0,
        .x2_lane = MIPI_LANE_EN | MIPI_LANE_CLK,
        .x3_lane = MIPI_LANE_DIS,
        .x4_lane = MIPI_LANE_DIS,
    },

    .video_timing = {
        .video_mode = VIDEO_STREAM_VIDEO,
        .sync_mode  = SYNC_PULSE_MODE,
        .color_mode = COLOR_FORMAT_RGB565,
        .pixel_type = PIXEL_RGB565_VIDEO,
        .virtual_ch = 0,
        .hs_eotp_en = true,

        .dsi_vdo_vsa_v  = CO5300_VSA_LINE,
        .dsi_vdo_vbp_v  = CO5300_VBP_LINE,
        .dsi_vdo_vact_v = CO5300_VACT_LINE,
        .dsi_vdo_vfp_v  = CO5300_VFP_LINE,

        .dsi_vdo_hsa_v  = CO5300_HSA_PAYLOAD_BYTES,
        .dsi_vdo_hbp_v  = ((CO5300_BPP * CO5300_HBP_PIXEL) / 8) - 10,
        .dsi_vdo_hact_v = ((CO5300_BPP * CO5300_HACT_PIXEL) / 8),
        .dsi_vdo_hfp_v  = ((CO5300_BPP * CO5300_HFP_PIXEL) / 8) - 6,

        .dsi_vdo_bllp0_v = ((CO5300_BPP *
                              (CO5300_HBP_PIXEL + CO5300_HACT_PIXEL + CO5300_HFP_PIXEL) / 8) - 10),
        .dsi_vdo_bllp1_v = ((CO5300_BPP * CO5300_HACT_PIXEL) / 8),
    },

    .timing = {
        .tval_lpx   = ((80 * CO5300_LANE_RATE_MHZ / 1000) / 2 - 1),
        .tval_wkup  = ((100000 * CO5300_LANE_RATE_MHZ / 1000) / 8 - 1),
        .tval_c_pre = ((40 * CO5300_LANE_RATE_MHZ / 1000) / 2 - 1),
        .tval_c_sot = ((300 * CO5300_LANE_RATE_MHZ / 1000) / 2 - 1),
        .tval_c_eot = ((100 * CO5300_LANE_RATE_MHZ / 1000) / 2 - 1),
        .tval_c_brk = ((150 * CO5300_LANE_RATE_MHZ / 1000) / 2 - 1),
        .tval_d_pre = ((60 * CO5300_LANE_RATE_MHZ / 1000) / 2 - 1),
        .tval_d_sot = ((160 * CO5300_LANE_RATE_MHZ / 1000) / 2 - 1),
        .tval_d_eot = ((100 * CO5300_LANE_RATE_MHZ / 1000) / 2 - 1),
        .tval_d_brk = ((150 * CO5300_LANE_RATE_MHZ / 1000) / 2 - 1),
        .tval_c_rdy = 400,
    },

    .pll4 = {
        .pll_freq = CO5300_LANE_RATE_MHZ,
    },

    .cmd_list      = co5300_init_cmd_list,
    .cmd_list_item = sizeof(co5300_init_cmd_list),
    .debug_mode    = true,
},
REGISTER_MIPI_DEVICE_END()

static int co5300_262x928_init(struct lcd_board_cfg *bd_cfg)
{
    int lcd_reset = bd_cfg->lcd_io.lcd_reset;

    puts("CO5300 262x928 RGB565 1-lane init, DCS X window=4..265...\n");

    /* board_early_init 已完成 VCI 上电等待；此处再次确保板级 VCI_EN 保持高电平。 */
    gpio_direction_output(TCFG_LCD_VCI_EN_IO, 1);

    if (lcd_reset != -1) {
        /* 模组低有效复位：高 5 ms -> 低 10 ms -> 高 120 ms。 */
        gpio_direction_output(lcd_reset, 1);
        msleep(5);
        gpio_direction_output(lcd_reset, 0);
        msleep(10);
        gpio_direction_output(lcd_reset, 1);
        msleep(120);
    }
    return 0;
}

static void co5300_backlight_ctrl(struct lcd_board_cfg *bd_cfg, u8 on)
{
    (void)bd_cfg;

    /* AMOLED 亮度由初始化表中的 DCS 0x51=0xFF 设置。 */
    (void)on;
}

static int co5300_check_id(struct lcd_board_cfg *bd_cfg)
{
    /* 模组使用板级指定的初始化表。 */
    (void)bd_cfg;
    return 0;
}

REGISTER_LCD_DEVICE_DRIVE(co5300_262x928_lcd) = {
    .logo           = CO5300_LCD_LOGO,
    .id             = CO5300_LCD_ID,
    .type           = LCD_MIPI,
    .dev            = &mipi_co5300_262x928_dev,
    .init           = co5300_262x928_init,
    .bl_ctrl        = co5300_backlight_ctrl,
    .check          = co5300_check_id,
    .send_init_code = NULL, /* lcd_driver 自动发送上面的 MIPI DCS 初始化表。 */
};

#endif /* CO5300 262x928 ROTATE_270 */
