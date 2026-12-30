#include "lcd_config.h"
#include "tp_driver.h"
#include "device/gpio.h"
#include "iic.h"

#if TCFG_TP_CST3530_ENABLE

#if TCFG_DEMO_AXP2101_ENABLE
#include "demo_pmu.h"
#define CST_BUS_LOCK() demo_iic0_lock(NULL)
#define CST_BUS_UNLOCK() demo_iic0_unlock(NULL)
#else
#define CST_BUS_LOCK() ((void)0)
#define CST_BUS_UNLOCK() ((void)0)
#endif

#define LOG_TAG_CONST       TP
#define LOG_TAG             "[TP]"
#define LOG_ERROR_ENABLE
#define LOG_INFO_ENABLE
#include "debug.h"
#undef  _LOG_TAG
#define _LOG_TAG "[TP]CST3530>"

/* CST3530/HYN cst66xx：7 位主模式地址 0x58，杰里 IIC API 使用 8 位地址。 */
#define CST3530_ADDR                       0xB0
#define CST3530_POLLING_XY_TIME_MS         20
#define CST3530_RELEASE_TIMEOUT_MS         80
#define CST3530_MAX_POINTS                 5
#define CST3530_FIRST_REPORT_SIZE          9
#define CST3530_POINT_DATA_SIZE            5
#define CST3530_DEBUG_MOVE_STEP_PX          8

#ifndef TCFG_TP_CST3530_DEBUG_LOG_ENABLE
#define TCFG_TP_CST3530_DEBUG_LOG_ENABLE    0
#endif

static const u8 cst3530_cmd_report[]       = {0xD0, 0x07, 0x00, 0x00};
static const u8 cst3530_cmd_report_done[]  = {0xD0, 0x00, 0x02, 0xAB};
static const u8 cst3530_cmd_info[]         = {0xD0, 0x03, 0x00, 0x00};
static const u8 cst3530_cmd_disable_lp[]   = {0xD0, 0x00, 0x04, 0x00};
static const u8 cst3530_cmd_normal_0[]     = {0xD0, 0x00, 0x00, 0x00};
static const u8 cst3530_cmd_normal_1[]     = {0xD0, 0x00, 0x0C, 0x00};
static const u8 cst3530_cmd_normal_2[]     = {0xD0, 0x00, 0x01, 0x00};
static const u8 cst3530_cmd_sleep[]        = {0xD0, 0x00, 0x22, 0xAB};

static void *cst3530_iic;
static void (*cst3530_data_ready)(void);
static u16 cst3530_timer_id;
static u16 cst3530_chip_x_res;
static u16 cst3530_chip_y_res;
static u16 cst3530_panel_x_res;
static u16 cst3530_panel_y_res;
static u16 cst3530_last_x;
static u16 cst3530_last_y;
static u16 cst3530_last_raw_x;
static u16 cst3530_last_raw_y;
static u32 cst3530_last_active_ms;
static u8 cst3530_touch_active;
static u8 cst3530_swap_x_y;
static u8 cst3530_x_mirror;
static u8 cst3530_y_mirror;
#if TCFG_TP_CST3530_DEBUG_LOG_ENABLE
static u16 cst3530_last_log_raw_x;
static u16 cst3530_last_log_raw_y;
#endif

static int cst3530_iic_send(const u8 *buf, u16 len)
{
    int ret = 0;
    u16 i;

    if (!cst3530_iic || !buf || !len) {
        return -EINVAL;
    }

    CST_BUS_LOCK();
    dev_ioctl(cst3530_iic, IOCTL_IIC_START, 0);
    if (dev_ioctl(cst3530_iic, IOCTL_IIC_TX_BYTE_WITH_START_BIT, CST3530_ADDR)) {
        ret = -EIO;
        goto __exit;
    }

    for (i = 0; i + 1 < len; ++i) {
        if (dev_ioctl(cst3530_iic, IOCTL_IIC_TX_BYTE, buf[i])) {
            ret = -EIO;
            goto __exit;
        }
    }
    if (dev_ioctl(cst3530_iic, IOCTL_IIC_TX_BYTE_WITH_STOP_BIT, buf[len - 1])) {
        ret = -EIO;
    }

__exit:
    dev_ioctl(cst3530_iic, IOCTL_IIC_STOP, 0);
    CST_BUS_UNLOCK();
    return ret;
}

static int cst3530_iic_receive(u8 *buf, u16 len)
{
    int ret = 0;
    u16 i;

    if (!cst3530_iic || !buf || !len) {
        return -EINVAL;
    }

    CST_BUS_LOCK();
    dev_ioctl(cst3530_iic, IOCTL_IIC_START, 0);
    if (dev_ioctl(cst3530_iic, IOCTL_IIC_TX_BYTE_WITH_START_BIT, CST3530_ADDR + 1)) {
        ret = -EIO;
        goto __exit;
    }

    for (i = 0; i + 1 < len; ++i) {
        if (dev_ioctl(cst3530_iic, IOCTL_IIC_RX_BYTE_WITH_ACK, (u32)(buf + i))) {
            ret = -EIO;
            goto __exit;
        }
    }
    if (dev_ioctl(cst3530_iic, IOCTL_IIC_RX_BYTE_WITH_STOP_BIT, (u32)(buf + len - 1))) {
        ret = -EIO;
    }

__exit:
    dev_ioctl(cst3530_iic, IOCTL_IIC_STOP, 0);
    CST_BUS_UNLOCK();
    return ret;
}

static int cst3530_iic_read(const u8 *cmd, u16 cmd_len, u8 *buf, u16 len)
{
    int ret = 0;
    u16 i;

    if (!cst3530_iic || !cmd || !cmd_len || !buf || !len) {
        return -EINVAL;
    }

    CST_BUS_LOCK();
    dev_ioctl(cst3530_iic, IOCTL_IIC_START, 0);
    if (dev_ioctl(cst3530_iic, IOCTL_IIC_TX_BYTE_WITH_START_BIT, CST3530_ADDR)) {
        ret = -EIO;
        goto __exit;
    }
    for (i = 0; i < cmd_len; ++i) {
        if (dev_ioctl(cst3530_iic, IOCTL_IIC_TX_BYTE, cmd[i])) {
            ret = -EIO;
            goto __exit;
        }
    }
    if (dev_ioctl(cst3530_iic, IOCTL_IIC_TX_BYTE_WITH_START_BIT, CST3530_ADDR + 1)) {
        ret = -EIO;
        goto __exit;
    }
    for (i = 0; i + 1 < len; ++i) {
        if (dev_ioctl(cst3530_iic, IOCTL_IIC_RX_BYTE_WITH_ACK, (u32)(buf + i))) {
            ret = -EIO;
            goto __exit;
        }
    }
    if (dev_ioctl(cst3530_iic, IOCTL_IIC_RX_BYTE_WITH_STOP_BIT, (u32)(buf + len - 1))) {
        ret = -EIO;
    }

__exit:
    dev_ioctl(cst3530_iic, IOCTL_IIC_STOP, 0);
    CST_BUS_UNLOCK();
    return ret;
}

static u16 cst3530_checksum(const u8 *buf, u16 len)
{
    u16 sum = 0x55;

    while (len--) {
        sum += *buf++;
    }
    return sum;
}

static void cst3530_map_to_panel(u16 raw_x, u16 raw_y, u16 *panel_x, u16 *panel_y)
{
    u32 x;
    u32 y;
    u16 x_norm = cst3530_chip_x_res ? cst3530_chip_x_res : cst3530_panel_x_res;
    u16 y_norm = cst3530_chip_y_res ? cst3530_chip_y_res : cst3530_panel_y_res;

    x = (u32)raw_x * cst3530_panel_x_res / x_norm;
    y = (u32)raw_y * cst3530_panel_y_res / y_norm;
    if (x >= cst3530_panel_x_res) {
        x = cst3530_panel_x_res - 1;
    }
    if (y >= cst3530_panel_y_res) {
        y = cst3530_panel_y_res - 1;
    }
    *panel_x = (u16)x;
    *panel_y = (u16)y;
}

#if TCFG_TP_CST3530_DEBUG_LOG_ENABLE
enum cst3530_log_event {
    CST3530_LOG_DOWN,
    CST3530_LOG_MOVE,
    CST3530_LOG_RELEASE,
};

static void cst3530_map_to_screen(u16 panel_x, u16 panel_y,
                                  u16 *screen_x, u16 *screen_y)
{
    u16 x = cst3530_swap_x_y ? panel_y : panel_x;
    u16 y = cst3530_swap_x_y ? panel_x : panel_y;

    /* 与 tp_driver.c 的历史命名和变换顺序保持一致。 */
    if (cst3530_y_mirror) {
        x = LCD_W - x - 1;
    }
    if (cst3530_x_mirror) {
        y = LCD_H - y - 1;
    }
    if (x >= LCD_W) {
        x = LCD_W - 1;
    }
    if (y >= LCD_H) {
        y = LCD_H - 1;
    }
    *screen_x = x;
    *screen_y = y;
}

static void cst3530_log_touch(enum cst3530_log_event event,
                              u16 raw_x, u16 raw_y,
                              u16 panel_x, u16 panel_y)
{
    static const char *const names[] = {"DOWN", "MOVE", "RELEASE"};
    u16 screen_x;
    u16 screen_y;
    u16 dx;
    u16 dy;

    if (event == CST3530_LOG_MOVE) {
        dx = raw_x > cst3530_last_log_raw_x ?
             raw_x - cst3530_last_log_raw_x : cst3530_last_log_raw_x - raw_x;
        dy = raw_y > cst3530_last_log_raw_y ?
             raw_y - cst3530_last_log_raw_y : cst3530_last_log_raw_y - raw_y;
        if (dx < CST3530_DEBUG_MOVE_STEP_PX && dy < CST3530_DEBUG_MOVE_STEP_PX) {
            return;
        }
    }

    cst3530_map_to_screen(panel_x, panel_y, &screen_x, &screen_y);
    log_info("%s raw=(%u,%u) panel=(%u,%u) screen=(%u,%u)",
             names[event], raw_x, raw_y, panel_x, panel_y, screen_x, screen_y);
    cst3530_last_log_raw_x = raw_x;
    cst3530_last_log_raw_y = raw_y;
}
#endif

static int cst3530_enter_normal_mode(void)
{
    int ret;

    ret = cst3530_iic_send(cst3530_cmd_disable_lp, sizeof(cst3530_cmd_disable_lp));
    os_time_dly(1);
    ret |= cst3530_iic_send(cst3530_cmd_disable_lp, sizeof(cst3530_cmd_disable_lp));
    ret |= cst3530_iic_send(cst3530_cmd_normal_0, sizeof(cst3530_cmd_normal_0));
    ret |= cst3530_iic_send(cst3530_cmd_normal_1, sizeof(cst3530_cmd_normal_1));
    ret |= cst3530_iic_send(cst3530_cmd_normal_2, sizeof(cst3530_cmd_normal_2));
    return ret;
}

static int cst3530_read_chip_info(void)
{
    u8 info[50];
    int retry;

    for (retry = 0; retry < 4; ++retry) {
        if (!cst3530_enter_normal_mode() &&
            !cst3530_iic_read(cst3530_cmd_info, sizeof(cst3530_cmd_info), info, sizeof(info)) &&
            info[2] == 0xCA && info[3] == 0xCA) {
            cst3530_chip_x_res = ((u16)info[29] << 8) | info[28];
            cst3530_chip_y_res = ((u16)info[31] << 8) | info[30];
            log_info("online: chip=0x%x, project=0x%x, fw=0x%x, raw=%ux%u, panel=%ux%u",
                     ((u32)info[3] << 24) | ((u32)info[2] << 16) | ((u32)info[1] << 8) | info[0],
                     ((u32)info[39] << 24) | ((u32)info[38] << 16) | ((u32)info[37] << 8) | info[36],
                     ((u32)info[35] << 24) | ((u32)info[34] << 16) | ((u32)info[33] << 8) | info[32],
                     cst3530_chip_x_res, cst3530_chip_y_res,
                     cst3530_panel_x_res, cst3530_panel_y_res);
            return 0;
        }
        os_time_dly(1);
    }
    return -ENODEV;
}

static int cst3530_read_report(u8 *buf, u8 *point_count, u8 *key_count)
{
    u8 total;
    u16 payload_len;
    int ret;

    ret = cst3530_iic_read(cst3530_cmd_report, sizeof(cst3530_cmd_report),
                           buf, CST3530_FIRST_REPORT_SIZE);
    if (ret) {
        return ret;
    }

    *point_count = buf[3] & 0x0f;
    *key_count = (buf[3] >> 4) & 0x0f;
    total = *point_count + *key_count;
    if (total > CST3530_MAX_POINTS) {
        cst3530_iic_send(cst3530_cmd_report_done, sizeof(cst3530_cmd_report_done));
        return -EINVAL;
    }

    if (total > 1) {
        ret = cst3530_iic_receive(buf + CST3530_FIRST_REPORT_SIZE,
                                  (total - 1) * CST3530_POINT_DATA_SIZE);
    }
    payload_len = total * CST3530_POINT_DATA_SIZE;
    if (!ret && cst3530_checksum(buf + 4, payload_len) != (((u16)buf[1] << 8) | buf[0])) {
        ret = -EIO;
    }
    cst3530_iic_send(cst3530_cmd_report_done, sizeof(cst3530_cmd_report_done));
    return ret;
}

static void cst3530_get_xy(tp_info_t *data)
{
    u8 buf[CST3530_FIRST_REPORT_SIZE +
           (CST3530_MAX_POINTS - 1) * CST3530_POINT_DATA_SIZE];
    u8 point_count = 0;
    u8 key_count = 0;
    u8 index;
    u8 event;
    u16 raw_x;
    u16 raw_y;
    u32 now = get_system_ms();
    int ret;

    memset(data, 0, sizeof(*data));
    data->x = cst3530_last_x;
    data->y = cst3530_last_y;
    data->status = TP_STATUS_NULL;

    ret = cst3530_read_report(buf, &point_count, &key_count);
    if (!ret && buf[2] == 0xff && point_count) {
        index = key_count * CST3530_POINT_DATA_SIZE;
        event = buf[index + 8] >> 4;
        raw_x = buf[index + 4] | (((u16)buf[index + 7] & 0x0f) << 8);
        raw_y = buf[index + 5] | (((u16)buf[index + 7] & 0xf0) << 4);

        if (event) {
            cst3530_map_to_panel(raw_x, raw_y, &cst3530_last_x, &cst3530_last_y);
#if TCFG_TP_CST3530_DEBUG_LOG_ENABLE
            cst3530_log_touch(cst3530_touch_active ? CST3530_LOG_MOVE : CST3530_LOG_DOWN,
                              raw_x, raw_y, cst3530_last_x, cst3530_last_y);
#endif
            cst3530_last_raw_x = raw_x;
            cst3530_last_raw_y = raw_y;
            cst3530_last_active_ms = now;
            cst3530_touch_active = 1;
            data->x = cst3530_last_x;
            data->y = cst3530_last_y;
            data->status = TP_STATUS_PRESS;
            return;
        }
        if (cst3530_touch_active) {
#if TCFG_TP_CST3530_DEBUG_LOG_ENABLE
            cst3530_log_touch(CST3530_LOG_RELEASE,
                              cst3530_last_raw_x, cst3530_last_raw_y,
                              cst3530_last_x, cst3530_last_y);
#endif
            cst3530_touch_active = 0;
            data->status = TP_STATUS_RELEASE;
            return;
        }
    }

    if (cst3530_touch_active && (now - cst3530_last_active_ms) >= CST3530_RELEASE_TIMEOUT_MS) {
#if TCFG_TP_CST3530_DEBUG_LOG_ENABLE
        cst3530_log_touch(CST3530_LOG_RELEASE,
                          cst3530_last_raw_x, cst3530_last_raw_y,
                          cst3530_last_x, cst3530_last_y);
#endif
        cst3530_touch_active = 0;
        data->status = TP_STATUS_RELEASE;
    }
}

static void cst3530_poll(void *arg)
{
    (void)arg;
    if (cst3530_data_ready) {
        cst3530_data_ready();
    }
}

static void cst3530_reset(const tp_platform_data_t *pd_data)
{
    gpio_direction_output(pd_data->rst_pin, 0);
    os_time_dly(1);
    gpio_direction_output(pd_data->rst_pin, 1);
    os_time_dly(12);
}

static int cst3530_check_online(void)
{
    return cst3530_read_chip_info();
}

static int cst3530_init(const tp_platform_data_t *pd_data, void (*post_func)(void))
{
    cst3530_swap_x_y = pd_data->swap_x_y;
    cst3530_x_mirror = pd_data->x_mirror;
    cst3530_y_mirror = pd_data->y_mirror;
    cst3530_panel_x_res = pd_data->swap_x_y ? LCD_H : LCD_W;
    cst3530_panel_y_res = pd_data->swap_x_y ? LCD_W : LCD_H;
    if (!cst3530_panel_x_res || !cst3530_panel_y_res) {
        return -EINVAL;
    }

    cst3530_reset(pd_data);
    cst3530_iic = dev_open(pd_data->interface, NULL);
    if (!cst3530_iic) {
        log_error("open %s failed", pd_data->interface);
        return -EINVAL;
    }
    if (cst3530_check_online()) {
        log_error("chip info read failed at 7-bit address 0x58");
        dev_close(cst3530_iic);
        cst3530_iic = NULL;
        return -ENODEV;
    }

    cst3530_data_ready = post_func;
    cst3530_touch_active = 0;
    cst3530_timer_id = sys_s_hi_timer_add(NULL, cst3530_poll, CST3530_POLLING_XY_TIME_MS);
    if (!cst3530_timer_id) {
        dev_close(cst3530_iic);
        cst3530_iic = NULL;
        cst3530_data_ready = NULL;
        return -EINVAL;
    }

    log_info("polling enabled: %ums, release timeout: %ums",
             CST3530_POLLING_XY_TIME_MS, CST3530_RELEASE_TIMEOUT_MS);
    return 0;
}

static int cst3530_deinit(const tp_platform_data_t *pd_data)
{
    if (cst3530_timer_id) {
        sys_s_hi_timer_del(cst3530_timer_id);
        cst3530_timer_id = 0;
    }
    cst3530_data_ready = NULL;
    cst3530_touch_active = 0;

    if (pd_data->rst_pin != -1) {
        gpio_set_mode(pd_data->rst_pin, GPIO_DEINIT);
    }
    if (pd_data->int_pin != -1) {
        gpio_set_mode(pd_data->int_pin, GPIO_DEINIT);
    }
    if (cst3530_iic) {
        dev_close(cst3530_iic);
        cst3530_iic = NULL;
    }
    return 0;
}

static int cst3530_sleep(const tp_platform_data_t *pd_data)
{
    (void)pd_data;
    return cst3530_iic_send(cst3530_cmd_sleep, sizeof(cst3530_cmd_sleep));
}

static int cst3530_wakeup(const tp_platform_data_t *pd_data)
{
    cst3530_reset(pd_data);
    return cst3530_enter_normal_mode();
}

REGISTER_TP_DRIVER(cst3530_driver) = {
    .ic_name           = "CST3530",
    .init              = cst3530_init,
    .get_xy_and_status = cst3530_get_xy,
    .check_online      = cst3530_check_online,
    .deinit            = cst3530_deinit,
    .sleep             = cst3530_sleep,
    .wakeup            = cst3530_wakeup,
    .reset             = cst3530_reset,
};

#endif /* TCFG_TP_CST3530_ENABLE */
