#ifndef BOARD_DEVELOP_N7_AC7923AF_H
#define BOARD_DEVELOP_N7_AC7923AF_H

/* N7 AC7923AF 显示与触摸示例。板型在 board_config.h 中选择。 */
#define CONFIG_SFC_ENABLE
#define CONFIG_UI_ENABLE
#define CONFIG_VIDEO_ENABLE

#define TCFG_OSC_FREQUENCY                  24000000
#define TCFG_SYS_CLK                        320000000
#define TCFG_LSB_CLK                        48000000
#define TCFG_HSB_CLK_DIV                    2
#define TCFG_SFCTZ_CLK                      96000000
#define TCFG_SDRAM_CLK                      200000000
#define TCFG_VIDEO_CLK                      TCFG_SYS_CLK
#define TCFG_GPU_CLK                        TCFG_SYS_CLK
#define TCFG_SPITZ_WIDTH_CLKDIV_MODE_PORT   4_5_0_0
#define TCFG_FLASH_QE_POS                   0
#define TCFG_FLASH_SPEC_QE_ID               C220XX_9D70XX_1C7019
#define TCFG_FREE_DCACHE_WAY                0
#define TCFG_SDRAM_MODE                     1

#define TCFG_POWER_MODE                     PWR_DCDC15
#define TCFG_POWER_AVDD18_ENABLE            1
#define TCFG_POWER_AVDD28_ENABLE            1
#define TCFG_POWER_DVD_DCV_SUPPLY_MODE      0
#define TCFG_LOWPOWER_VDDIOM_LEVEL          VDDIOM_VOL_330V
#define TCFG_LOWPOWER_VDDIOW_LEVEL          VDDIOW_VOL_200V
#define TCFG_LOWPOWER_VDC14_LEVEL           DCVDD_VOL_140V
#define TCFG_LOWPOWER_FUNCTION              LOWPOWER_CLOSE
#define TCFG_LOWPOWER_OSC_TYPE              OSC_TYPE_LRC

#define TCFG_DEBUG_PORT                     IO_PORTB_06
#define TCFG_UBOOT_DEBUG_PORT               PB06
#define TCFG_DEBUG_BAUDRATE                 2000000
#define TCFG_UART0_ENABLE                   1
#define TCFG_UART0_TX_IO                    TCFG_DEBUG_PORT
#define TCFG_UART0_RX_IO                    IO_PORTB_07
#define TCFG_UART0_BAUDRATE                 TCFG_DEBUG_BAUDRATE
#define TCFG_UART0_PARITY                   UART_PARITY_DISABLE

/* 单通道 MIPI，面板原生 262 x 928，横屏坐标 928 x 262。 */
#define TCFG_LCD_ENABLE                     1
#define TCFG_LCD_INPUT_FORMAT               LCD_IN_RGB565
#define TCFG_LCD_SUPPORT_MULTI_DRIVER_EN    0
#define TCFG_LCD_MIPI_CO5300_262x928_ROTATE_270 1
#define TCFG_LCD_MIPI_CO5300_262X928_OUT_RBS    1
#include "lcd_board_cfg_template.h"
#define TCFG_LCD_DEVICE_NAME                "MIPI_262x928_CO5300_ROTATE270"
#define TCFG_LCD_RESET_IO                   IO_PORTB_00
#define TCFG_LCD_VCI_EN_IO                  IO_PORTB_01
#define TCFG_LCD_BL_IO                      -1
#define TCFG_LCD_BL_VALUE                   0
#define TCFG_LCD_CS_IO                      -1
#define TCFG_LCD_RS_IO                      -1
#define TCFG_LCD_TE_ENABLE                  0
#define TCFG_LCD_TE_IO                      -1
#define TCFG_LCD_SPI_INTERFACE              NULL

/* N7 固定 48 kHz 立体声示例。设为 0 可恢复仅显示与触摸的配置。
 * DAC 使用板上 24.576 MHz 参考时钟，AXP2101 配置 ALDO1 提供 1.8 V 接口电源。 */
#define TCFG_DEMO_AXP2101_ENABLE            1
#define TCFG_DEMO_PMU_IRQ_IO                IO_PORTB_02
#define TCFG_DEMO_PCM_ENABLE                1
#define TCFG_HW_IIC1_ENABLE                 TCFG_DEMO_PCM_ENABLE
#define TCFG_HW_IIC1_HD_LEVEL               GPIO_DRIVE_STRENGTH_2p5mA
#define TCFG_HW_IIC1_SCL_IO                 IO_PORTB_04
#define TCFG_HW_IIC1_SDA_IO                 IO_PORTB_05
#define TCFG_HW_IIC1_IRQ_ENABLE             0
#define TCFG_HW_IIC1_BAUDRATE               400000
#define TCFG_DEMO_PCM_BCLK                  IO_PORTE_10
#define TCFG_DEMO_PCM_DOUT                  IO_PORTE_11
#define TCFG_DEMO_PCM_LRCLK                 IO_PORTE_12
#define TCFG_DEMO_PCM_RESET                 IO_PORTE_13

/* CST3530 使用硬件 IIC0。交换轴后镜像纵坐标，匹配 270 度显示。 */
#define TCFG_HW_IIC0_ENABLE                 1
#define TCFG_HW_IIC0_ROLE                   IIC_ROLE_MASTER
#define TCFG_HW_IIC0_HD_LEVEL               GPIO_DRIVE_STRENGTH_2p5mA
#define TCFG_HW_IIC0_SCL_IO                 IO_PORTA_12
#define TCFG_HW_IIC0_SDA_IO                 IO_PORTA_13
#define TCFG_HW_IIC0_IRQ_ENABLE             0
#define TCFG_HW_IIC0_BAUDRATE               400000
#define TCFG_TP_DRIVER_ENABLE               1
#define TCFG_TP_CST3530_ENABLE              1
#define TCFG_TP_COMMUNICATE_IF              "iic0"
#define TCFG_TP_INT_PIN                     IO_PORTA_14
#define TCFG_TP_RST_PIN                     IO_PORTA_15
#define TCFG_TP_SWAP_X_Y                    1
#define TCFG_TP_X_MIRROR                    1
#define TCFG_TP_Y_MIRROR                    0

#endif
