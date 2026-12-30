/*
 * Generic AXP2101 PMIC driver for the Jieli device-IIC layer.
 *
 * Register definitions and configuration sequences are derived from
 * XPowersLib 0.3.3 and the project's ESP-IDF axp2101.cpp.
 *
 * XPowersLib MIT License
 * Copyright (c) 2022 Lewis He
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 */

#include "pmu/axp2101/axp2101.h"

#include "asm/exti.h"
#include "device/device.h"
#include "device/gpio.h"
#include "device/iic.h"
#include "system/includes.h"

#include <errno.h>
#include <string.h>

#define AXP2101_CHIP_ID                    0x4a
#define AXP2101_CHIP_ID_ALT                0x47

#define AXP2101_REG_STATUS1                0x00
#define AXP2101_REG_STATUS2                0x01
#define AXP2101_REG_IC_TYPE                0x03
#define AXP2101_REG_COMMON_CONFIG          0x10
#define AXP2101_REG_CHARGE_GAUGE_WDT       0x18
#define AXP2101_REG_LOW_BAT_WARN           0x1a
#define AXP2101_REG_PWRON_STATUS           0x20
#define AXP2101_REG_PWROFF_STATUS          0x21
#define AXP2101_REG_PWROFF_ENABLE          0x22
#define AXP2101_REG_VOFF_SET               0x24
#define AXP2101_REG_POWER_KEY_TIME         0x27
#define AXP2101_REG_ADC_CHANNEL_CTRL       0x30
#define AXP2101_REG_ADC_BAT_H              0x34
#define AXP2101_REG_ADC_BAT_L              0x35
#define AXP2101_REG_ADC_TS_H               0x36
#define AXP2101_REG_ADC_TS_L               0x37
#define AXP2101_REG_ADC_VBUS_H             0x38
#define AXP2101_REG_ADC_VBUS_L             0x39
#define AXP2101_REG_ADC_VSYS_H             0x3a
#define AXP2101_REG_ADC_VSYS_L             0x3b
#define AXP2101_REG_ADC_TEMP_H             0x3c
#define AXP2101_REG_ADC_TEMP_L             0x3d
#define AXP2101_REG_IRQ_ENABLE1            0x40
#define AXP2101_REG_IRQ_STATUS1            0x48
#define AXP2101_REG_TS_PIN_CTRL            0x50
#define AXP2101_REG_PRECHARGE_CURRENT      0x61
#define AXP2101_REG_CHARGE_CURRENT         0x62
#define AXP2101_REG_TERM_CURRENT           0x63
#define AXP2101_REG_CHARGE_VOLTAGE         0x64
#define AXP2101_REG_BAT_DETECT_CTRL        0x68
#define AXP2101_REG_CHARGE_LED             0x69
#define AXP2101_REG_BUTTON_BAT_VOLTAGE     0x6a
#define AXP2101_REG_DCDC_ONOFF             0x80
#define AXP2101_REG_DCDC1_VOLTAGE          0x82
#define AXP2101_REG_LDO_ONOFF0             0x90
#define AXP2101_REG_LDO_ONOFF1             0x91
#define AXP2101_REG_ALDO1_VOLTAGE          0x92
#define AXP2101_REG_BAT_PARAMS             0xa1
#define AXP2101_REG_FUEL_GAUGE_CTRL        0xa2
#define AXP2101_REG_BAT_PERCENT            0xa4
#define AXP2101_REG_RESET_FUEL_GAUGE       0x17
#define AXP2101_REG_INPUT_VOLTAGE_LIMIT    0x15
#define AXP2101_REG_INPUT_CURRENT_LIMIT    0x16

#define AXP2101_I2C_RETRIES                3
#define AXP2101_DEFAULT_POLL_MS            5000
#define AXP2101_DEFAULT_TASK_PRIORITY      15
#define AXP2101_DEFAULT_TASK_STACK         1024

struct axp2101_context {
    struct axp2101_platform_data pdata;
    void *iic;
    OS_MUTEX lock;
    OS_SEM irq_sem;
    int task_pid;
    int exti_id;
    u32 backoff_until_ms;
    u32 last_error_log_ms;
    u8 fail_streak;
    volatile u8 initialized;
    volatile u8 ready;
    volatile u8 stop_requested;
    volatile u8 background_io_suspended;
    volatile u8 battery_connected;
    volatile u8 battery_charging;
    volatile u16 battery_mv;
    volatile int battery_percent;
    u32 last_debug_log_ms;
    struct axp2101_power_key_snapshot power_key_before;
    struct axp2101_power_key_snapshot power_key_after;
};

static struct axp2101_context axp2101;

static int axp2101_time_before(u32 left, u32 right)
{
    return (s32)(left - right) < 0;
}

static int axp2101_in_backoff(void)
{
    u32 now;

    if (!axp2101.backoff_until_ms) {
        return 0;
    }
    now = timer_get_ms();
    return axp2101_time_before(now, axp2101.backoff_until_ms);
}

static int axp2101_allow_error_log(void)
{
    u32 now = timer_get_ms();

    if (!axp2101.last_error_log_ms ||
        (u32)(now - axp2101.last_error_log_ms) >= AXP2101_DEFAULT_POLL_MS) {
        axp2101.last_error_log_ms = now ? now : 1;
        return 1;
    }
    return 0;
}

static void axp2101_i2c_ok(void)
{
    axp2101.ready = 1;
    axp2101.fail_streak = 0;
    axp2101.backoff_until_ms = 0;
}

static void axp2101_i2c_failed(void)
{
    u32 backoff_ms;

    if (axp2101.fail_streak < 10) {
        axp2101.fail_streak++;
    }
    backoff_ms = 200UL << (axp2101.fail_streak > 7 ? 7 : axp2101.fail_streak);
    if (backoff_ms > 30000) {
        backoff_ms = 30000;
    }
    axp2101.backoff_until_ms = timer_get_ms() + backoff_ms;
    axp2101.ready = 0;
    if (axp2101_allow_error_log()) {
        printf("[AXP2101] IIC failed, backoff %u ms\n", backoff_ms);
    }
}

static void axp2101_i2c_stop(void)
{
    if (axp2101.iic) {
        dev_ioctl(axp2101.iic, IOCTL_IIC_STOP, 0);
    }
}

static int axp2101_i2c_read_once(u8 reg, u8 *data, u8 len)
{
    u8 i;
    u8 write_addr = axp2101.pdata.i2c_address << 1;
    int ret = -EIO;

    if (axp2101.pdata.iic_lock) {
        axp2101.pdata.iic_lock(axp2101.pdata.iic_lock_priv);
    }
    dev_ioctl(axp2101.iic, IOCTL_IIC_START, 0);
    if (dev_ioctl(axp2101.iic, IOCTL_IIC_TX_BYTE_WITH_START_BIT, write_addr)) {
        goto exit;
    }
    if (dev_ioctl(axp2101.iic, IOCTL_IIC_TX_BYTE, reg)) {
        goto exit;
    }
    if (dev_ioctl(axp2101.iic, IOCTL_IIC_TX_BYTE_WITH_START_BIT, write_addr | 1)) {
        goto exit;
    }
    for (i = 0; i + 1 < len; i++) {
        if (dev_ioctl(axp2101.iic, IOCTL_IIC_RX_BYTE_WITH_ACK,
                      (u32)(data + i))) {
            goto exit;
        }
    }
    if (dev_ioctl(axp2101.iic, IOCTL_IIC_RX_BYTE_WITH_STOP_BIT,
                  (u32)(data + len - 1))) {
        goto exit;
    }
    ret = 0;

exit:
    axp2101_i2c_stop();
    if (axp2101.pdata.iic_unlock) {
        axp2101.pdata.iic_unlock(axp2101.pdata.iic_lock_priv);
    }
    return ret;
}

static int axp2101_i2c_write_once(u8 reg, const u8 *data, u8 len)
{
    u8 i;
    u8 write_addr = axp2101.pdata.i2c_address << 1;
    int ret = -EIO;

    if (axp2101.pdata.iic_lock) {
        axp2101.pdata.iic_lock(axp2101.pdata.iic_lock_priv);
    }
    dev_ioctl(axp2101.iic, IOCTL_IIC_START, 0);
    if (dev_ioctl(axp2101.iic, IOCTL_IIC_TX_BYTE_WITH_START_BIT, write_addr)) {
        goto exit;
    }
    if (dev_ioctl(axp2101.iic, IOCTL_IIC_TX_BYTE, reg)) {
        goto exit;
    }
    for (i = 0; i + 1 < len; i++) {
        if (dev_ioctl(axp2101.iic, IOCTL_IIC_TX_BYTE, data[i])) {
            goto exit;
        }
    }
    if (dev_ioctl(axp2101.iic, IOCTL_IIC_TX_BYTE_WITH_STOP_BIT,
                  data[len - 1])) {
        goto exit;
    }
    ret = 0;

exit:
    axp2101_i2c_stop();
    if (axp2101.pdata.iic_unlock) {
        axp2101.pdata.iic_unlock(axp2101.pdata.iic_lock_priv);
    }
    return ret;
}

static int axp2101_read_unlocked(u8 reg, u8 *data, u8 len)
{
    int retry;

    if (!axp2101.iic || !data || !len) {
        return -EINVAL;
    }
    if (axp2101.initialized && axp2101.background_io_suspended) {
        return -EBUSY;
    }
    if (axp2101.initialized && axp2101_in_backoff()) {
        memset(data, 0, len);
        return -EAGAIN;
    }
    for (retry = 0; retry < AXP2101_I2C_RETRIES; retry++) {
        if (!axp2101_i2c_read_once(reg, data, len)) {
            axp2101_i2c_ok();
            return 0;
        }
        if (retry + 1 < AXP2101_I2C_RETRIES) {
            os_time_dly(1);
        }
    }
    memset(data, 0, len);
    axp2101_i2c_failed();
    return -EIO;
}

static int axp2101_write_unlocked(u8 reg, const u8 *data, u8 len)
{
    int retry;

    if (!axp2101.iic || !data || !len) {
        return -EINVAL;
    }
    if (axp2101.initialized && axp2101.background_io_suspended) {
        return -EBUSY;
    }
    if (axp2101.initialized && axp2101_in_backoff()) {
        return -EAGAIN;
    }
    for (retry = 0; retry < AXP2101_I2C_RETRIES; retry++) {
        if (!axp2101_i2c_write_once(reg, data, len)) {
            axp2101_i2c_ok();
            return 0;
        }
        if (retry + 1 < AXP2101_I2C_RETRIES) {
            os_time_dly(1);
        }
    }
    axp2101_i2c_failed();
    return -EIO;
}

static int axp2101_read_u8_unlocked(u8 reg, u8 *value)
{
    return axp2101_read_unlocked(reg, value, 1);
}

static int axp2101_write_u8_unlocked(u8 reg, u8 value)
{
    return axp2101_write_unlocked(reg, &value, 1);
}

static int axp2101_update_bits_unlocked(u8 reg, u8 mask, u8 value)
{
    u8 old_value;

    if (axp2101_read_u8_unlocked(reg, &old_value)) {
        return -EIO;
    }
    old_value = (old_value & ~mask) | (value & mask);
    return axp2101_write_u8_unlocked(reg, old_value);
}

static int axp2101_read_h6l8_unlocked(u8 high_reg, u8 low_reg, u16 *value)
{
    u8 data[2];

    (void)low_reg;
    if (!value || axp2101_read_unlocked(high_reg, data, sizeof(data))) {
        return -EIO;
    }
    *value = ((u16)(data[0] & 0x3f) << 8) | data[1];
    return 0;
}

static int axp2101_read_h5l8_unlocked(u8 high_reg, u8 low_reg, u16 *value)
{
    u8 data[2];

    (void)low_reg;
    if (!value || axp2101_read_unlocked(high_reg, data, sizeof(data))) {
        return -EIO;
    }
    *value = ((u16)(data[0] & 0x1f) << 8) | data[1];
    return 0;
}

static int axp2101_get_rail_registers(enum axp2101_rail rail,
                                      u8 *enable_reg, u8 *enable_mask,
                                      u8 *voltage_reg)
{
    if (!enable_reg || !enable_mask || !voltage_reg ||
        rail < 0 || rail >= AXP2101_RAIL_COUNT) {
        return -EINVAL;
    }

    if (rail <= AXP2101_RAIL_DCDC5) {
        *enable_reg = AXP2101_REG_DCDC_ONOFF;
        *enable_mask = 1U << rail;
        *voltage_reg = AXP2101_REG_DCDC1_VOLTAGE + rail;
        return 0;
    }
    if (rail >= AXP2101_RAIL_ALDO1 && rail <= AXP2101_RAIL_CPUSLDO) {
        *enable_reg = AXP2101_REG_LDO_ONOFF0;
        *enable_mask = 1U << (rail - AXP2101_RAIL_ALDO1);
        *voltage_reg = AXP2101_REG_ALDO1_VOLTAGE +
                       (rail - AXP2101_RAIL_ALDO1);
        return 0;
    }
    *enable_reg = AXP2101_REG_LDO_ONOFF1;
    *enable_mask = 1U << (rail - AXP2101_RAIL_DLDO1);
    *voltage_reg = AXP2101_REG_ALDO1_VOLTAGE +
                   (rail - AXP2101_RAIL_ALDO1);
    return 0;
}

static int axp2101_encode_rail_voltage(enum axp2101_rail rail,
                                       u16 millivolt, u8 old_value,
                                       u8 *register_value)
{
    u8 encoded;

    if (!register_value) {
        return -EINVAL;
    }
    switch (rail) {
    case AXP2101_RAIL_DCDC1:
        if (millivolt < 1500 || millivolt > 3400 || millivolt % 100) {
            return -EINVAL;
        }
        encoded = (millivolt - 1500) / 100;
        break;
    case AXP2101_RAIL_DCDC2:
        if (millivolt >= 500 && millivolt <= 1200 && !(millivolt % 10)) {
            encoded = (millivolt - 500) / 10;
        } else if (millivolt >= 1220 && millivolt <= 1540 &&
                   !(millivolt % 20)) {
            encoded = 71 + (millivolt - 1220) / 20;
        } else {
            return -EINVAL;
        }
        encoded |= old_value & 0x80;
        break;
    case AXP2101_RAIL_DCDC3:
        if (millivolt >= 500 && millivolt <= 1200 && !(millivolt % 10)) {
            encoded = (millivolt - 500) / 10;
        } else if (millivolt >= 1220 && millivolt <= 1540 &&
                   !(millivolt % 20)) {
            encoded = 71 + (millivolt - 1220) / 20;
        } else if (millivolt >= 1600 && millivolt <= 3400 &&
                   !(millivolt % 100)) {
            encoded = 88 + (millivolt - 1600) / 100;
        } else {
            return -EINVAL;
        }
        encoded |= old_value & 0x80;
        break;
    case AXP2101_RAIL_DCDC4:
        if (millivolt >= 500 && millivolt <= 1200 && !(millivolt % 10)) {
            encoded = (millivolt - 500) / 10;
        } else if (millivolt >= 1220 && millivolt <= 1840 &&
                   !(millivolt % 20)) {
            encoded = 71 + (millivolt - 1220) / 20;
        } else {
            return -EINVAL;
        }
        encoded |= old_value & 0x80;
        break;
    case AXP2101_RAIL_DCDC5:
        if (millivolt == 1200) {
            encoded = 0x19;
        } else if (millivolt >= 1400 && millivolt <= 3700 &&
                   !(millivolt % 100)) {
            encoded = (millivolt - 1400) / 100;
        } else {
            return -EINVAL;
        }
        encoded |= old_value & 0xe0;
        break;
    case AXP2101_RAIL_CPUSLDO:
        if (millivolt < 500 || millivolt > 1400 || millivolt % 50) {
            return -EINVAL;
        }
        encoded = (old_value & 0xe0) | ((millivolt - 500) / 50);
        break;
    case AXP2101_RAIL_DLDO1:
    case AXP2101_RAIL_DLDO2:
        if (millivolt < 500 || millivolt > 3400 || millivolt % 100) {
            return -EINVAL;
        }
        encoded = (old_value & 0xe0) | ((millivolt - 500) / 100);
        break;
    default:
        if (millivolt < 500 || millivolt > 3500 || millivolt % 100) {
            return -EINVAL;
        }
        encoded = (old_value & 0xe0) | ((millivolt - 500) / 100);
        break;
    }
    *register_value = encoded;
    return 0;
}

static int axp2101_decode_rail_voltage(enum axp2101_rail rail,
                                       u8 register_value, u16 *millivolt)
{
    u8 value = register_value & 0x1f;

    if (!millivolt) {
        return -EINVAL;
    }
    switch (rail) {
    case AXP2101_RAIL_DCDC1:
        *millivolt = value * 100 + 1500;
        break;
    case AXP2101_RAIL_DCDC2:
    case AXP2101_RAIL_DCDC4:
        value = register_value & 0x7f;
        *millivolt = value < 71 ? value * 10 + 500 : value * 20 - 200;
        break;
    case AXP2101_RAIL_DCDC3:
        value = register_value & 0x7f;
        if (value < 71) {
            *millivolt = value * 10 + 500;
        } else if (value < 88) {
            *millivolt = value * 20 - 200;
        } else {
            *millivolt = value * 100 - 7200;
        }
        break;
    case AXP2101_RAIL_DCDC5:
        *millivolt = value == 0x19 ? 1200 : value * 100 + 1400;
        break;
    case AXP2101_RAIL_CPUSLDO:
        *millivolt = value * 50 + 500;
        break;
    default:
        *millivolt = value * 100 + 500;
        break;
    }
    return 0;
}

static int axp2101_set_rail_voltage_unlocked(enum axp2101_rail rail,
                                             u16 millivolt)
{
    u8 enable_reg;
    u8 enable_mask;
    u8 voltage_reg;
    u8 old_value;
    u8 new_value;

    if (axp2101_get_rail_registers(rail, &enable_reg, &enable_mask,
                                   &voltage_reg)) {
        return -EINVAL;
    }
    if (axp2101_read_u8_unlocked(voltage_reg, &old_value)) {
        return -EIO;
    }
    if (axp2101_encode_rail_voltage(rail, millivolt, old_value, &new_value)) {
        return -EINVAL;
    }
    (void)enable_reg;
    (void)enable_mask;
    return axp2101_write_u8_unlocked(voltage_reg, new_value);
}

static int axp2101_set_rail_enabled_unlocked(enum axp2101_rail rail,
                                             int enable)
{
    u8 enable_reg;
    u8 enable_mask;
    u8 voltage_reg;

    if (axp2101_get_rail_registers(rail, &enable_reg, &enable_mask,
                                   &voltage_reg)) {
        return -EINVAL;
    }
    (void)voltage_reg;
    return axp2101_update_bits_unlocked(enable_reg, enable_mask,
                                        enable ? enable_mask : 0);
}

static int axp2101_set_irq_mask_unlocked(u32 mask)
{
    u8 values[3];
    int i;

    mask &= AXP2101_IRQ_ALL;
    values[0] = mask & 0xff;
    values[1] = (mask >> 8) & 0xff;
    values[2] = (mask >> 16) & 0xff;
    for (i = 0; i < 3; i++) {
        if (axp2101_write_u8_unlocked(AXP2101_REG_IRQ_ENABLE1 + i,
                                      values[i])) {
            return -EIO;
        }
    }
    return 0;
}

static int axp2101_clear_irq_unlocked(void)
{
    int i;

    for (i = 0; i < 3; i++) {
        if (axp2101_write_u8_unlocked(AXP2101_REG_IRQ_STATUS1 + i, 0xff)) {
            return -EIO;
        }
    }
    return 0;
}

static int axp2101_read_irq_unlocked(u32 *status)
{
    u8 values[3];

    if (!status ||
        axp2101_read_unlocked(AXP2101_REG_IRQ_STATUS1, values,
                              sizeof(values))) {
        return -EIO;
    }
    *status = values[0] | ((u32)values[1] << 8) | ((u32)values[2] << 16);
    return 0;
}

static int axp2101_disable_ts_measure_unlocked(void)
{
    u8 value;

    if (axp2101_read_u8_unlocked(AXP2101_REG_TS_PIN_CTRL, &value) ||
        axp2101_write_u8_unlocked(AXP2101_REG_TS_PIN_CTRL,
                                  (value & 0xf0) | 0x10)) {
        return -EIO;
    }
    return axp2101_update_bits_unlocked(AXP2101_REG_ADC_CHANNEL_CTRL,
                                        1U << 1, 0);
}

static int axp2101_configure_measurements_unlocked(void)
{
    if (axp2101_clear_irq_unlocked() ||
        axp2101_update_bits_unlocked(AXP2101_REG_ADC_CHANNEL_CTRL,
                                    (1U << 4) | (1U << 3) |
                                    (1U << 2) | (1U << 0),
                                    (1U << 4) | (1U << 3) |
                                    (1U << 2) | (1U << 0)) ||
        axp2101_update_bits_unlocked(AXP2101_REG_BAT_DETECT_CTRL,
                                    1U << 0, 1U << 0) ||
        axp2101_disable_ts_measure_unlocked() ||
        axp2101_set_irq_mask_unlocked(0) ||
        axp2101_clear_irq_unlocked()) {
        return -EIO;
    }
    if (axp2101.pdata.irq_io != AXP2101_NO_IRQ_IO) {
        return axp2101_set_irq_mask_unlocked(axp2101.pdata.irq_mask);
    }
    return 0;
}

static int axp2101_map_input_current(u16 milliamps, u8 *value)
{
    static const u16 table[] = {100, 500, 900, 1000, 1500, 2000};
    u8 i;

    if (!value) {
        return -EINVAL;
    }
    for (i = 0; i < ARRAY_SIZE(table); i++) {
        if (table[i] == milliamps) {
            *value = i;
            return 0;
        }
    }
    return -EINVAL;
}

static int axp2101_map_charge_current(u16 milliamps, u8 *value)
{
    static const u16 table[] = {
        0, 0, 0, 0, 100, 125, 150, 175, 200,
        300, 400, 500, 600, 700, 800, 900, 1000,
    };
    u8 i;

    if (!value) {
        return -EINVAL;
    }
    if (!milliamps) {
        *value = 0;
        return 0;
    }
    for (i = 4; i < ARRAY_SIZE(table); i++) {
        if (table[i] == milliamps) {
            *value = i;
            return 0;
        }
    }
    return -EINVAL;
}

static int axp2101_map_charge_voltage(u16 millivolts, u8 *value)
{
    static const u16 table[] = {0, 4000, 4100, 4200, 4350, 4400};
    u8 i;

    if (!value) {
        return -EINVAL;
    }
    for (i = 1; i < ARRAY_SIZE(table); i++) {
        if (table[i] == millivolts) {
            *value = i;
            return 0;
        }
    }
    return -EINVAL;
}

static int axp2101_configure_charger_unlocked(void)
{
    const struct axp2101_charger_config *cfg = &axp2101.pdata.charger;
    u8 input_voltage;
    u8 input_current;
    u8 charge_current;
    u8 charge_voltage;
    u8 value;

    if (!cfg->configure) {
        return 0;
    }
    if (cfg->vbus_voltage_limit_mv < 3880 ||
        cfg->vbus_voltage_limit_mv > 5080 ||
        (cfg->vbus_voltage_limit_mv - 3880) % 80 ||
        axp2101_map_input_current(cfg->vbus_current_limit_ma, &input_current) ||
        cfg->sys_power_down_mv < 2600 || cfg->sys_power_down_mv > 3300 ||
        cfg->sys_power_down_mv % 100 ||
        cfg->precharge_current_ma > 200 || cfg->precharge_current_ma % 25 ||
        axp2101_map_charge_current(cfg->charge_current_ma, &charge_current) ||
        cfg->termination_current_ma > 200 ||
        cfg->termination_current_ma % 25 ||
        axp2101_map_charge_voltage(cfg->charge_target_voltage_mv,
                                   &charge_voltage) ||
        cfg->button_battery_voltage_mv < 2600 ||
        cfg->button_battery_voltage_mv > 3300 ||
        cfg->button_battery_voltage_mv % 100 ||
        cfg->low_battery_warning_percent < 5 ||
        cfg->low_battery_warning_percent > 20 ||
        cfg->low_battery_shutdown_percent > 15) {
        printf("[AXP2101] invalid charger platform data\n");
        return -EINVAL;
    }

    input_voltage = (cfg->vbus_voltage_limit_mv - 3880) / 80;
    if (axp2101_update_bits_unlocked(AXP2101_REG_INPUT_VOLTAGE_LIMIT,
                                    0x0f, input_voltage) ||
        axp2101_update_bits_unlocked(AXP2101_REG_INPUT_CURRENT_LIMIT,
                                    0x07, input_current) ||
        axp2101_update_bits_unlocked(AXP2101_REG_VOFF_SET, 0x07,
                                    (cfg->sys_power_down_mv - 2600) / 100) ||
        axp2101_update_bits_unlocked(AXP2101_REG_PRECHARGE_CURRENT, 0x0f,
                                    cfg->precharge_current_ma / 25) ||
        axp2101_update_bits_unlocked(AXP2101_REG_CHARGE_CURRENT, 0x1f,
                                    charge_current) ||
        axp2101_update_bits_unlocked(AXP2101_REG_TERM_CURRENT, 0x0f,
                                    cfg->termination_current_ma / 25) ||
        axp2101_update_bits_unlocked(AXP2101_REG_CHARGE_VOLTAGE, 0x07,
                                    charge_voltage)) {
        return -EIO;
    }

    /* XPowersLib's charger-controlled type-A LED mode. */
    if (axp2101_read_u8_unlocked(AXP2101_REG_CHARGE_LED, &value) ||
        axp2101_write_u8_unlocked(AXP2101_REG_CHARGE_LED,
                                  (value & 0xf9) | 0x01) ||
        axp2101_update_bits_unlocked(AXP2101_REG_BUTTON_BAT_VOLTAGE,
                                    0x07,
                                    (cfg->button_battery_voltage_mv - 2600) /
                                    100) ||
        axp2101_update_bits_unlocked(AXP2101_REG_CHARGE_GAUGE_WDT,
                                    1U << 2, 0) ||
        axp2101_update_bits_unlocked(AXP2101_REG_LOW_BAT_WARN, 0xf0,
                                    (cfg->low_battery_warning_percent - 5) << 4) ||
        axp2101_update_bits_unlocked(AXP2101_REG_LOW_BAT_WARN, 0x0f,
                                    cfg->low_battery_shutdown_percent)) {
        return -EIO;
    }
    return 0;
}

static int axp2101_fuel_gauge_control_unlocked(int write_rom, int enable)
{
    if (axp2101_update_bits_unlocked(AXP2101_REG_FUEL_GAUGE_CTRL,
                                    1U << 4, write_rom ? 0 : 1U << 4) ||
        axp2101_update_bits_unlocked(AXP2101_REG_FUEL_GAUGE_CTRL,
                                    1U << 0, enable ? 1U << 0 : 0)) {
        return -EIO;
    }
    return 0;
}

static int axp2101_write_battery_params_unlocked(void)
{
    const u8 *params = axp2101.pdata.battery_params;
    int i;
    u8 dummy;

    if (!axp2101.pdata.write_battery_params) {
        return 0;
    }
    if (!params || axp2101.pdata.battery_params_size !=
        AXP2101_BATTERY_PARAM_SIZE) {
        return -EINVAL;
    }

    /*
     * 保留 ESP 驱动的手动 ROM 顺序。XPowersLib 0.3.3 的 writeGaugeData()
     * 在该电池参数下会令 REG A2 停在 0x10，SOC 长期为 0%。
     */
    if (axp2101_update_bits_unlocked(AXP2101_REG_RESET_FUEL_GAUGE,
                                    1U << 2, 1U << 2)) {
        return -EIO;
    }
    os_time_dly(1);
    if (axp2101_update_bits_unlocked(AXP2101_REG_RESET_FUEL_GAUGE,
                                    1U << 2, 0)) {
        return -EIO;
    }
    os_time_dly(1);

    if (axp2101_fuel_gauge_control_unlocked(0, 0)) {
        return -EIO;
    }
    os_time_dly(1);
    if (axp2101_fuel_gauge_control_unlocked(0, 1)) {
        return -EIO;
    }
    os_time_dly(1);

    printf("[AXP2101] write 128-byte battery gauge parameters\n");
    for (i = 0; i < AXP2101_BATTERY_PARAM_SIZE; i++) {
        if (axp2101_write_u8_unlocked(AXP2101_REG_BAT_PARAMS, params[i])) {
            return -EIO;
        }
    }

    if (axp2101_fuel_gauge_control_unlocked(0, 0)) {
        return -EIO;
    }
    os_time_dly(1);
    if (axp2101_fuel_gauge_control_unlocked(0, 1)) {
        return -EIO;
    }
    os_time_dly(1);

    for (i = 0; i < AXP2101_BATTERY_PARAM_SIZE; i++) {
        if (axp2101_read_u8_unlocked(AXP2101_REG_BAT_PARAMS, &dummy)) {
            return -EIO;
        }
    }

    if (axp2101_fuel_gauge_control_unlocked(0, 0)) {
        return -EIO;
    }
    os_time_dly(1);
    if (axp2101_fuel_gauge_control_unlocked(1, 0)) {
        return -EIO;
    }
    os_time_dly(1);

    if (axp2101_update_bits_unlocked(AXP2101_REG_RESET_FUEL_GAUGE,
                                    1U << 2, 1U << 2)) {
        return -EIO;
    }
    os_time_dly(1);
    if (axp2101_update_bits_unlocked(AXP2101_REG_RESET_FUEL_GAUGE,
                                    1U << 2, 0)) {
        return -EIO;
    }
    os_time_dly(1);
    return 0;
}

static int axp2101_capture_power_key_unlocked(
    struct axp2101_power_key_snapshot *snapshot)
{
    u8 common;
    u8 power_on;
    u8 power_off;
    u8 power_off_enable;
    u8 key_level;

    if (!snapshot) {
        return -EINVAL;
    }
    memset(snapshot, 0, sizeof(*snapshot));
    snapshot->captured = 1;
    if (axp2101_read_u8_unlocked(AXP2101_REG_COMMON_CONFIG, &common) ||
        axp2101_read_u8_unlocked(AXP2101_REG_PWRON_STATUS, &power_on) ||
        axp2101_read_u8_unlocked(AXP2101_REG_PWROFF_STATUS, &power_off) ||
        axp2101_read_u8_unlocked(AXP2101_REG_PWROFF_ENABLE,
                                 &power_off_enable) ||
        axp2101_read_u8_unlocked(AXP2101_REG_POWER_KEY_TIME, &key_level)) {
        return -EIO;
    }
    snapshot->common = common;
    snapshot->power_on_status = power_on;
    snapshot->power_off_status = power_off;
    snapshot->power_off_enable = power_off_enable;
    snapshot->key_level = key_level;
    snapshot->power_on_time = key_level & 0x03;
    snapshot->power_off_time = (key_level >> 2) & 0x03;
    snapshot->read_ok = 1;
    return 0;
}

static int axp2101_read_power_status_unlocked(
    struct axp2101_power_status *status)
{
    u8 raw_status[2];
    u8 percent;
    u16 raw_temperature;
    u8 charge_state;

    if (!status) {
        return -EINVAL;
    }
    memset(status, 0, sizeof(*status));
    status->battery_percent = -1;
    if (axp2101_read_unlocked(AXP2101_REG_STATUS1, raw_status,
                              sizeof(raw_status))) {
        return -EIO;
    }

    status->status1 = raw_status[0];
    status->status2 = raw_status[1];
    status->vbus_good = !!(status->status1 & (1U << 5));
    status->battery_connected = !!(status->status1 & (1U << 3));
    charge_state = status->status2 >> 5;
    status->charging = charge_state == 1;
    status->discharging = charge_state == 2;
    status->standby = charge_state == 0;
    status->vbus_present = !(status->status2 & (1U << 3)) &&
                           status->vbus_good;

    if (status->battery_connected) {
        if (axp2101_read_h5l8_unlocked(AXP2101_REG_ADC_BAT_H,
                                       AXP2101_REG_ADC_BAT_L,
                                       &status->battery_mv) ||
            axp2101_read_u8_unlocked(AXP2101_REG_BAT_PERCENT, &percent)) {
            return -EIO;
        }
        status->battery_percent = percent;
        if (status->battery_mv < 2000) {
            /* Match the ESP port's no-battery false-detection guard. */
            status->battery_connected = 0;
            status->charging = 0;
            status->battery_mv = 0;
            status->battery_percent = -1;
        }
    }
    if (status->vbus_present &&
        axp2101_read_h6l8_unlocked(AXP2101_REG_ADC_VBUS_H,
                                   AXP2101_REG_ADC_VBUS_L,
                                   &status->vbus_mv)) {
        return -EIO;
    }
    if (axp2101_read_h6l8_unlocked(AXP2101_REG_ADC_VSYS_H,
                                   AXP2101_REG_ADC_VSYS_L,
                                   &status->system_mv) ||
        axp2101_read_h6l8_unlocked(AXP2101_REG_ADC_TEMP_H,
                                   AXP2101_REG_ADC_TEMP_L,
                                   &raw_temperature)) {
        return -EIO;
    }

    /* XPowersLib: temperature(C) = 22 + (7274 - ADC) / 20. */
    status->temperature_x10 = 220 + (7274 - (int)raw_temperature) / 2;
    return 0;
}

static void axp2101_update_battery_cache(
    const struct axp2101_power_status *status)
{
    int connected;

    connected = status->battery_connected && status->battery_mv >= 2000;
    axp2101.battery_connected = connected;
    axp2101.battery_charging = connected && status->charging;
    axp2101.battery_mv = connected ? status->battery_mv : 0;
    axp2101.battery_percent = connected ? status->battery_percent : -1;
}

static int axp2101_refresh_unlocked(struct axp2101_power_status *status_out)
{
    struct axp2101_power_status status;
    int ret;

    ret = axp2101_read_power_status_unlocked(&status);
    if (ret) {
        return ret;
    }
    axp2101_update_battery_cache(&status);
    if (status_out) {
        memcpy(status_out, &status, sizeof(*status_out));
    }
    return 0;
}

static void axp2101_log_power_status(
    const struct axp2101_power_status *status)
{
    int temperature;

    if (!status) {
        return;
    }
    temperature = status->temperature_x10;
    printf("[AXP2101] power: BAT=%s CHG=%s DISCHG=%s STBY=%s "
           "SOC=%d%% VBAT=%u mV VBUS=%s/%s %u mV VSYS=%u mV "
           "TEMP=%s%d.%d C\n",
           status->battery_connected ? "present" : "absent",
           status->charging ? "yes" : "no",
           status->discharging ? "yes" : "no",
           status->standby ? "yes" : "no",
           status->battery_percent,
           (unsigned int)status->battery_mv,
           status->vbus_present ? "present" : "absent",
           status->vbus_good ? "good" : "bad",
           (unsigned int)status->vbus_mv,
           (unsigned int)status->system_mv,
           temperature < 0 ? "-" : "",
           temperature < 0 ? -temperature / 10 : temperature / 10,
           temperature < 0 ? -temperature % 10 : temperature % 10);
}

static int axp2101_soft_battery_capacity(u16 battery_mv)
{
    struct battery_capacity_point {
        u16 millivolt;
        int capacity_x10;
    };
    static const struct battery_capacity_point map[] = {
        {3300, 0},
        {3500, 50},
        {3600, 100},
        {3700, 200},
        {3750, 300},
        {3800, 400},
        {3850, 500},
        {3900, 600},
        {3950, 700},
        {4020, 800},
        {4110, 900},
        {4200, 1000},
    };
    int i;

    if (battery_mv <= map[0].millivolt) {
        return map[0].capacity_x10;
    }
    if (battery_mv >= map[ARRAY_SIZE(map) - 1].millivolt) {
        return map[ARRAY_SIZE(map) - 1].capacity_x10;
    }
    for (i = 1; i < ARRAY_SIZE(map); i++) {
        if (battery_mv <= map[i].millivolt) {
            return map[i - 1].capacity_x10 +
                   (battery_mv - map[i - 1].millivolt) *
                   (map[i].capacity_x10 - map[i - 1].capacity_x10) /
                   (map[i].millivolt - map[i - 1].millivolt);
        }
    }
    return 1000;
}

static int axp2101_cached_battery_capacity(void)
{
    int percent = axp2101.battery_percent;

    if (!axp2101.ready || !axp2101.battery_connected) {
        return 1000;
    }
    if (percent > 100) {
        return 1000;
    }
    if (percent > 0) {
        return percent * 10;
    }
    if (axp2101.battery_mv) {
        return axp2101_soft_battery_capacity(axp2101.battery_mv);
    }
    return 0;
}

static void axp2101_notify_event(enum axp2101_event event,
                                 const char *message)
{
    if (message) {
        printf("[AXP2101] %s\n", message);
    }
    if (axp2101.pdata.event_callback) {
        axp2101.pdata.event_callback(event, axp2101.pdata.event_priv);
    }
}

static void axp2101_dispatch_irq_events(u32 active)
{
    struct irq_event_map {
        u32 mask;
        enum axp2101_event event;
        const char *message;
    };
    static const struct irq_event_map events[] = {
        {AXP2101_IRQ_BAT_INSERT, AXP2101_EVENT_BAT_INSERT,
         "battery inserted"},
        {AXP2101_IRQ_BAT_REMOVE, AXP2101_EVENT_BAT_REMOVE,
         "battery removed"},
        {AXP2101_IRQ_CHARGE_START, AXP2101_EVENT_CHARGE_START,
         "charging started"},
        {AXP2101_IRQ_CHARGE_DONE, AXP2101_EVENT_CHARGE_DONE,
         "charging completed"},
        {AXP2101_IRQ_VBUS_INSERT, AXP2101_EVENT_VBUS_INSERT,
         "VBUS inserted"},
        {AXP2101_IRQ_VBUS_REMOVE, AXP2101_EVENT_VBUS_REMOVE,
         "VBUS removed"},
        {AXP2101_IRQ_POWER_KEY_SHORT, AXP2101_EVENT_POWER_KEY_SHORT,
         "power key short press"},
        {AXP2101_IRQ_POWER_KEY_LONG, AXP2101_EVENT_POWER_KEY_LONG,
         "power key long press"},
        {AXP2101_IRQ_POWER_KEY_POSITIVE, AXP2101_EVENT_POWER_KEY_PRESS,
         "power key pressed"},
        {AXP2101_IRQ_POWER_KEY_NEGATIVE, AXP2101_EVENT_POWER_KEY_RELEASE,
         "power key released"},
        {AXP2101_IRQ_WARNING_LEVEL1, AXP2101_EVENT_WARNING_LEVEL1,
         "low-battery warning level 1"},
        {AXP2101_IRQ_WARNING_LEVEL2, AXP2101_EVENT_WARNING_LEVEL2,
         "low-battery warning level 2"},
        {AXP2101_IRQ_GAUGE_WDT_TIMEOUT, AXP2101_EVENT_GAUGE_WDT_TIMEOUT,
         "fuel-gauge watchdog timeout"},
        {AXP2101_IRQ_BAT_CHARGE_OVER_TEMP,
         AXP2101_EVENT_BAT_CHARGE_OVER_TEMP,
         "battery charging over-temperature"},
        {AXP2101_IRQ_BAT_CHARGE_UNDER_TEMP,
         AXP2101_EVENT_BAT_CHARGE_UNDER_TEMP,
         "battery charging under-temperature"},
        {AXP2101_IRQ_BAT_WORK_OVER_TEMP,
         AXP2101_EVENT_BAT_WORK_OVER_TEMP,
         "battery working over-temperature"},
        {AXP2101_IRQ_BAT_WORK_UNDER_TEMP,
         AXP2101_EVENT_BAT_WORK_UNDER_TEMP,
         "battery working under-temperature"},
        {AXP2101_IRQ_LDO_OVER_CURRENT, AXP2101_EVENT_LDO_OVER_CURRENT,
         "LDO over-current"},
        {AXP2101_IRQ_BATFET_OVER_CURRENT,
         AXP2101_EVENT_BATFET_OVER_CURRENT,
         "BATFET over-current"},
        {AXP2101_IRQ_DIE_OVER_TEMP, AXP2101_EVENT_DIE_OVER_TEMP,
         "die over-temperature"},
        {AXP2101_IRQ_CHARGER_TIMEOUT, AXP2101_EVENT_CHARGER_TIMEOUT,
         "charger timeout"},
        {AXP2101_IRQ_BAT_OVER_VOLTAGE, AXP2101_EVENT_BAT_OVER_VOLTAGE,
         "battery over-voltage"},
        {AXP2101_IRQ_WATCHDOG_EXPIRE, AXP2101_EVENT_WATCHDOG_EXPIRE,
         "PMU watchdog expired"},
    };
    int i;

    for (i = 0; i < ARRAY_SIZE(events); i++) {
        if (active & events[i].mask) {
            axp2101_notify_event(events[i].event, events[i].message);
        }
    }
}

static void axp2101_irq_callback(void *priv, unsigned int gpio)
{
    (void)priv;
    (void)gpio;
    if (!axp2101.background_io_suspended) {
        os_sem_post(&axp2101.irq_sem);
    }
}

static int axp2101_configure_irq_gpio(void)
{
    if (axp2101.pdata.irq_io == AXP2101_NO_IRQ_IO) {
        return 0;
    }
    gpio_direction_input(axp2101.pdata.irq_io);
    gpio_set_die(axp2101.pdata.irq_io, 1);
    gpio_set_pull_down(axp2101.pdata.irq_io, 0);
    gpio_set_pull_up(axp2101.pdata.irq_io, 1);
    axp2101.exti_id = exti_init_ext(axp2101.pdata.irq_io, EDGE_NEGATIVE,
                                    axp2101_irq_callback, NULL, 0);
    return axp2101.exti_id < 0 ? -EIO : 0;
}

static int axp2101_apply_rail_config_unlocked(void)
{
    const struct axp2101_rail_setting *setting;
    int rail;

    for (rail = 0; rail < AXP2101_RAIL_COUNT; rail++) {
        setting = &axp2101.pdata.rails[rail];
        if (!setting->configure) {
            continue;
        }
        if (setting->enable &&
            axp2101_set_rail_voltage_unlocked(rail, setting->millivolt)) {
            printf("[AXP2101] rail %d voltage %u mV failed\n",
                   rail, setting->millivolt);
            return -EIO;
        }
        if (axp2101_set_rail_enabled_unlocked(rail, setting->enable)) {
            printf("[AXP2101] rail %d %s failed\n", rail,
                   setting->enable ? "enable" : "disable");
            return -EIO;
        }
        if (setting->enable) {
            printf("[AXP2101] rail %d enabled at %u mV\n",
                   rail, setting->millivolt);
        }
    }
    return 0;
}

static int axp2101_configure_power_key_unlocked(void)
{
    if (axp2101.pdata.power_key_on_time > AXP2101_POWER_ON_2S ||
        axp2101.pdata.power_key_off_time > AXP2101_POWER_OFF_10S) {
        return -EINVAL;
    }
    if (axp2101.pdata.disable_cpu_sldo &&
        axp2101_set_rail_enabled_unlocked(AXP2101_RAIL_CPUSLDO, 0)) {
        return -EIO;
    }
    if (axp2101_update_bits_unlocked(
            AXP2101_REG_PWROFF_ENABLE, (1U << 1) | (1U << 0),
            axp2101.pdata.enable_long_press_shutdown ? 1U << 1 : 0) ||
        axp2101_update_bits_unlocked(
            AXP2101_REG_POWER_KEY_TIME, 0x0f,
            axp2101.pdata.power_key_on_time |
            (axp2101.pdata.power_key_off_time << 2))) {
        return -EIO;
    }
    return 0;
}

static void axp2101_task(void *priv)
{
    u32 poll_ticks;

    (void)priv;
    poll_ticks = ((u64)axp2101.pdata.poll_interval_ms *
                  OS_TICKS_PER_SEC + 999) / 1000;
    if (!poll_ticks) {
        poll_ticks = 1;
    }

    while (!axp2101.stop_requested) {
        int pend_ret;
        struct axp2101_power_status power_status;
        int refresh_ret;
        u32 irq_status = 0;
        u32 active = 0;

        if (axp2101.background_io_suspended) {
            /* Resume/deinit explicitly posts the semaphore. */
            os_sem_pend(&axp2101.irq_sem, 0);
            if (axp2101.stop_requested) {
                break;
            }
            if (axp2101.background_io_suspended) {
                continue;
            }
            /* Resume refreshes latched IRQ/status without another 5 s wait. */
            pend_ret = OS_NO_ERR;
        } else {
            pend_ret = os_sem_pend(&axp2101.irq_sem, poll_ticks);
        }

        if (axp2101.stop_requested) {
            break;
        }
        os_mutex_pend(&axp2101.lock, 0);
        if (axp2101.background_io_suspended) {
            os_mutex_post(&axp2101.lock);
            continue;
        }
        if (pend_ret == OS_NO_ERR &&
            axp2101.pdata.irq_io != AXP2101_NO_IRQ_IO &&
            !axp2101_read_irq_unlocked(&irq_status)) {
            active = irq_status & axp2101.pdata.irq_mask;
        }
        refresh_ret = axp2101_refresh_unlocked(&power_status);
        if (!refresh_ret &&
            (active & AXP2101_IRQ_CHARGE_START) &&
            (!axp2101.battery_connected || axp2101.battery_mv < 2000)) {
            /* Ignore the no-battery false charge-start seen by the ESP port. */
            active &= ~AXP2101_IRQ_CHARGE_START;
        }
        if (irq_status) {
            axp2101_clear_irq_unlocked();
        }
        os_mutex_post(&axp2101.lock);

        if (!refresh_ret && axp2101.pdata.periodic_debug_log &&
            (!axp2101.last_debug_log_ms ||
             (u32)(timer_get_ms() - axp2101.last_debug_log_ms) >=
             axp2101.pdata.poll_interval_ms)) {
            axp2101.last_debug_log_ms = timer_get_ms();
            axp2101_log_power_status(&power_status);
        }

        if (active) {
            axp2101_dispatch_irq_events(active);
        }
    }
}

int axp2101_init(const struct axp2101_platform_data *pdata)
{
    u8 chip_id;
    int ret;

    if (!pdata || !pdata->iic_name || !pdata->iic_name[0] ||
        (!!pdata->iic_lock != !!pdata->iic_unlock)) {
        return -EINVAL;
    }
    if (axp2101.initialized) {
        return 0;
    }

    memset(&axp2101, 0, sizeof(axp2101));
    axp2101.exti_id = -1;
    axp2101.battery_percent = -1;
    memcpy(&axp2101.pdata, pdata, sizeof(*pdata));
    if (!axp2101.pdata.i2c_address) {
        axp2101.pdata.i2c_address = AXP2101_DEFAULT_I2C_ADDRESS;
    }
    if (!axp2101.pdata.poll_interval_ms) {
        axp2101.pdata.poll_interval_ms = AXP2101_DEFAULT_POLL_MS;
    }
    if (!axp2101.pdata.task_priority) {
        axp2101.pdata.task_priority = AXP2101_DEFAULT_TASK_PRIORITY;
    }
    if (!axp2101.pdata.task_stack_size) {
        axp2101.pdata.task_stack_size = AXP2101_DEFAULT_TASK_STACK;
    }

    if (os_mutex_create(&axp2101.lock) != OS_NO_ERR) {
        return -ENOMEM;
    }
    if (os_sem_create(&axp2101.irq_sem, 0) != OS_NO_ERR) {
        os_mutex_del(&axp2101.lock, OS_DEL_ALWAYS);
        return -ENOMEM;
    }
    axp2101.iic = dev_open(axp2101.pdata.iic_name, NULL);
    if (!axp2101.iic) {
        printf("[AXP2101] open %s failed\n", axp2101.pdata.iic_name);
        ret = -ENODEV;
        goto fail;
    }

    os_mutex_pend(&axp2101.lock, 0);
    ret = axp2101_read_u8_unlocked(AXP2101_REG_IC_TYPE, &chip_id);
    if (ret || (chip_id != AXP2101_CHIP_ID &&
                chip_id != AXP2101_CHIP_ID_ALT)) {
        printf("[AXP2101] probe failed: chip id 0x%02x\n",
               ret ? 0xff : chip_id);
        ret = ret ? ret : -ENODEV;
        goto fail_locked;
    }
    printf("[AXP2101] detected chip id 0x%02x on %s address 0x%02x\n",
           chip_id, axp2101.pdata.iic_name, axp2101.pdata.i2c_address);

    if (axp2101.pdata.capture_power_key_snapshot &&
        axp2101_capture_power_key_unlocked(&axp2101.power_key_before)) {
        printf("[AXP2101] power-key snapshot before config failed\n");
    }
    if (axp2101_write_battery_params_unlocked() ||
        axp2101_update_bits_unlocked(AXP2101_REG_CHARGE_GAUGE_WDT,
                                     1U << 3, 1U << 3) ||
        axp2101_configure_power_key_unlocked()) {
        ret = -EIO;
        goto fail_locked;
    }
    if (axp2101.pdata.capture_power_key_snapshot &&
        axp2101_capture_power_key_unlocked(&axp2101.power_key_after)) {
        printf("[AXP2101] power-key snapshot after config failed\n");
    }
    if (axp2101_apply_rail_config_unlocked() ||
        axp2101_configure_measurements_unlocked() ||
        axp2101_configure_charger_unlocked() ||
        axp2101_update_bits_unlocked(AXP2101_REG_CHARGE_GAUGE_WDT,
                                     1U << 0, 0)) {
        ret = -EIO;
        goto fail_locked;
    }
    os_time_dly(50);
    ret = axp2101_refresh_unlocked(NULL);
    os_mutex_post(&axp2101.lock);
    if (ret) {
        goto fail;
    }

    ret = axp2101_configure_irq_gpio();
    if (ret) {
        printf("[AXP2101] configure IRQ GPIO %d failed\n",
               axp2101.pdata.irq_io);
        goto fail;
    }
    axp2101.initialized = 1;
    ret = thread_fork("axp2101", axp2101.pdata.task_priority,
                      axp2101.pdata.task_stack_size, 0,
                      &axp2101.task_pid, axp2101_task, NULL);
    if (ret != OS_NO_ERR) {
        printf("[AXP2101] task creation failed: %d\n", ret);
        axp2101.initialized = 0;
        ret = -ENOMEM;
        goto fail;
    }
    printf("[AXP2101] ready: battery=%s, %u mV, SOC=%d%%\n",
           axp2101.battery_connected ? "present" : "absent",
           axp2101.battery_mv,
           axp2101.battery_percent);
    return 0;

fail_locked:
    os_mutex_post(&axp2101.lock);
fail:
    if (axp2101.exti_id >= 0) {
        exti_uninit(axp2101.exti_id);
        axp2101.exti_id = -1;
    }
    /* The device-IIC node can be shared, so do not close the common handle. */
    axp2101.iic = NULL;
    os_sem_del(&axp2101.irq_sem, OS_DEL_ALWAYS);
    os_mutex_del(&axp2101.lock, OS_DEL_ALWAYS);
    return ret;
}

void axp2101_deinit(void)
{
    if (!axp2101.initialized) {
        return;
    }
    axp2101.stop_requested = 1;
    os_sem_post(&axp2101.irq_sem);
    if (axp2101.task_pid) {
        thread_kill(&axp2101.task_pid, KILL_WAIT);
    }
    if (axp2101.exti_id >= 0) {
        exti_uninit(axp2101.exti_id);
        axp2101.exti_id = -1;
    }
    axp2101.initialized = 0;
    axp2101.ready = 0;
    axp2101.iic = NULL;
    os_sem_del(&axp2101.irq_sem, OS_DEL_ALWAYS);
    os_mutex_del(&axp2101.lock, OS_DEL_ALWAYS);
}

int axp2101_is_ready(void)
{
    return axp2101.initialized && axp2101.ready;
}

int axp2101_set_background_io_suspended(int suspended)
{
    u8 old_state;

    if (!axp2101.initialized) {
        return -ENODEV;
    }
    suspended = !!suspended;
    os_mutex_pend(&axp2101.lock, 0);
    old_state = axp2101.background_io_suspended;
    axp2101.background_io_suspended = suspended;
    os_mutex_post(&axp2101.lock);

    if (old_state != suspended) {
        /* Wake the worker to enter quiet wait or refresh latched state. */
        os_sem_post(&axp2101.irq_sem);
    }
    return 0;
}

int axp2101_background_io_is_suspended(void)
{
    return axp2101.initialized && axp2101.background_io_suspended;
}

int axp2101_refresh(void)
{
    int ret;

    if (!axp2101.initialized) {
        return -ENODEV;
    }
    os_mutex_pend(&axp2101.lock, 0);
    ret = axp2101_refresh_unlocked(NULL);
    os_mutex_post(&axp2101.lock);
    return ret;
}

int axp2101_get_batt_capacity(void)
{
    return axp2101_cached_battery_capacity();
}

u8 axp2101_get_batt_level(void)
{
    int capacity;

    if (!axp2101.ready) {
        return AXP2101_BATTERY_LEVEL_100;
    }
    if (!axp2101.battery_connected || axp2101.battery_charging) {
        return AXP2101_BATTERY_LEVEL_CHARGING;
    }
    capacity = axp2101_cached_battery_capacity();
    if (capacity > 900) {
        return AXP2101_BATTERY_LEVEL_100;
    }
    if (capacity >= 750) {
        return AXP2101_BATTERY_LEVEL_75;
    }
    if (capacity >= 500) {
        return AXP2101_BATTERY_LEVEL_50;
    }
    if (capacity >= 250) {
        return AXP2101_BATTERY_LEVEL_25;
    }
    return AXP2101_BATTERY_LEVEL_0;
}

int axp2101_get_batt_charging(void)
{
    return axp2101.battery_connected ? axp2101.battery_charging : 1;
}

int axp2101_get_batt_connected(void)
{
    return axp2101.battery_connected;
}

u16 axp2101_get_batt_mv(void)
{
    return axp2101.battery_mv;
}

int axp2101_read_power_status(struct axp2101_power_status *status)
{
    int ret;

    if (!axp2101.initialized || !status) {
        return -EINVAL;
    }
    os_mutex_pend(&axp2101.lock, 0);
    ret = axp2101_read_power_status_unlocked(status);
    if (!ret) {
        axp2101_update_battery_cache(status);
    }
    os_mutex_post(&axp2101.lock);
    return ret;
}

int axp2101_get_power_key_snapshot_before(
    struct axp2101_power_key_snapshot *out)
{
    if (!out || !axp2101.power_key_before.captured) {
        return -ENOENT;
    }
    memcpy(out, &axp2101.power_key_before, sizeof(*out));
    return 0;
}

int axp2101_get_power_key_snapshot_after(
    struct axp2101_power_key_snapshot *out)
{
    if (!out || !axp2101.power_key_after.captured) {
        return -ENOENT;
    }
    memcpy(out, &axp2101.power_key_after, sizeof(*out));
    return 0;
}

int axp2101_set_rail_voltage(enum axp2101_rail rail, u16 millivolt)
{
    int ret;

    if (!axp2101.initialized) {
        return -ENODEV;
    }
    os_mutex_pend(&axp2101.lock, 0);
    ret = axp2101_set_rail_voltage_unlocked(rail, millivolt);
    os_mutex_post(&axp2101.lock);
    return ret;
}

int axp2101_set_rail_enabled(enum axp2101_rail rail, int enable)
{
    int ret;

    if (!axp2101.initialized) {
        return -ENODEV;
    }
    os_mutex_pend(&axp2101.lock, 0);
    ret = axp2101_set_rail_enabled_unlocked(rail, enable);
    os_mutex_post(&axp2101.lock);
    return ret;
}

int axp2101_get_rail_voltage(enum axp2101_rail rail, u16 *millivolt)
{
    u8 enable_reg;
    u8 enable_mask;
    u8 voltage_reg;
    u8 value;
    int ret;

    if (!axp2101.initialized || !millivolt) {
        return -EINVAL;
    }
    if (axp2101_get_rail_registers(rail, &enable_reg, &enable_mask,
                                   &voltage_reg)) {
        return -EINVAL;
    }
    (void)enable_reg;
    (void)enable_mask;
    os_mutex_pend(&axp2101.lock, 0);
    ret = axp2101_read_u8_unlocked(voltage_reg, &value);
    if (!ret) {
        ret = axp2101_decode_rail_voltage(rail, value, millivolt);
    }
    os_mutex_post(&axp2101.lock);
    return ret;
}

int axp2101_get_rail_enabled(enum axp2101_rail rail)
{
    u8 enable_reg;
    u8 enable_mask;
    u8 voltage_reg;
    u8 value;
    int ret;

    if (!axp2101.initialized) {
        return -ENODEV;
    }
    if (axp2101_get_rail_registers(rail, &enable_reg, &enable_mask,
                                   &voltage_reg)) {
        return -EINVAL;
    }
    (void)voltage_reg;
    os_mutex_pend(&axp2101.lock, 0);
    ret = axp2101_read_u8_unlocked(enable_reg, &value);
    os_mutex_post(&axp2101.lock);
    return ret ? ret : !!(value & enable_mask);
}

int axp2101_read_register(u8 reg, u8 *data, u8 len)
{
    int ret;

    if (!axp2101.initialized || !data || !len) {
        return -EINVAL;
    }
    os_mutex_pend(&axp2101.lock, 0);
    ret = axp2101_read_unlocked(reg, data, len);
    os_mutex_post(&axp2101.lock);
    return ret;
}

int axp2101_write_register(u8 reg, const u8 *data, u8 len)
{
    int ret;

    if (!axp2101.initialized || !data || !len) {
        return -EINVAL;
    }
    os_mutex_pend(&axp2101.lock, 0);
    ret = axp2101_write_unlocked(reg, data, len);
    os_mutex_post(&axp2101.lock);
    return ret;
}

int axp2101_update_register_bits(u8 reg, u8 mask, u8 value)
{
    int ret;

    if (!axp2101.initialized) {
        return -ENODEV;
    }
    os_mutex_pend(&axp2101.lock, 0);
    ret = axp2101_update_bits_unlocked(reg, mask, value);
    os_mutex_post(&axp2101.lock);
    return ret;
}

int axp2101_shutdown(void)
{
    return axp2101_update_register_bits(AXP2101_REG_COMMON_CONFIG,
                                        1U << 0, 1U << 0);
}

void axp2101_power_off(void)
{
    axp2101_shutdown();
}
