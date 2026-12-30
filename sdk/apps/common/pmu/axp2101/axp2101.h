#ifndef AXP2101_H
#define AXP2101_H

#include "generic/typedef.h"

#ifdef __cplusplus
extern "C" {
#endif

#define AXP2101_DEFAULT_I2C_ADDRESS          0x34
#define AXP2101_NO_IRQ_IO                    (-1)
#define AXP2101_BATTERY_PARAM_SIZE           128

#define AXP2101_IRQ_BAT_WORK_UNDER_TEMP      (1UL << 0)
#define AXP2101_IRQ_BAT_WORK_OVER_TEMP       (1UL << 1)
#define AXP2101_IRQ_BAT_CHARGE_UNDER_TEMP    (1UL << 2)
#define AXP2101_IRQ_BAT_CHARGE_OVER_TEMP     (1UL << 3)
#define AXP2101_IRQ_GAUGE_NEW_SOC            (1UL << 4)
#define AXP2101_IRQ_GAUGE_WDT_TIMEOUT        (1UL << 5)
#define AXP2101_IRQ_WARNING_LEVEL1           (1UL << 6)
#define AXP2101_IRQ_WARNING_LEVEL2           (1UL << 7)
#define AXP2101_IRQ_POWER_KEY_POSITIVE       (1UL << 8)
#define AXP2101_IRQ_POWER_KEY_NEGATIVE       (1UL << 9)
#define AXP2101_IRQ_POWER_KEY_LONG           (1UL << 10)
#define AXP2101_IRQ_POWER_KEY_SHORT          (1UL << 11)
#define AXP2101_IRQ_BAT_REMOVE               (1UL << 12)
#define AXP2101_IRQ_BAT_INSERT               (1UL << 13)
#define AXP2101_IRQ_VBUS_REMOVE              (1UL << 14)
#define AXP2101_IRQ_VBUS_INSERT              (1UL << 15)
#define AXP2101_IRQ_BAT_OVER_VOLTAGE         (1UL << 16)
#define AXP2101_IRQ_CHARGER_TIMEOUT           (1UL << 17)
#define AXP2101_IRQ_DIE_OVER_TEMP            (1UL << 18)
#define AXP2101_IRQ_CHARGE_START             (1UL << 19)
#define AXP2101_IRQ_CHARGE_DONE              (1UL << 20)
#define AXP2101_IRQ_BATFET_OVER_CURRENT      (1UL << 21)
#define AXP2101_IRQ_LDO_OVER_CURRENT         (1UL << 22)
#define AXP2101_IRQ_WATCHDOG_EXPIRE          (1UL << 23)
#define AXP2101_IRQ_ALL                      0x00ffffffUL

enum axp2101_rail {
    AXP2101_RAIL_DCDC1 = 0,
    AXP2101_RAIL_DCDC2,
    AXP2101_RAIL_DCDC3,
    AXP2101_RAIL_DCDC4,
    AXP2101_RAIL_DCDC5,
    AXP2101_RAIL_ALDO1,
    AXP2101_RAIL_ALDO2,
    AXP2101_RAIL_ALDO3,
    AXP2101_RAIL_ALDO4,
    AXP2101_RAIL_BLDO1,
    AXP2101_RAIL_BLDO2,
    AXP2101_RAIL_CPUSLDO,
    AXP2101_RAIL_DLDO1,
    AXP2101_RAIL_DLDO2,
    AXP2101_RAIL_COUNT,
};

enum axp2101_power_key_on_time {
    AXP2101_POWER_ON_128MS = 0,
    AXP2101_POWER_ON_512MS,
    AXP2101_POWER_ON_1S,
    AXP2101_POWER_ON_2S,
};

enum axp2101_power_key_off_time {
    AXP2101_POWER_OFF_4S = 0,
    AXP2101_POWER_OFF_6S,
    AXP2101_POWER_OFF_8S,
    AXP2101_POWER_OFF_10S,
};

enum axp2101_battery_level {
    AXP2101_BATTERY_LEVEL_0 = 0,
    AXP2101_BATTERY_LEVEL_25 = 25,
    AXP2101_BATTERY_LEVEL_50 = 50,
    AXP2101_BATTERY_LEVEL_75 = 75,
    AXP2101_BATTERY_LEVEL_100 = 100,
    AXP2101_BATTERY_LEVEL_CHARGING = 0xff,
};

enum axp2101_event {
    AXP2101_EVENT_BAT_INSERT = 0,
    AXP2101_EVENT_BAT_REMOVE,
    AXP2101_EVENT_CHARGE_START,
    AXP2101_EVENT_CHARGE_DONE,
    AXP2101_EVENT_VBUS_INSERT,
    AXP2101_EVENT_VBUS_REMOVE,
    AXP2101_EVENT_POWER_KEY_SHORT,
    AXP2101_EVENT_POWER_KEY_LONG,
    AXP2101_EVENT_POWER_KEY_PRESS,
    AXP2101_EVENT_POWER_KEY_RELEASE,
    AXP2101_EVENT_WARNING_LEVEL1,
    AXP2101_EVENT_WARNING_LEVEL2,
    AXP2101_EVENT_GAUGE_WDT_TIMEOUT,
    AXP2101_EVENT_BAT_CHARGE_OVER_TEMP,
    AXP2101_EVENT_BAT_CHARGE_UNDER_TEMP,
    AXP2101_EVENT_BAT_WORK_OVER_TEMP,
    AXP2101_EVENT_BAT_WORK_UNDER_TEMP,
    AXP2101_EVENT_LDO_OVER_CURRENT,
    AXP2101_EVENT_BATFET_OVER_CURRENT,
    AXP2101_EVENT_DIE_OVER_TEMP,
    AXP2101_EVENT_CHARGER_TIMEOUT,
    AXP2101_EVENT_BAT_OVER_VOLTAGE,
    AXP2101_EVENT_WATCHDOG_EXPIRE,
};

struct axp2101_rail_setting {
    u16 millivolt;
    u8 configure;
    u8 enable;
};

struct axp2101_charger_config {
    u16 vbus_voltage_limit_mv;
    u16 vbus_current_limit_ma;
    u16 sys_power_down_mv;
    u16 precharge_current_ma;
    u16 charge_current_ma;
    u16 termination_current_ma;
    u16 charge_target_voltage_mv;
    u16 button_battery_voltage_mv;
    u8 low_battery_warning_percent;
    u8 low_battery_shutdown_percent;
    u8 configure;
};

struct axp2101_platform_data {
    const char *iic_name;
    u8 i2c_address;
    int irq_io;
    u32 irq_mask;
    u32 poll_interval_ms;
    int task_priority;
    int task_stack_size;

    /* Optional whole-transaction lock for a controller shared with other ICs. */
    void (*iic_lock)(void *priv);
    void (*iic_unlock)(void *priv);
    void *iic_lock_priv;

    const u8 *battery_params;
    u16 battery_params_size;
    u8 write_battery_params;
    u8 disable_cpu_sldo;
    u8 enable_long_press_shutdown;
    u8 power_key_on_time;
    u8 power_key_off_time;
    u8 capture_power_key_snapshot;
    u8 periodic_debug_log;

    struct axp2101_charger_config charger;
    struct axp2101_rail_setting rails[AXP2101_RAIL_COUNT];

    void (*event_callback)(enum axp2101_event event, void *priv);
    void *event_priv;
};

struct axp2101_power_key_snapshot {
    u8 captured;
    u8 read_ok;
    int common;
    int power_on_status;
    int power_off_status;
    int power_off_enable;
    int key_level;
    int power_on_time;
    int power_off_time;
};

struct axp2101_power_status {
    u8 status1;
    u8 status2;
    u8 battery_connected;
    u8 charging;
    u8 discharging;
    u8 standby;
    u8 vbus_present;
    u8 vbus_good;
    int battery_percent;
    u16 battery_mv;
    u16 vbus_mv;
    u16 system_mv;
    int temperature_x10;
};

/*
 * 驱动是单实例的；IIC 地址使用 7-bit 表示。底层每次事务通过杰里 device
 * IIC 的 START/STOP 由多次 ioctl 组成；和其他客户共享控制器时，板级必须
 * 通过 iic_lock/iic_unlock 保护整笔事务。
 */
int axp2101_init(const struct axp2101_platform_data *pdata);
void axp2101_deinit(void);
int axp2101_is_ready(void);
/*
 * Suspend/resume runtime register traffic without undoing the PMU setup.
 * Cached battery getters remain available while suspended. Resuming wakes
 * the worker immediately so IRQ state and measurements are refreshed.
 */
int axp2101_set_background_io_suspended(int suspended);
int axp2101_background_io_is_suspended(void);
int axp2101_refresh(void);

/* 电量单位为 0.1%，返回范围 0..1000；离线或未装电池沿用 ESP 行为返回 1000。 */
int axp2101_get_batt_capacity(void);
u8 axp2101_get_batt_level(void);
int axp2101_get_batt_charging(void);
int axp2101_get_batt_connected(void);
u16 axp2101_get_batt_mv(void);

int axp2101_read_power_status(struct axp2101_power_status *status);
int axp2101_get_power_key_snapshot_before(struct axp2101_power_key_snapshot *out);
int axp2101_get_power_key_snapshot_after(struct axp2101_power_key_snapshot *out);

int axp2101_set_rail_voltage(enum axp2101_rail rail, u16 millivolt);
int axp2101_set_rail_enabled(enum axp2101_rail rail, int enable);
int axp2101_get_rail_voltage(enum axp2101_rail rail, u16 *millivolt);
int axp2101_get_rail_enabled(enum axp2101_rail rail);

int axp2101_read_register(u8 reg, u8 *data, u8 len);
int axp2101_write_register(u8 reg, const u8 *data, u8 len);
int axp2101_update_register_bits(u8 reg, u8 mask, u8 value);

int axp2101_shutdown(void);
void axp2101_power_off(void);

#ifdef __cplusplus
}
#endif

#endif
