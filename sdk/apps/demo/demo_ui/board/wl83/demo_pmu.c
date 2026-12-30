#include "app_config.h"
#if TCFG_DEMO_AXP2101_ENABLE
#include "demo_pmu.h"
#include "system/includes.h"
#include "device/gpio.h"
#include "pmu/axp2101/axp2101.h"

static OS_MUTEX n7_shared_iic0;
static int mutex_ready;

int demo_iic0_mutex_init(void)
{
    mutex_ready = os_mutex_create(&n7_shared_iic0) == OS_NO_ERR;
    return mutex_ready ? 0 : -ENOMEM;
}

void demo_iic0_lock(void *unused)
{
    if (mutex_ready) {
        os_mutex_pend(&n7_shared_iic0, 0);
    }
}

void demo_iic0_unlock(void *unused)
{
    if (mutex_ready) {
        os_mutex_post(&n7_shared_iic0);
    }
}

int demo_pmu_init(void)
{
    static const struct axp2101_platform_data config = {
        .iic_name = "iic0",
        .i2c_address = AXP2101_DEFAULT_I2C_ADDRESS,
        .irq_io = TCFG_DEMO_PMU_IRQ_IO,
        .irq_mask = AXP2101_IRQ_BAT_INSERT | AXP2101_IRQ_BAT_REMOVE |
                    AXP2101_IRQ_VBUS_INSERT | AXP2101_IRQ_VBUS_REMOVE |
                    AXP2101_IRQ_CHARGE_START | AXP2101_IRQ_CHARGE_DONE,
        .iic_lock = demo_iic0_lock,
        .iic_unlock = demo_iic0_unlock,
        .enable_long_press_shutdown = 1,
        .power_key_on_time = AXP2101_POWER_ON_1S,
        .power_key_off_time = AXP2101_POWER_OFF_4S,
        .rails = {
            [AXP2101_RAIL_ALDO1] = { .configure = 1, .enable = 1, .millivolt = 1800 },
        },
    };
    if (!mutex_ready) {
        return -ENOMEM;
    }
    int err = axp2101_init(&config);
    if (err) {
        return err;
    }
    u16 mv = 0;
    if (axp2101_get_rail_voltage(AXP2101_RAIL_ALDO1, &mv) ||
        axp2101_get_rail_enabled(AXP2101_RAIL_ALDO1) != 1 || mv != 1800) {
        return -EIO;
    }
    printf("[demo_pmu] ALDO1 enabled, %u mV\n", (unsigned)mv);
    return 0;
}
#endif
