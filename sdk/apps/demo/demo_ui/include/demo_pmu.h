#ifndef DEMO_PMU_H
#define DEMO_PMU_H

int demo_iic0_mutex_init(void);
void demo_iic0_lock(void *unused);
void demo_iic0_unlock(void *unused);
int demo_pmu_init(void);

#endif
