#ifndef GIMBAL_IMU_BUS_H
#define GIMBAL_IMU_BUS_H

#include "platform.h"

/* Only one in flight. The caller owns the buffer until completion. */
void imu_begin(uint8_t addr, uint8_t reg, uint8_t *data, uint8_t len, bool read);
int imu_progress(void);  /* 0 pending, 1 STOP seen, -1 error or timeout */
bool bmi088_init(void);
#endif
