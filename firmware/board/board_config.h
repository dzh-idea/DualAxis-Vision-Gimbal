#ifndef GIMBAL_BOARD_CONFIG_H
#define GIMBAL_BOARD_CONFIG_H

/* MB1367 G474RE C05 candidate pinout. Check straps and bridges on the board.
 * Move pins as a pair on the same GPIO bank or split setup accordingly. */
#define MOTOR_GPIO GPIOC
#define MOTOR_TX   LL_GPIO_PIN_4
#define MOTOR_RX   LL_GPIO_PIN_5
#define MOTOR_AF   LL_GPIO_AF_7       /* USART1 */
#define PI_GPIO    GPIOC
#define PI_TX      LL_GPIO_PIN_10
#define PI_RX      LL_GPIO_PIN_11
#define PI_AF      LL_GPIO_AF_7       /* USART3, CN7-1 / CN7-2 */
#define VCP_GPIO   GPIOA
#define VCP_TX     LL_GPIO_PIN_2
#define VCP_RX     LL_GPIO_PIN_3
#define VCP_AF     LL_GPIO_AF_12      /* LPUART1 */
#define IMU_GPIO   GPIOB
#define IMU_SCL    LL_GPIO_PIN_8
#define IMU_SDA    LL_GPIO_PIN_9
#define IMU_AF     LL_GPIO_AF_4       /* I2C1 */
#define BOARD_UART_BAUD 115200u
#define BOARD_CPU_HZ 80000000u
/* PCLK1 80 MHz, prescaler 8, SCLDEL 5, SDADEL 2, SCLH 11, SCLL 14
 * in 100 ns ticks, analog filter on. Verify rise times and external pull-ups. */
#define IMU_TIMING 0x70420A0Du
#define BMI_ACC_ADDR 0x19u            /* 7-bit, strap alternatives 0x18/0x68 */
#define BMI_GYR_ADDR 0x69u
#define BMI_MAX_SKEW_US 3000u
#define BMI_MAX_AGE_US  4000u
#endif
