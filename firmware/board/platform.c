#include "platform.h"
#include "board_config.h"
#include "imu_bus.h"
#include "stm32g4xx_ll_bus.h"
#include "stm32g4xx_ll_gpio.h"
#include "stm32g4xx_ll_i2c.h"
#include "stm32g4xx_ll_iwdg.h"
#include "stm32g4xx_ll_lpuart.h"
#include "stm32g4xx_ll_pwr.h"
#include "stm32g4xx_ll_rcc.h"
#include "stm32g4xx_ll_system.h"
#include "stm32g4xx_ll_tim.h"
#include "stm32g4xx_ll_usart.h"
#include <string.h>

static uint32_t reset_flags;
/* ST's Reset_Handler invokes newlib's __libc_init_array. No hosted crt0 or
 * crti is linked, and this freestanding C image has no _init work. */
void _init(void) {}

static USART_TypeDef *const uart[PORT_COUNT] = { USART1, USART3, LPUART1 };
static struct Channel {
    uint8_t tx[128], rx[256];
    volatile uint8_t head, tail;        /* one writer per index, modulo 256 */
    volatile uint8_t out_pos, out_len;
    volatile uint32_t errors;
} channel[PORT_COUNT];

uint32_t platform_reset_flags(void) { return reset_flags; }
uint32_t platform_us(void) { return LL_TIM_GetCounter(TIM2); }
void platform_watchdog(void) { LL_IWDG_ReloadCounter(IWDG); }

static void fatal(void)
{
    __disable_irq();  /* stop servicing motion, let IWDG reset to disarmed */
    for (;;) __NOP();
}
void HardFault_Handler(void) { fatal(); }
void NMI_Handler(void) { fatal(); }
void MemManage_Handler(void) { fatal(); }
void UsageFault_Handler(void) { fatal(); }
void BusFault_Handler(void) { fatal(); }

/* Reset enters on HSI16. IWDG is already running during all ready waits. */
static void clocks(void)
{
    LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_PWR);
    LL_PWR_SetRegulVoltageScaling(LL_PWR_REGU_VOLTAGE_SCALE1);
    while (LL_PWR_IsActiveFlag_VOS()) {}
    LL_FLASH_SetLatency(LL_FLASH_LATENCY_4);
    while (LL_FLASH_GetLatency() != LL_FLASH_LATENCY_4) {}
    LL_RCC_HSI_Enable();
    while (!LL_RCC_HSI_IsReady()) {}
    LL_RCC_PLL_ConfigDomain_SYS(LL_RCC_PLLSOURCE_HSI, LL_RCC_PLLM_DIV_2,
                                20, LL_RCC_PLLR_DIV_2);
    LL_RCC_PLL_EnableDomain_SYS();
    LL_RCC_PLL_Enable();
    while (!LL_RCC_PLL_IsReady()) {}
    LL_RCC_SetAHBPrescaler(LL_RCC_SYSCLK_DIV_1);
    LL_RCC_SetAPB1Prescaler(LL_RCC_APB1_DIV_1);
    LL_RCC_SetAPB2Prescaler(LL_RCC_APB2_DIV_1);
    LL_RCC_SetSysClkSource(LL_RCC_SYS_CLKSOURCE_PLL);
    while (LL_RCC_GetSysClkSource() != LL_RCC_SYS_CLKSOURCE_STATUS_PLL) {}
    SystemCoreClockUpdate();
    if (SystemCoreClock != BOARD_CPU_HZ) fatal();
    LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOA | LL_AHB2_GRP1_PERIPH_GPIOB |
                             LL_AHB2_GRP1_PERIPH_GPIOC);
    LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM2 | LL_APB1_GRP1_PERIPH_I2C1 |
                             LL_APB1_GRP1_PERIPH_USART3);
    LL_APB1_GRP2_EnableClock(LL_APB1_GRP2_PERIPH_LPUART1);
    LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_USART1);
    LL_TIM_SetPrescaler(TIM2, BOARD_CPU_HZ / 1000000u - 1u);
    LL_TIM_SetAutoReload(TIM2, UINT32_MAX);
    LL_TIM_GenerateEvent_UPDATE(TIM2);
    LL_TIM_EnableCounter(TIM2);
}

static void pin(GPIO_TypeDef *gpio, uint32_t bit, uint32_t af, bool i2c)
{
    LL_GPIO_SetPinPull(gpio, bit, i2c ? LL_GPIO_PULL_NO : LL_GPIO_PULL_UP);
    LL_GPIO_SetPinSpeed(gpio, bit, LL_GPIO_SPEED_FREQ_HIGH);
    LL_GPIO_SetPinOutputType(gpio, bit, i2c ? LL_GPIO_OUTPUT_OPENDRAIN : LL_GPIO_OUTPUT_PUSHPULL);
    if (bit < LL_GPIO_PIN_8) LL_GPIO_SetAFPin_0_7(gpio, bit, af);
    else LL_GPIO_SetAFPin_8_15(gpio, bit, af);
    LL_GPIO_SetPinMode(gpio, bit, LL_GPIO_MODE_ALTERNATE);
}

static void uart_start(unsigned port, IRQn_Type irq)
{
    USART_TypeDef *u = uart[port];
    u->CR1 = 0;  /* 8 bits, no parity, FIFO off */
    u->CR2 = 0;  /* 1 stop bit */
    u->CR3 = USART_CR3_EIE;
    if (port == PORT_DEBUG)
        LL_LPUART_SetBaudRate(u, BOARD_CPU_HZ, LL_LPUART_PRESCALER_DIV1, BOARD_UART_BAUD);
    else
        LL_USART_SetBaudRate(u, BOARD_CPU_HZ, LL_USART_PRESCALER_DIV1,
                             LL_USART_OVERSAMPLING_16, BOARD_UART_BAUD);
    u->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    const uint32_t mask = USART_ISR_TEACK | USART_ISR_REACK;
    while ((u->ISR & mask) != mask) {}
    NVIC_SetPriority(irq, 1u + port);
    NVIC_EnableIRQ(irq);
}

static void uart_interrupt(unsigned port)
{
    struct Channel *c = &channel[port];
    USART_TypeDef *u = uart[port];
    const uint32_t isr = u->ISR;
    if (isr & (USART_ISR_ORE | USART_ISR_NE | USART_ISR_FE | USART_ISR_PE)) {
        ++c->errors;
        if (isr & USART_ISR_RXNE) (void)u->RDR;
        u->ICR = USART_ICR_ORECF | USART_ICR_NECF | USART_ICR_FECF | USART_ICR_PECF;
    } else if (isr & USART_ISR_RXNE) {
        uint8_t byte = (uint8_t)u->RDR;
        uint8_t next = (uint8_t)(c->head + 1u);
        if (next == c->tail) ++c->errors;
        else {
            c->rx[c->head] = byte;
            __DMB();
            c->head = next;
        }
    }
    if ((isr & USART_ISR_TXE) && (u->CR1 & USART_CR1_TXEIE)) {
        u->TDR = c->tx[c->out_pos++];
        if (c->out_pos == c->out_len) u->CR1 &= ~USART_CR1_TXEIE;
    }
}
void USART1_IRQHandler(void) { uart_interrupt(PORT_MOTOR); }
void USART3_IRQHandler(void) { uart_interrupt(PORT_PI); }
void LPUART1_IRQHandler(void) { uart_interrupt(PORT_DEBUG); }

bool platform_rx(unsigned port, uint8_t *byte)
{
    if (port >= PORT_COUNT || !byte) return false;
    struct Channel *c = &channel[port];
    if (c->head == c->tail) return false;
    __DMB();
    *byte = c->rx[c->tail];
    __DMB();
    ++c->tail;
    return true;
}

bool platform_tx_idle(unsigned port)
{
    return port < PORT_COUNT && !(uart[port]->CR1 & USART_CR1_TXEIE)
        && (uart[port]->ISR & USART_ISR_TC) != 0u;
}

bool platform_tx(unsigned port, const uint8_t *data, size_t len)
{
    if (!data || !len || len > sizeof channel[0].tx || !platform_tx_idle(port))
        return false;
    struct Channel *c = &channel[port];
    memcpy(c->tx, data, len);
    c->out_len = (uint8_t)len;
    c->out_pos = 0;
    __DMB();
    uart[port]->CR1 |= USART_CR1_TXEIE;
    return true;
}

uint32_t platform_errors(unsigned port)
{
    return port < PORT_COUNT ? channel[port].errors : UINT32_MAX;
}

bool platform_init(void)
{
    reset_flags = RCC->CSR;
    RCC->CSR |= RCC_CSR_RMVF;
    LL_IWDG_Enable(IWDG);
    LL_IWDG_EnableWriteAccess(IWDG);
    LL_IWDG_SetPrescaler(IWDG, LL_IWDG_PRESCALER_32);
    LL_IWDG_SetReloadCounter(IWDG, 499);  /* nominal 500 ms at LSI 32 kHz */
    while (!LL_IWDG_IsReady(IWDG)) {}
    platform_watchdog();
    clocks();
    pin(IMU_GPIO, IMU_SDA, IMU_AF, true);
    pin(IMU_GPIO, IMU_SCL, IMU_AF, true);
    LL_I2C_SetTiming(I2C1, IMU_TIMING);
    LL_I2C_Enable(I2C1);
    bool imu_ok = bmi088_init();
    platform_watchdog();

    /* Enable UARTs last so no boot-time commands enter a receive queue. */
    pin(MOTOR_GPIO, MOTOR_TX, MOTOR_AF, false);
    pin(MOTOR_GPIO, MOTOR_RX, MOTOR_AF, false);
    pin(PI_GPIO, PI_TX, PI_AF, false);
    pin(PI_GPIO, PI_RX, PI_AF, false);
    pin(VCP_GPIO, VCP_TX, VCP_AF, false);
    pin(VCP_GPIO, VCP_RX, VCP_AF, false);
    uart_start(PORT_MOTOR, USART1_IRQn);
    uart_start(PORT_PI, USART3_IRQn);
    uart_start(PORT_DEBUG, LPUART1_IRQn);
    return imu_ok;
}
