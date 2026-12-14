#include "stm32h7xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

#define LED_PORT          GPIOE
#define LED_PIN           GPIO_PIN_1
#define LED_CLK_ENABLE()  __HAL_RCC_GPIOE_CLK_ENABLE()

#define APP_START_ADDR    0x08020000UL
#define APP_FLASH_END     0x08100000UL   /* Bank1 結尾，app 在 Bank1 內 */

typedef void (*pFunction)(void);

static void Busy_Delay(volatile uint32_t loops)
{
    while (loops-- > 0U)
    {
        __NOP();
    }
}

static void Boot_LED_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    LED_CLK_ENABLE();
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);

    gpio.Pin   = LED_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LED_PORT, &gpio);
}

static void Boot_LED_Blink(uint32_t times, uint32_t delay)
{
    for (uint32_t i = 0U; i < times; i++)
    {
        HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);
        Busy_Delay(delay);
        HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);
        Busy_Delay(delay);
    }
}

/* MSP 落在 DTCM(0x20000000~0x20020000) 或 AXI SRAM(0x24000000~0x24080000) 都算合法 */
static bool Msp_IsValid(uint32_t msp)
{
    return (msp >  0x20000000UL && msp <= 0x20020000UL) ||
           (msp >  0x24000000UL && msp <= 0x24080000UL);
}

/*
 * 回傳值（只有失敗才會 return）：
 *   1 = app 的 MSP 不合法（0x08020000 空的或內容不對）
 *   2 = app 的 Reset vector 不合法
 */
static uint32_t JumpToApp(uint32_t app_addr)
{
    uint32_t app_msp   = *(volatile uint32_t *)app_addr;
    uint32_t app_reset = *(volatile uint32_t *)(app_addr + 4U);

    if (!Msp_IsValid(app_msp))
    {
        return 1U;
    }
    if (((app_reset & 1U) == 0U) || (app_reset < app_addr) || (app_reset >= APP_FLASH_END))
    {
        return 2U;
    }

    /* 標記：檢查都通過，即將跳轉。快閃 5 下（要在 GPIO DeInit 之前） */
    Boot_LED_Blink(5U, 500000U);
    __disable_irq();
    SCB->VTOR = app_addr;
    __DSB();
    __ISB();
    __asm volatile (
        "msr msp, %0 \n"
        "bx   %1     \n"
        : : "r" (app_msp), "r" (app_reset) : );

    for (;;) {}
}

int main(void)
{
    Boot_LED_Init();
    Boot_LED_Blink(3U, 4000000U);          /* bootloader 開機：慢閃 3 下 */

    uint32_t err = JumpToApp(APP_START_ADDR);   /* 成功就不會回來 */

    /* 走到這裡 = 跳轉失敗，用閃燈次數表示原因，閃完停頓後重複 */
    for (;;)
    {
        Boot_LED_Blink(err, 4000000U);
        Busy_Delay(16000000U);
    }
}