#include "main.h"
#include "can.h"
#include "gpio.h"
#include "tim.h"
#include "usart.h"

#include "fbl_flash.h"
#include "fbl_shared.h"
#include "fbl_uds.h"

#include <stdio.h>

void SystemClock_Config(void);
static void MPU_Config(void);

typedef void (*pFblAppEntry)(void);

static void fbl_jump_to_application(uint32_t vtor_addr)
{
    uint32_t msp_val       = *(volatile uint32_t *)vtor_addr;
    uint32_t reset_handler = *(volatile uint32_t *)(vtor_addr + 4U);
    uint32_t reset_addr    = reset_handler & ~1U;

    if ((msp_val < (FBL_SRAM_START + 0x400U)) || (msp_val > FBL_SRAM_END) ||
        ((msp_val & 0x7U) != 0U) || ((reset_handler & 1U) == 0U) ||
        (reset_addr < vtor_addr) || (reset_addr >= FBL_FLASH_END)) {
        return;
    }

    __disable_irq();

    (void)HAL_CAN_Stop(&hcan1);
    (void)HAL_CAN_DeInit(&hcan1);
    (void)HAL_TIM_Base_Stop(&htim2);
    (void)HAL_TIM_Base_DeInit(&htim2);
    (void)HAL_UART_DeInit(&huart1);
    (void)HAL_DeInit();

    SysTick->CTRL = 0U;
    SysTick->LOAD = 0U;
    SysTick->VAL  = 0U;

    for (uint32_t i = 0U; i < 8U; i++) {
        NVIC->ICER[i] = 0xFFFFFFFFU;
        NVIC->ICPR[i] = 0xFFFFFFFFU;
    }

#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U) {
        SCB_CleanInvalidateDCache();
        SCB_DisableDCache();
    }
#endif
#if defined(__ICACHE_PRESENT) && (__ICACHE_PRESENT == 1U)
    if ((SCB->CCR & SCB_CCR_IC_Msk) != 0U) {
        SCB_DisableICache();
        SCB_InvalidateICache();
    }
#endif

    HAL_MPU_Disable();

    SCB->VTOR = vtor_addr;
    __DSB();
    __ISB();

    __set_CONTROL(0U);
    __set_MSP(msp_val);
    __DSB();
    __ISB();

    pFblAppEntry app_entry = (pFblAppEntry)reset_handler;
    app_entry();

    for (;;) {
    }
}

int main(void)
{
    MPU_Config();
    SCB_EnableICache();
    SCB_EnableDCache();

    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_USART1_UART_Init();
    MX_CAN1_Init();
    MX_TIM2_Init();

    SYN_ParamStore meta_store;
    SYN_FBL_BootMeta meta;
    (void)fbl_meta_init_or_load(&meta_store, &meta);

    uint32_t handover = fbl_handover_peek();
    bool key0_forced = (HAL_GPIO_ReadPin(KEY0_GPIO_Port, KEY0_Pin) == GPIO_PIN_RESET);
    bool enter_prog = false;
    uint8_t active_slot = meta.active_slot;

    if (handover == FBL_HANDOVER_ENTER_PROG) {
        fbl_handover_clear();
        enter_prog = true;
    } else if (!key0_forced) {
        uint8_t target_slot = FBL_SLOT_NONE;
        bool rolled_back = false;
        if (fbl_select_boot_slot(&meta_store, &meta, &target_slot, &rolled_back)) {
            uint32_t vtor_addr = fbl_slot_base(target_slot) + FBL_APP_VECTOR_OFFSET;
            if (rolled_back) {
                printf("[FBL] Auto-rollback triggered -> booting slot %u @ 0x%08lX\r\n",
                       (unsigned int)target_slot, (unsigned long)vtor_addr);
            } else {
                printf("[FBL] Booting slot %u @ 0x%08lX\r\n",
                       (unsigned int)target_slot, (unsigned long)vtor_addr);
            }
            fbl_jump_to_application(vtor_addr);
        }
    }

    printf("[FBL] Entering UDS Flash Bootloader (prog=%u, active_slot=%u)\r\n",
           enter_prog ? 1U : 0U, (unsigned int)active_slot);

    fbl_uds_init(enter_prog, &meta_store, &meta, active_slot);

    uint32_t last_us = __HAL_TIM_GET_COUNTER(&htim2);
    uint32_t led_tick = HAL_GetTick();

    while (1) {
        uint32_t now_us = __HAL_TIM_GET_COUNTER(&htim2);
        uint32_t dt_us = now_us - last_us;
        last_us = now_us;

        fbl_uds_loop_us(dt_us);

        if ((HAL_GetTick() - led_tick) >= 250U) {
            led_tick = HAL_GetTick();
            HAL_GPIO_TogglePin(LED0_GPIO_Port, LED0_Pin);
        }
        HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin,
                          fbl_uds_is_downloading() ? GPIO_PIN_RESET : GPIO_PIN_SET);
    }
}

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM = 25;
    RCC_OscInitStruct.PLL.PLLN = 432;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ = 2;
    RCC_OscInitStruct.PLL.PLLR = 2;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    if (HAL_PWREx_EnableOverDrive() != HAL_OK) {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                  RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_7) != HAL_OK) {
        Error_Handler();
    }
}

static void MPU_Config(void)
{
    MPU_Region_InitTypeDef MPU_InitStruct = {0};

    HAL_MPU_Disable();

    MPU_InitStruct.Enable = MPU_REGION_ENABLE;
    MPU_InitStruct.Number = MPU_REGION_NUMBER0;
    MPU_InitStruct.BaseAddress = 0x0U;
    MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
    MPU_InitStruct.SubRegionDisable = 0x87U;
    MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
    MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
    MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
    MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
    MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
    MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

    HAL_MPU_ConfigRegion(&MPU_InitStruct);
    HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) {
    }
}
