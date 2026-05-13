/************************************************************************************************/
/**
* @file               main.c
* @author             MCU Ecosystem Development Team
* @brief              应用程序入口，负责系统时钟、基础外设和任务调度器初始化。
*                     
*
**************************************************************************************************
* @attention
* Copyright (c) CEC Huada Electronic Design Co.,Ltd. All rights reserved.
*
**************************************************************************************************
*/

/*------------------------------------------includes--------------------------------------------*/
#include "main.h"
#include "sys_config.h"
#include "bsp_timer.h"
#include "bsp_gpio.h"
#include "scheduler.h"
#include "bsp_adc.h"

#include "drv_sm16306.h"
#include "app_ui.h"


/*--------------------------------------------variables-----------------------------------------*/

/*------------------------------------------functions-------------------------------------------*/

#if defined(PROJECT_TARGET_QS500) && FEATURE_SM_OE_GPIO
/**
* @brief  确保 QS500 的 PC0 工作在 GPIO 模式（用于驱动 SM16306 的 OE）。
* @note   若当前 Option Bytes 仍是 NRST 复用模式，则改写为 PC0=GPIO/PB6=SWD 并触发系统复位重载。
*/
static void qs500_ensure_pc0_gpio_for_oe(void)
{
    uint32_t opt1;
    uint32_t opt2;
    uint32_t wrp;
    std_status_t status = STD_OK;

    /* 已是目标模式时直接返回，避免重复擦写 Option Bytes。 */
    if (std_flash_get_nrst_swd_mode() == FLASH_PIN_MODE_GPIO_SWD) {
        return;
    }

    /* 读取当前 Option Bytes，仅修改 NRST/SWD 位，保留其它配置。 */
    opt1 = std_flash_get_opt1();
    opt2 = std_flash_get_opt2();
    wrp  = std_flash_get_wrp();

    opt1 &= (~FLASH_OPTR1_NRST_SWD_MODE_MASK);
    opt1 |= FLASH_PIN_MODE_GPIO_SWD;

    std_flash_unlock();
    std_flash_opt_unlock();

    if (STD_OK != std_flash_erase(FLASH_MODE_PAGE_ERASE, FLASH_OB_OPTR1_ADDR)) {
        status = STD_ERR;
    }

    if ((status == STD_OK) &&
        (STD_OK != std_flash_word_program(FLASH_OB_OPTR1_ADDR, FLASH_OB_DATA_CALCULATE(opt1)))) {
        status = STD_ERR;
    }

    if ((status == STD_OK) &&
        (STD_OK != std_flash_word_program(FLASH_OB_OPTR1_ADDR + 4U, FLASH_OB_DATA_CALCULATE(opt2)))) {
        status = STD_ERR;
    }

    if ((status == STD_OK) &&
        (STD_OK != std_flash_word_program(FLASH_OB_OPTR1_ADDR + 8U, FLASH_OB_DATA_CALCULATE(wrp)))) {
        status = STD_ERR;
    }

    std_flash_opt_lock();
    std_flash_lock();

    /* Option Bytes 写成功后复位，确保新模式立即生效。 */
    if (status == STD_OK) {
        NVIC_SystemReset();
    }
}
#endif

/**
* @brief  系统时钟配置
* @note   当前工程使用内部高速时钟 RCH 作为 SYSCLK，并同步更新 SystemCoreClock。
* @retval 无
*/
void system_clock_config(void)
{
    /* 设置Flash读访问等待时间 */
    std_flash_set_latency(FLASH_LATENCY_1CLK);

    /* 使能RCH */
    std_rcc_rch_enable();
    while(std_rcc_get_rch_ready() != RCC_CSR1_RCHRDY);
  
    /* 设置系统时钟源为RCH */
    std_rcc_set_sysclk_source(RCC_SYSCLK_SRC_RCH);
    while(std_rcc_get_sysclk_source() != RCC_SYSCLK_SRC_STATUS_RCH);

    /* 设置AHB分频因子 */
    std_rcc_set_ahbdiv(RCC_HCLK_DIV1);

    /* 设置APB分频因子 */
    std_rcc_set_apbdiv(RCC_PCLK_DIV1);

    /* 配置系统时钟全局变量 */
    SystemCoreClock = RCH_VALUE;
}

/**
* @brief  应用程序主入口
* @retval int 标准 main 返回值，嵌入式主循环正常情况下不会返回。
*/
int main(void)
{      
    /* 配置系统时钟 - 基础环境 */
    system_clock_config(); 

#if defined(PROJECT_TARGET_QS500) && FEATURE_SM_OE_GPIO
    /* QS500: OE 与 PC0/NRST 复用，先确保 PC0 被切到 GPIO 功能。 */
    qs500_ensure_pc0_gpio_for_oe();
#endif
    
    /* 硬件层初始化 - 基础 IO 与 定时器 */
    std_delay_init();
    BSP_GPIO_Init();
    BSP_Timer_Init(); 
#if FEATURE_LIGHT_SENSOR_ADC
    BSP_ADC_Init();
#endif

    /* 服务层初始化 - 准备调度器 */
    Scheduler_Init();

    while(1)
    {
        /* 任务调度：此时不再依赖 main 里的初始化顺序 */
        Scheduler_Run();
    }
}










