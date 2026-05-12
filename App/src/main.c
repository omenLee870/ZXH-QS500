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










