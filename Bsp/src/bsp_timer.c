/**
 * @file bsp_timer.c
 * @brief BSP 定时器初始化与系统基础节拍中断。
 * @note 当前使用 TIM1 产生 100us 周期中断，既作为协议采样基准，也累加生成 1ms 系统 Tick。
 */
#include "bsp_timer.h"
#include "sys_config.h"
#if FEATURE_YXT_COMM
#include "yxt_proto.h"
#endif
#if FEATURE_QS500_NY8_LAMP
#include "drv_ny8_lamp.h"
#endif

/* 该变量在 TIM1 100us 中断中每 10 次加 1，供调度器、UI 动画、超时判断等模块使用。 */
volatile uint32_t sys_tick_1ms = 0;

/**
 * @brief 初始化 TIM1 为 100us 周期更新中断。
 * @note 48MHz 主频下，先 48 分频得到 1MHz 计数频率，再计数 100 个周期产生一次更新事件。
 */
void BSP_Timer_Init(void)
{
    std_tim_basic_init_t tim_init; 

    /* 1. 开启 TIM1 时钟。 */
    std_rcc_apb2_clk_enable(RCC_PERIPH_CLK_TIM1); 

    /* 2. 配置时基参数：48MHz 主频下先 48 分频得到 1MHz 计数频率。 */
    tim_init.prescaler      = 48 - 1;
    tim_init.counter_mode   = TIM_COUNTER_MODE_UP;  
    tim_init.period         = 100 - 1;
    tim_init.clock_div      = TIM_CLOCK_DTS_DIV1;   
    tim_init.repeat_counter = 0;

    std_tim_init(TIM1, &tim_init); 

    /* 后续协议采样和 1ms Tick 都依赖更新中断，必须在启动计数前打开。 */
    std_tim_interrupt_enable(TIM1, TIM_INTERRUPT_UPDATE); 

    /* 采样类中断对时间精度敏感，因此优先级设置为最高。 */
    NVIC_ClearPendingIRQ(TIM1_BRK_UP_TRG_COM_IRQn);
    NVIC_SetPriority(TIM1_BRK_UP_TRG_COM_IRQn, 0);
    NVIC_EnableIRQ(TIM1_BRK_UP_TRG_COM_IRQn);

    /* 3. 启动定时器，开始产生 100us 更新中断。 */
    std_tim_enable(TIM1); 
}

/**
 * @brief TIM1 复合中断服务入口
 * @note 对应 TIM1_BRK_UP_TRG_COM_IRQn。该中断以 100us 为周期执行：
 *       1) 清除 TIM1 更新标志；
 *       2) 每 10 次累加一次 sys_tick_1ms；
 *       3) 调用需要 100us 精度的采样处理函数。
 */
void TIM1_BRK_UP_TRG_COM_IRQHandler(void)
{
    /* 只处理更新中断标志，避免误响应 TIM1 复合中断中的其它来源。 */
    if (std_tim_get_flag(TIM1, TIM_FLAG_UPDATE)) 
    {
        /* 必须先清除标志位，再执行采样和计数，避免重复进入同一次更新事件。 */
        std_tim_clear_flag(TIM1, TIM_FLAG_UPDATE); 

        /* TIM1 周期为 100us，累计 10 次即 1ms。这里保持 ISR 内逻辑短小，避免影响采样时序。 */
        static uint8_t ms_cnt = 0;
        if (++ms_cnt >= 10) 
        {
            ms_cnt = 0;
            sys_tick_1ms++;
        }

        /* 一线通协议依赖固定 100us 采样节拍，在中断内直接采样可以降低抖动。 */
#if FEATURE_YXT_COMM
        YXT_Sampling_Handler();
#endif
#if FEATURE_QS500_NY8_LAMP
        /* QS500 NY8 灯测 DAT 解码同样以 100us 为时间基准。 */
        Drv_NY8_Lamp_Sampling_Handler();
#endif
    }
}
