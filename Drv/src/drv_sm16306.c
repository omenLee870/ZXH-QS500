#include "drv_sm16306.h"
#include "bsp_gpio.h"

// 极简延迟宏 (针对 48MHz)
#define SM_DELAY()  __NOP(); __NOP()

#if defined(PROJECT_TARGET_QS500)
static void Drv_SM16306_ShiftWord(uint16_t data) {
    for (int i = 0; i < 16; i++) {
        if (data & 0x8000U) {
            std_gpio_set_pin(GPIO_SM_SDI_PORT, PIN_SM_SDI);
        } else {
            std_gpio_reset_pin(GPIO_SM_SDI_PORT, PIN_SM_SDI);
        }
        data <<= 1;
        SM_DELAY();
        std_gpio_set_pin(GPIO_SM_CLK_PORT, PIN_SM_CLK);
        SM_DELAY();
        std_gpio_reset_pin(GPIO_SM_CLK_PORT, PIN_SM_CLK);
    }
}
#endif

/**
 * @brief 向 SM16306 写入 16 位数据
 * @param data 对应 16 个通道的开关状态 (1:亮, 0:灭)
 */
void Drv_SM16306_Write(uint16_t data) {
    // 1. 串行移位输入数据
    for (int i = 0; i < 16; i++) {
        // 先准备数据 (SDI)
#if defined(PROJECT_TARGET_QS500)
        (void)i;
        Drv_SM16306_ShiftWord(data);
        break;
#else
        if (data & 0x8000) {
            std_gpio_set_pin(GPIO_SM_PORT_B, PIN_SM_SDI);
        } else {
            std_gpio_reset_pin(GPIO_SM_PORT_B, PIN_SM_SDI);
        }
        data <<= 1;
        SM_DELAY();

        std_gpio_set_pin(GPIO_SM_PORT_A, PIN_SM_CLK);
        SM_DELAY();
        std_gpio_reset_pin(GPIO_SM_PORT_A, PIN_SM_CLK);
#endif
    }

    // 2. 锁存数据到输出寄存器 (LE)
    // 根据 SM16306 特性，LE 高电平期间锁存器直通，下降沿锁存
#if defined(PROJECT_TARGET_QS500)
    std_gpio_set_pin(GPIO_SM_LE_PORT, PIN_SM_LE);
    SM_DELAY();
    std_gpio_reset_pin(GPIO_SM_LE_PORT, PIN_SM_LE);
#else
    std_gpio_set_pin(GPIO_SM_PORT_A, PIN_SM_LE);
    SM_DELAY();
    std_gpio_reset_pin(GPIO_SM_PORT_A, PIN_SM_LE);
#endif
}

void Drv_SM16306_WriteChain3(uint16_t data_u4, uint16_t data_u2, uint16_t data_u7) {
#if defined(PROJECT_TARGET_QS500)
    /* 级联顺序按网表推断：MCU->U4->U2->U7。
     * 串行移位时，最先送入的数据最终落到最末级(U7)。
     */
#if (QS500_SM_CHAIN_ORDER == 0U)
    Drv_SM16306_ShiftWord(data_u7);
    Drv_SM16306_ShiftWord(data_u2);
    Drv_SM16306_ShiftWord(data_u4);
#else
    Drv_SM16306_ShiftWord(data_u4);
    Drv_SM16306_ShiftWord(data_u2);
    Drv_SM16306_ShiftWord(data_u7);
#endif

    std_gpio_set_pin(GPIO_SM_LE_PORT, PIN_SM_LE);
    SM_DELAY();
    std_gpio_reset_pin(GPIO_SM_LE_PORT, PIN_SM_LE);
#else
    (void)data_u2;
    (void)data_u7;
    Drv_SM16306_Write(data_u4);
#endif
}

/**
 * @brief 控制显示开关
 * @param enable true: 开启显示, false: 关闭显示
 */
void Drv_SM16306_DisplayControl(bool enable) {
#if defined(PROJECT_TARGET_QS500)
#if FEATURE_SM_OE_GPIO
    if (enable) {
        std_gpio_reset_pin(GPIO_SM_OE_PORT, PIN_SM_OE); // OE 低电平有效
    } else {
        std_gpio_set_pin(GPIO_SM_OE_PORT, PIN_SM_OE);
    }
#else
    (void)enable;
#endif
#else
    if (enable) {
        std_gpio_reset_pin(GPIO_SM_PORT_A, PIN_SM_OE); // OE 低电平有效
    } else {
        std_gpio_set_pin(GPIO_SM_PORT_A, PIN_SM_OE);
    }
#endif
}
