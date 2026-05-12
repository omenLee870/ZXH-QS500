/**
 * @file drv_sm16306.c
 * @brief SM16306 LED 驱动芯片串行输出驱动。
 * @note 该驱动只负责按位输出、时钟移位、锁存和 OE 总开关控制；显示内容由 App_UI 层生成。
 */
#include "drv_sm16306.h"
#include "bsp_gpio.h"

/* 软件模拟时序使用少量 NOP 拉开 SDI/CLK/LE 的建立和保持时间。 */
#define SM_DELAY()  __NOP(); __NOP()

#if defined(PROJECT_TARGET_QS500)
/**
 * @brief 向 QS500 的 SM16306 级联链路移入一个 16bit 字。
 * @param data 待移出的 16bit 通道数据。
 * @note 数据从 bit15 开始输出，时钟上升沿附近由 SM16306 采样。
 */
static void Drv_SM16306_ShiftWord(uint16_t data) {
    for (int i = 0; i < 16; i++) {
        /* 先准备 SDI 数据，再给 CLK 一个脉冲完成一位移入。 */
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
 * @note 非 QS500 直接写单颗 SM16306；QS500 为兼容旧接口，内部转成写入一个 16bit 字。
 */
void Drv_SM16306_Write(uint16_t data) {
    /* 1. 串行移位输入数据。 */
    for (int i = 0; i < 16; i++) {
        /* 先准备 SDI 数据，再输出 CLK 脉冲。 */
#if defined(PROJECT_TARGET_QS500)
        /* QS500 使用独立端口的 ShiftWord 实现，保持单颗写接口可复用。 */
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

    /* 2. 锁存数据到输出寄存器。
     * 根据 SM16306 特性，LE 高电平期间锁存器直通，下降沿锁存；
     * 所有数据位移入后再产生 LE 脉冲，避免显示输出看到中间移位状态。
     */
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

/**
 * @brief 级联写入 3 颗 SM16306。
 * @param data_u4 写入 U4 的 16bit 数据。
 * @param data_u2 写入 U2 的 16bit 数据。
 * @param data_u7 写入 U7 的 16bit 数据。
 * @note QS500 使用 U4/U2/U7 三级缓存输出；非 QS500 只写入第一路数据并忽略后两路。
 */
void Drv_SM16306_WriteChain3(uint16_t data_u4, uint16_t data_u2, uint16_t data_u7) {
#if defined(PROJECT_TARGET_QS500)
    /* 级联顺序按网表推断：MCU->U4->U2->U7。
     * 串行移位时，最先送入的数据最终落到最末级(U7)。
     */
#if (QS500_SM_CHAIN_ORDER == 0U)
    /* 配置为 U7->U2->U4 的逻辑写入顺序。 */
    Drv_SM16306_ShiftWord(data_u7);
    Drv_SM16306_ShiftWord(data_u2);
    Drv_SM16306_ShiftWord(data_u4);
#else
    /* 默认按 U4->U2->U7 写入，匹配 QS500 当前网表配置。 */
    Drv_SM16306_ShiftWord(data_u4);
    Drv_SM16306_ShiftWord(data_u2);
    Drv_SM16306_ShiftWord(data_u7);
#endif

    /* 三个 16bit 字全部移入后统一锁存，保证三片输出同步更新。 */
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
 * @note SM16306 的 OE 为低有效；部分板型可通过 FEATURE_SM_OE_GPIO 关闭软件控制。
 */
void Drv_SM16306_DisplayControl(bool enable) {
#if defined(PROJECT_TARGET_QS500)
#if FEATURE_SM_OE_GPIO
    if (enable) {
        /* OE 低电平有效：拉低时允许 SM16306 输出。 */
        std_gpio_reset_pin(GPIO_SM_OE_PORT, PIN_SM_OE);
    } else {
        std_gpio_set_pin(GPIO_SM_OE_PORT, PIN_SM_OE);
    }
#else
    (void)enable;
#endif
#else
    if (enable) {
        /* OE 低电平有效：拉低时允许 SM16306 输出。 */
        std_gpio_reset_pin(GPIO_SM_PORT_A, PIN_SM_OE);
    } else {
        std_gpio_set_pin(GPIO_SM_PORT_A, PIN_SM_OE);
    }
#endif
}
