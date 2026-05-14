/**
 * @file bsp_gpio.c
 * @brief BSP GPIO 初始化。
 * @note 根据目标板配置宏初始化显示驱动、扫描组、一线通、灯测、NFC、ADC 等相关引脚。
 */
#include "bsp_gpio.h"

#if FEATURE_QS500_NY8_LAMP
#ifndef NY8_DAT_GPIO_PULL
#define NY8_DAT_GPIO_PULL GPIO_PULLUP
#endif
#endif

/**
 * @brief 初始化工程使用到的 GPIO。
 * @note 该函数只负责引脚模式和默认电平配置，不执行业务层状态判断。
 */
void BSP_GPIO_Init(void)
{
    std_gpio_init_t gpio_init;

    /* 当前多个目标板的外设引脚分布在 A/B/C 三组端口，统一打开可避免遗漏目标板差异。 */
    std_rcc_gpio_clk_enable(RCC_PERIPH_CLK_GPIOA | RCC_PERIPH_CLK_GPIOB | RCC_PERIPH_CLK_GPIOC);

    /* TLGX 使用 GPIO 控制 DA/DB/DC 扫描组供电；QS500 初期通过 SM16306 输出位选通，可关闭此路径。 */
#if FEATURE_GPIO_SCAN
    gpio_init.pin         = GPIO_SCAN_A_PIN | GPIO_SCAN_B_PIN | GPIO_SCAN_C_PIN;
    gpio_init.mode        = GPIO_MODE_OUTPUT;
    gpio_init.output_type = GPIO_OUTPUT_PUSHPULL;
    gpio_init.pull        = GPIO_NOPULL;
    std_gpio_init(GPIO_SCAN_PORT, &gpio_init);
    /* 默认全部拉高关闭 PMOS 供电，等待扫描任务按组拉低选通。 */
    std_gpio_set_pin(GPIO_SCAN_PORT, gpio_init.pin);
#endif

    /* 自动大灯功能启用时，该引脚由 App_Headlight_Control_Task() 根据 ADC 光照结果控制。 */
#if FEATURE_HEADLIGHT_CONTROL
    gpio_init.pin         = GPIO_HEADLIGHT_PIN;
    std_gpio_init(GPIO_HEADLIGHT_PORT, &gpio_init);
    std_gpio_reset_pin(GPIO_HEADLIGHT_PORT, GPIO_HEADLIGHT_PIN);
#endif

#if defined(PROJECT_TARGET_QS500)
    /* QS500 的 SM16306 控制脚可能分布在不同 GPIO 端口，因此逐个端口初始化。 */
    gpio_init.pin         = PIN_SM_CLK;
    gpio_init.mode        = GPIO_MODE_OUTPUT;
    gpio_init.output_type = GPIO_OUTPUT_PUSHPULL;
    gpio_init.pull        = GPIO_NOPULL;
    std_gpio_init(GPIO_SM_CLK_PORT, &gpio_init);

    gpio_init.pin         = PIN_SM_LE;
    std_gpio_init(GPIO_SM_LE_PORT, &gpio_init);

#if FEATURE_SM_OE_GPIO
    gpio_init.pin         = PIN_SM_OE;
    std_gpio_init(GPIO_SM_OE_PORT, &gpio_init);
#endif

    gpio_init.pin         = PIN_SM_SDI;
    std_gpio_init(GPIO_SM_SDI_PORT, &gpio_init);

    /* CLK/LE 初始拉低，OE 初始拉高关闭输出，避免上电阶段误亮。 */
    std_gpio_reset_pin(GPIO_SM_CLK_PORT, PIN_SM_CLK);
    std_gpio_reset_pin(GPIO_SM_LE_PORT, PIN_SM_LE);
#if FEATURE_SM_OE_GPIO
    std_gpio_set_pin(GPIO_SM_OE_PORT, PIN_SM_OE);
#endif
#else
    /* 旧板型默认 CLK/LE/OE 在同一端口，SDI 在另一端口，沿用原有批量初始化方式。 */
    gpio_init.pin         = PIN_SM_CLK | PIN_SM_LE | PIN_SM_OE;
    gpio_init.mode        = GPIO_MODE_OUTPUT;
    gpio_init.output_type = GPIO_OUTPUT_PUSHPULL;
    gpio_init.pull        = GPIO_NOPULL;
    std_gpio_init(GPIO_SM_PORT_A, &gpio_init);
    gpio_init.pin         = PIN_SM_SDI;
    std_gpio_init(GPIO_SM_PORT_B, &gpio_init);
    /* CLK/LE 初始拉低，OE 初始拉高关闭显示输出。 */
    std_gpio_reset_pin(GPIO_SM_PORT_A, PIN_SM_CLK | PIN_SM_LE);
    std_gpio_set_pin(GPIO_SM_PORT_A, PIN_SM_OE);
#endif

    /* 一线通默认是输入采样；QS500 可在上电阶段先主动拉低一段时间配合外部硬件启动。 */
    gpio_init.pin         = GPIO_YXT_PIN;
#if defined(PROJECT_TARGET_QS500) && FEATURE_YXT_COMM && (YXT_BOOT_PULL_LOW_MS > 0U)
    gpio_init.mode        = GPIO_MODE_OUTPUT;
    gpio_init.output_type = GPIO_OUTPUT_PUSHPULL;
    gpio_init.pull        = GPIO_NOPULL;
    std_gpio_init(GPIO_YXT_PORT, &gpio_init);
    std_gpio_reset_pin(GPIO_YXT_PORT, GPIO_YXT_PIN);
#else
    gpio_init.mode        = GPIO_MODE_INPUT;
    gpio_init.pull        = GPIO_PULLUP;
    std_gpio_init(GPIO_YXT_PORT, &gpio_init);
#endif

#if FEATURE_QS500_NY8_LAMP
    /* NY8 DAT 由 TIM1 100us 中断采样解码，因此这里只配置为稳定输入。 */
    gpio_init.pin         = GPIO_NY8_DAT_PIN;
    gpio_init.mode        = GPIO_MODE_INPUT;
    gpio_init.pull        = NY8_DAT_GPIO_PULL;
    std_gpio_init(GPIO_NY8_DAT_PORT, &gpio_init);
#endif

#if FEATURE_QS500_NFC_WS1850
    /* WS1850 复位脚默认拉高释放复位，驱动初始化时可再按时序拉低/拉高。 */
    gpio_init.pin         = GPIO_NFC_RST_PIN;
    gpio_init.mode        = GPIO_MODE_OUTPUT;
    gpio_init.output_type = GPIO_OUTPUT_PUSHPULL;
    gpio_init.pull        = GPIO_NOPULL;
    std_gpio_init(GPIO_NFC_RST_PORT, &gpio_init);
    std_gpio_set_pin(GPIO_NFC_RST_PORT, GPIO_NFC_RST_PIN);

    /* 软件模拟 I2C 需要开漏输出，高电平由上拉电阻提供，便于线与和从机应答。 */
    gpio_init.pin         = GPIO_NFC_SCL_PIN;
    gpio_init.mode        = GPIO_MODE_OUTPUT;
    gpio_init.output_type = GPIO_OUTPUT_OPENDRAIN;
    gpio_init.pull        = GPIO_NOPULL;
    std_gpio_init(GPIO_NFC_SCL_PORT, &gpio_init);

    gpio_init.pin         = GPIO_NFC_SDA_PIN;
    std_gpio_init(GPIO_NFC_SDA_PORT, &gpio_init);

    std_gpio_set_pin(GPIO_NFC_SCL_PORT, GPIO_NFC_SCL_PIN);
    std_gpio_set_pin(GPIO_NFC_SDA_PORT, GPIO_NFC_SDA_PIN);
#endif

    /* ADC 输入必须配置为模拟模式并关闭上下拉，减少数字输入缓冲和上下拉对采样值的影响。 */
#if FEATURE_LIGHT_SENSOR_ADC
    gpio_init.pin         = GPIO_ADC_PIN;
    gpio_init.mode        = GPIO_MODE_ANALOG;
    gpio_init.pull        = GPIO_NOPULL;
    std_gpio_init(GPIO_ADC_PORT, &gpio_init);
#endif

#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_SOC_FROM_ADC && FEATURE_QS500_DYQH_FORCE_60V
    /* DYQH（PC1）为外部电压档位强制输入：高电平强制 60V 档位。 */
    gpio_init.pin         = GPIO_DYQH_PIN;
    gpio_init.mode        = GPIO_MODE_INPUT;
    gpio_init.pull        = GPIO_NOPULL;
    std_gpio_init(GPIO_DYQH_PORT, &gpio_init);
#endif

}
