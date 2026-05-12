#include "bsp_gpio.h"

void BSP_GPIO_Init(void)
{
    std_gpio_init_t gpio_init;

    // 固定开启 GPIOA/GPIOB/GPIOC 时钟，简化多项目配置
    std_rcc_gpio_clk_enable(RCC_PERIPH_CLK_GPIOA | RCC_PERIPH_CLK_GPIOB | RCC_PERIPH_CLK_GPIOC);

    // 初始化扫描组开关引脚（可选）
#if FEATURE_GPIO_SCAN
    gpio_init.pin         = GPIO_SCAN_A_PIN | GPIO_SCAN_B_PIN | GPIO_SCAN_C_PIN;
    gpio_init.mode        = GPIO_MODE_OUTPUT;       // 输出模式
    gpio_init.output_type = GPIO_OUTPUT_PUSHPULL;  // 推挽输出
    gpio_init.pull        = GPIO_NOPULL;           // 不带上下拉
    std_gpio_init(GPIO_SCAN_PORT, &gpio_init);
    // 默认全部拉高（关闭 PMOS 供电）
    std_gpio_set_pin(GPIO_SCAN_PORT, gpio_init.pin);
#endif

    // 初始化头灯控制引脚（可选）
#if FEATURE_HEADLIGHT_CONTROL
    gpio_init.pin         = GPIO_HEADLIGHT_PIN;
    std_gpio_init(GPIO_HEADLIGHT_PORT, &gpio_init);
    std_gpio_reset_pin(GPIO_HEADLIGHT_PORT, GPIO_HEADLIGHT_PIN);
#endif

#if defined(PROJECT_TARGET_QS500)
    // QS500：支持 SM16306 各控制脚分端口配置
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

    std_gpio_reset_pin(GPIO_SM_CLK_PORT, PIN_SM_CLK); // CLK 低
    std_gpio_reset_pin(GPIO_SM_LE_PORT, PIN_SM_LE);   // LE 低
#if FEATURE_SM_OE_GPIO
    std_gpio_set_pin(GPIO_SM_OE_PORT, PIN_SM_OE);     // OE 高 (默认关闭输出)
#endif
#else
    // TLGX 等旧项目：保持原有初始化路径不变
    gpio_init.pin         = PIN_SM_CLK | PIN_SM_LE | PIN_SM_OE;
    gpio_init.mode        = GPIO_MODE_OUTPUT;
    gpio_init.output_type = GPIO_OUTPUT_PUSHPULL;
    gpio_init.pull        = GPIO_NOPULL;
    std_gpio_init(GPIO_SM_PORT_A, &gpio_init);
    gpio_init.pin         = PIN_SM_SDI;
    std_gpio_init(GPIO_SM_PORT_B, &gpio_init);
    std_gpio_reset_pin(GPIO_SM_PORT_A, PIN_SM_CLK | PIN_SM_LE); // CLK/LE 低
    std_gpio_set_pin(GPIO_SM_PORT_A, PIN_SM_OE);                // OE 高
#endif

    // 初始化一线通采样引脚 (PA7)
    gpio_init.pin         = GPIO_YXT_PIN;
    gpio_init.mode        = GPIO_MODE_INPUT;    // 输入模式
    gpio_init.pull        = GPIO_PULLUP;       // 开启上拉防止悬空干扰 
    std_gpio_init(GPIO_YXT_PORT, &gpio_init);

#if FEATURE_QS500_NY8_LAMP
    // 初始化 NY8 灯测 DAT 输入引脚
    gpio_init.pin         = GPIO_NY8_DAT_PIN;
    gpio_init.mode        = GPIO_MODE_INPUT;
    gpio_init.pull        = GPIO_PULLUP;
    std_gpio_init(GPIO_NY8_DAT_PORT, &gpio_init);
#endif

#if FEATURE_QS500_NFC_WS1850
    // 初始化 WS1850 复位脚
    gpio_init.pin         = GPIO_NFC_RST_PIN;
    gpio_init.mode        = GPIO_MODE_OUTPUT;
    gpio_init.output_type = GPIO_OUTPUT_PUSHPULL;
    gpio_init.pull        = GPIO_NOPULL;
    std_gpio_init(GPIO_NFC_RST_PORT, &gpio_init);
    std_gpio_set_pin(GPIO_NFC_RST_PORT, GPIO_NFC_RST_PIN);

    // 初始化 WS1850 I2C 引脚（开漏输出，外部上拉）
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

    // 初始化光敏采样引脚（可选）
#if FEATURE_LIGHT_SENSOR_ADC
    gpio_init.pin         = GPIO_ADC_PIN;
    gpio_init.mode        = GPIO_MODE_ANALOG; // 必须设为模拟模式
    gpio_init.pull        = GPIO_NOPULL;
    std_gpio_init(GPIO_ADC_PORT, &gpio_init);
#endif

}
