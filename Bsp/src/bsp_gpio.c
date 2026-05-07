#include "bsp_gpio.h"

void BSP_GPIO_Init(void)
{
    std_gpio_init_t gpio_init;

    // 固定开启 GPIOA/GPIOB/GPIOC 时钟，简化多项目配置
    std_rcc_gpio_clk_enable(RCC_PERIPH_CLK_GPIOA | RCC_PERIPH_CLK_GPIOB | RCC_PERIPH_CLK_GPIOC);

    // 初始化扫描组开关引脚
    gpio_init.pin         = GPIO_SCAN_A_PIN | GPIO_SCAN_B_PIN | GPIO_SCAN_C_PIN;
    gpio_init.mode        = GPIO_MODE_OUTPUT;       // 输出模式
    gpio_init.output_type = GPIO_OUTPUT_PUSHPULL;  // 推挽输出
    gpio_init.pull        = GPIO_NOPULL;           // 不带上下拉
    std_gpio_init(GPIO_SCAN_PORT, &gpio_init);
    // 默认全部拉高（关闭 PMOS 供电）
    std_gpio_set_pin(GPIO_SCAN_PORT, gpio_init.pin);

    // 初始化头灯控制引脚
    gpio_init.pin         = GPIO_HEADLIGHT_PIN;
    std_gpio_init(GPIO_HEADLIGHT_PORT, &gpio_init);
    std_gpio_reset_pin(GPIO_HEADLIGHT_PORT, GPIO_HEADLIGHT_PIN);

    // 初始化 SM16306 相关引脚 (PA0, PA1, PA6)
    gpio_init.pin         = PIN_SM_CLK | PIN_SM_LE | PIN_SM_OE;
    gpio_init.mode        = GPIO_MODE_OUTPUT;
    gpio_init.output_type = GPIO_OUTPUT_PUSHPULL;
    gpio_init.pull        = GPIO_NOPULL;
    std_gpio_init(GPIO_SM_PORT_A, &gpio_init);
    gpio_init.pin         = PIN_SM_SDI;
    std_gpio_init(GPIO_SM_PORT_B, &gpio_init);
    // 初始状态设置
    std_gpio_reset_pin(GPIO_SM_PORT_A, PIN_SM_CLK | PIN_SM_LE); // CLK/LE 低
    std_gpio_set_pin(GPIO_SM_PORT_A, PIN_SM_OE); // OE 高 (默认关闭输出)

    // 初始化一线通采样引脚 (PA7)
    gpio_init.pin         = GPIO_YXT_PIN;
    gpio_init.mode        = GPIO_MODE_INPUT;    // 输入模式
    gpio_init.pull        = GPIO_PULLUP;       // 开启上拉防止悬空干扰 
    std_gpio_init(GPIO_YXT_PORT, &gpio_init);

    // 初始化光敏采样引脚 (PA4) 为模拟输入
    gpio_init.pin         = GPIO_ADC_PIN;
    gpio_init.mode        = GPIO_MODE_ANALOG; // 必须设为模拟模式
    gpio_init.pull        = GPIO_NOPULL;
    std_gpio_init(GPIO_ADC_PORT, &gpio_init);

}
