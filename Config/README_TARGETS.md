# 多仪表配置说明

本工程采用「一套代码 + 多目标配置」模式。

- 公共代码：`App/` `Bsp/` `Drv/` `Srv/`
- 目标配置：`Config/target_*.h`
- 目标选择入口：`Config/sys_config.h`

## 1. 切换当前项目

编辑 `Config/sys_config.h`，只保留一个目标宏开启：

```c
#define PROJECT_TARGET_TLGX
// #define PROJECT_TARGET_QS500
```

注意：目标宏必须且只能开启一个；同时开启多个会在编译期报错。

## 2. 新增一个仪表项目

1. 复制一个现有配置文件，例如：
   - `target_tlgx.h` -> `target_newmodel.h`
2. 在 `target_newmodel.h` 里修改本项目参数（功能开关、协议、引脚、阈值等）。
3. 在 `sys_config.h` 增加新目标分支：
   - `#elif defined(PROJECT_TARGET_NEWMODEL)`
   - `#include "target_newmodel.h"`
4. 编译时只开启一个 `PROJECT_TARGET_*`。

## 3. 常用配置项

- 功能开关：
  - `FEATURE_YXT_COMM`
  - `FEATURE_LIGHT_SENSOR_ADC`
  - `FEATURE_HEADLIGHT_CONTROL`
- 一线通协议/参数：
  - `YXT_PROTOCOL_SELECT`
  - `YXT_COMM_TIMEOUT_MS`
  - `YXT_COMM_RECOVER_VALID_FRAMES`
  - `C_YXT_SPEED` / `R_YXT_SPEED_SET`
  - `SPEED_FILTER_ALPHA` / `SOC_FILTER_COUNT` 等
- 引脚映射：
  - `GPIO_SM_*` / `PIN_SM_*`
  - `GPIO_YXT_*`
  - `GPIO_SCAN_*`
  - `GPIO_HEADLIGHT_*`
  - `GPIO_ADC_*` / `ADC_LIGHT_CH`
- UI/大灯策略：
  - `UI_BOOT_SOC_ONLY`
  - `UI_POWERON_SELFTEST_DURATION_MS`
  - `HEADLIGHT_ON_THRESHOLD_MV`
  - `HEADLIGHT_OFF_THRESHOLD_MV`
  - `HEADLIGHT_OFF_DELAY_MS`

## 4. 修改边界建议

优先只改 `Config/target_*.h`，尽量不要改业务源码。

通常只有以下情况才需要改源码：

- 新增了全新功能模块（不仅是开关/阈值变化）。
- 硬件差异大到原有驱动流程不适用。

## 5. 编译异常排查

如果编译报 `... is not defined in target config`，说明目标配置缺少必要宏。

处理方式：

1. 打开当前使用的 `target_*.h`
2. 补齐提示缺失的宏
3. 重新编译

## 6. 最小改动路径（新增型号时）

新增一个仪表型号时，优先只改以下文件：

1. `Config/target_newmodel.h`（新建并填写参数）
2. `Config/sys_config.h`（增加目标分支并切换目标）

通常不需要修改：

- `App/src/*.c`
- `Bsp/src/*.c`
- `Srv/src/*.c`

只有在出现“新功能模块”或“驱动流程变化”时，才改业务源码。

## 7. 当前配置覆盖范围（已收口）

当前目标配置已覆盖以下差异项：

- 功能启停：YXT、光敏ADC、自动大灯
- 协议与通信：协议版本、超时、恢复帧、速度换算参数
- 滤波与分档：速度滤波、低速归零、SOC消抖、SOC分档阈值
- 引脚映射：SM16306、YXT、扫描口、大灯口、ADC口
- UI行为：上电自检时长、开机动画参数、调试显示开关
- 大灯策略：开灯阈值、关灯阈值、关灯延时

并且已具备两类编译期防呆：

- 目标必须且只能启用一个
- 目标配置缺项会编译报错
