# QS500 开发计划（基于 V1.1 原理图）

## 1. 输入资料

资料目录：

- `E:/zhongxinhui/project/qs500/main_qs500.epro2`
- `E:/zhongxinhui/project/qs500/Netlist_ZXH-QS500YB-V1.1_2026-05-09.tel`
- `E:/zhongxinhui/project/qs500/SCH_ZXH-QS500YB-V1.1_2026-05-09.pdf`
- `E:/zhongxinhui/project/qs500/BOM_ZXH-QS500YB-V1.0_ZXH-QS500YB-V1.0_2026-05-08.xlsx`
- `E:/zhongxinhui/project/qs500/HED-CIU32F003W5S6TU (1).pdf`

## 2. 已提取的硬件事实（V1.1）

### 2.1 MCU 与关键芯片

- 主 MCU：`U3`（20 引脚，已提供 CIU32F003 数据手册）。
- 显示驱动：`U2/U4/U7` = 3 颗 `SM16306S`。
- 降压芯片：`U1` = `LA1821`。
- 刷卡/NFC 芯片：`U5` = `WS1850T`。
- 辅助 MCU/逻辑：`U6` = `NY8A051H`。

说明：

- BOM 中 `U3` 的注释为 `PY32F002BF15P`，但你提供的手册是 `CIU32F003`。
- 该点必须在量产固件前确认，避免后期换库返工。

### 2.2 U3 引脚-网络映射（来自 V1.1 网表）

- `PA5  -> SDI`
- `PA6  -> MCU-XW`
- `PA7  -> MCU-S`
- `PC0  -> NRST`
- `PC1  -> DYQH`
- `PB7  -> DAT`
- `PB6  -> SWD`
- `PB5  -> MCU-YXT`
- `PB4  -> SDA`
- `PB3  -> SCL`
- `PB2  -> DYSZ`（V1.1 中相关信号名更新为 `DYQH`）
- `PB1  -> MCU-ACC`
- `PB0  -> MCU-ACCJC`
- `PA0  -> NRSTPD`
- `PA1  -> （V1.1 网表中 MCU-ZD 已移除/未使用）`
- `PA2  -> SWC`
- `PA3  -> CLK`
- `PA4  -> LE`

### 2.3 对显示架构的影响

- 当前 TLGX 代码假设：通过 `GPIO_SCAN_A/B/C` 做 COM 扫描切组。
- QS500 网表显示：`DA/DB/DC` 经过 `Q5/Q6/Q7` 管级，控制源与 `SM16306` 输出网络（`OUT3-13/14/15` 路径）关联，不是当前代码中的“MCU 直接扫描口”模式。
- 这是架构级差异，需要在软件里做适配。
- `OE` 为低有效（来自 SM16306S 手册），且与 `NRST/PC0` 经 `R44` 复用；软件侧需按此约束处理。
- V1.1 里 `CLK/LE` 已从旧映射切换到 `PA3/PA4`，固件需同步调整目标配置。

## 3. 与现有代码的差异

当前代码（TLGX 基线）假设：

- 直接 GPIO 扫描控制（`GPIO_SCAN_*`）。
- `SM16306 OE` 由 MCU GPIO 直接控制。
- 当前 `target_qs500.h` 仍是 TLGX 模板复制版本。

QS500 实际情况（初判）：

- `SDI/CLK/LE` 以及功能 IO 与 TLGX 映射不同。
- 一线通输入和功能口复用关系不同。
- 显示扫描/选通控制模型不同。

## 4. 分阶段开发计划

## 阶段 A：配置层起板（1 天）

交付物：

- 按真实原理图更新 `Config/target_qs500.h` 引脚与功能开关。
- 保持 `target_requirements.h` 编译完整性检查通过。

退出标准：

- `PROJECT_TARGET_QS500` 可稳定编译通过。

## 阶段 B：底层驱动适配（1-2 天）

交付物：

- `bsp_gpio` 初始化与 QS500 真实硬件一致。
- 若 `OE` 与扫描路径非 MCU 直控，则调整显示驱动流程。
- 保持 `YXT` 采样引脚与定时中断链路稳定。

退出标准：

- 显示稳定刷新，无明显闪烁。
- 无 SWD/启动相关引脚冲突。

## 阶段 C：功能 IO 联调（1-2 天）

交付物：

- 打通并验证：`MCU-ACC`、`MCU-ACCJC`、`MCU-XW`、`MCU-ZD`、`DAT/SIF` 等功能链路。
- 完成 ADC 通道与滤波链路确认。

退出标准：

- 功能 IO 电平行为与原理图设计一致。

## 阶段 D：协议与 UI 集成（2-3 天）

交付物：

- 将 YXT 解析与 QS500 显示语义对齐。
- 依据 LED1/LED2/LED3 图页完成图标/段码映射表。
- 完成错误态显示与开机动画参数调优。

退出标准：

- 速度/SOC/图标在模拟或实车数据下显示正确。

## 阶段 E：标定与回归（2-4 天）

交付物：

- 标定速度换算、SOC 消抖参数。
- 若启用自动大灯，标定开关阈值与延时。
- 完成双目标回归（`TLGX` + `QS500`）。

退出标准：

- 长稳测试通过，TLGX 无回归。

## 5. 立即执行项（推荐）

1. 先确认 `U3` 最终量产型号（`CIU32F003` 还是 `PY32F002`）。
2. 确认 `OE` 与扫描链路是否要求软件主动控制。
3. 进入阶段 A：先改 `Config/target_qs500.h`，再做编译验证。
