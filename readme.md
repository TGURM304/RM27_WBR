# RM27_WBR

> [!IMPORTANT]
> **`test` 分支仅用于气弹簧采样数据和采样代码留档，长期不再维护或处理问题。**
> 本版固件运行单腿采样流程，正常起身和平衡控制已停用。日常开发请使用 `main`。

## 2026-12-26 气弹簧采样归档

四组实验分别为左腿自由接地、左腿固定摆角、右腿自由接地和右腿固定摆角。每组完成三轮伸收，共得到 316 个有效配对。

- [采样固件](app/task/chassis/gas_spring_test.cc) 和 [测试参数](app/task/chassis/gas_spring_test.h) 由 [底盘任务](app/task/chassis/chassis_task.cc) 调用。
- [采样操作说明](tools/gas_spring/README.md) 包含 Python 环境、串口采集、导出和故障提示。[工具目录](tools/gas_spring/) 还包含仿真与自动测试。
- [采样数据](gas_20261226_141136/) 保留原始 `capture.bin`、CSV、Excel 和图表。原始二进制文件的 SHA-256 为 `284ec83aea32ce1aabc67f4ec75066b203bafca9169afed07d9b1e2f7fe3ff84`。
- [分析说明](gas_20261226_141136/analysis/分析说明.md) 记录拟合、第三轮验证和丢帧复核。主拟合仅使用原始有效帧，`sensitivity_only.bin` 仅供丢帧影响对照。
- [左右腿八图总览](gas_20261226_141136/analysis/推力散点与拟合/总览.png) 可在分析目录运行 [plot_eight.py](gas_20261226_141136/analysis/plot_eight.py) 重新生成。

## 原项目说明

二自由度腿部轮腿机器人项目。当前正在建立电机与 IMU 反馈到模型零点、方向和物理单位之间的映射。

- [项目背景、数据约定与开发约束](app/task/chassis/PROJECT.md)
- [底盘电机 ID 布局](app/task/chassis/chassis.md)

以下保留 TRobot 框架的配置与构建说明。

## TRobot

**T**GU **R**obot: The next robot embedded development framework.

### 快速开始

#### step1. 克隆项目代码

```shell
git clone https://github.com/TGURM304/RM27_WBR.git --recursive
```

> [!IMPORTANT]
> 此处在执行 `git clone` 命令时，应当添加 `--recursive` 参数。

#### step2. 使用 STM32CubeMX 生成代码

使用 STM32CubeMX 打开 `.ioc` 文件，点击 `GENERATE CODE` 按钮生成代码。

#### step3. 在 CLion 中打开项目文件夹并配置 CMake 预设

1. 取消勾选默认配置文件的 `Enable profile` 
2. 选择带有 `preset` 标识的预设配置（一般用 `Debug preset`）
3. 勾选新配置文件的 `Enable profile`

<div align="center"><img src="assets/Cmake.png" width="80%"></div>

#### step4. 回滚 `.ld` 文件

由于 STM32CubeMX 生成的 `.ld` 文件会覆盖原有文件，因此需要将其回滚到最初的版本。
<div align="center"><img src="assets/rollback.png" width="80%"></div>

#### step5. 编译烧录

配置 OpenOCD，编译并烧录代码。

1. 添加 `OpenOCD Download & Run`

<div align="center"><img src="assets/OpenOCD_1.png" width="80%"></div>

<div align="center"><img src="assets/OpenOCD_2.png" width="80%"></div>

2. 在 OpenOCD 配置界面选择 trobot 和你使用的烧录配置 `.cfg` 文件

<div align="center"><img src="assets/OpenOCD_3.png" width="80%"></div>

点击绿色小三角编译并烧录程序，确认烧录成功且开发板上的 LED 灯可以正常闪烁。

> [!CAUTION]
> - 该项目仍在开发中，尚未完成，部分功能可能无法使用。
> - 此版本相对于前期项目有较大改动，请确保在完全理解项目代码逻辑后使用，**不要**直接复制旧代码的参数和逻辑。

### 可选组件

> [!TIP]
> - 这部分是可选的 components，可以根据实际需求选择安装。
> - 每个组件给出了对应的安装命令，可复制后在项目根目录执行。

#### RoboMaster 裁判系统通信组件

<https://github.com/lym12321/tr_comp_robomaster>

```shell
git submodule add -f https://github.com/lym12321/tr_comp_robomaster.git components/robomaster
```
