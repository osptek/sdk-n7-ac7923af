# N7 口香糖 SDK 开发指南

本指南适用于整个仓库。N7 口香糖使用杰理 AC7923AF，SDK 基线为 `AC792N_SDK_BETA_V3.1.9_2026_11_16`。第一次开发请打开 [demo_ui 工程](sdk/apps/demo/demo_ui/board/wl83/AC792N_DEMO_DEMO_UI.cbp)。默认示例会在横屏上显示一个可拖动的 LVGL 9 滑块，并通过 3.5 mm 耳机口播放开机音。点击 **Play sound** 可以重播，示例可在没有 TF 卡的情况下运行。

## 量产设备如何查看日志

**量产版 N7 口香糖没有引出 UART 调试串口。设备内部结构紧凑，拆机容易造成损坏，请勿为接串口而拆机。** 建议在自己的固件中启用 USB CDC 虚拟串口，通过机身 USB 接口查看运行日志。

当前随包的 `demo_ui` 默认将调试日志输出到 UART0。要让电脑通过 USB 收到日志，需要在工程中接入 USB Device 模式、启用 `CDC_CLASS`，并将需要观察的日志从普通任务送入 `cdc_write_data()`。可参考 [USB 设备类启动流程](sdk/apps/common/usb/device/task_pc.c) 和 [CDC 发送接口](sdk/apps/common/usb/device/cdc.c)。

烧入支持 CDC 日志的固件后，用 USB 数据线连接电脑，等待应用启动，在 Windows 设备管理器的“端口（COM 和 LPT）”中找到新出现的 COM 口，用串口终端打开。打开后拖动滑块或点击 **Play sound**，即可查看已接入的交互或播放日志。要观察 USB 枚举前的启动日志，可在固件中先缓存，待终端打开后补发。

## 从哪里改

| 想做的事 | 源码入口 |
| --- | --- |
| 看懂应用如何启动 | [app_main.c](sdk/apps/demo/demo_ui/app_main.c) 启动板级后台任务和 LVGL。[app_config.h](sdk/apps/demo/demo_ui/include/app_config.h) 选择示例功能。 |
| 改第一屏或按钮 | 在 [lvgl_v9_gui_init()](sdk/apps/common/lvgl_v9/lvgl_v9_main_task_init.c) 的 N7 分支替换 `lv_example_slider_1()`。现成的事件回调可参考 [滑块示例](sdk/apps/common/lvgl_v9/examples/widgets/slider/lv_example_slider_1.c)。 |
| 查板型、容量、引脚 | [board_config.h](sdk/apps/demo/demo_ui/board/wl83/board_config.h) 选择 `CONFIG_BOARD_N7_AC7923AF`，[chip_cfg.h](sdk/apps/demo/demo_ui/board/wl83/chip_cfg.h) 定义容量，[N7 板级头文件](sdk/apps/demo/demo_ui/board/wl83/board_develop_n7_AC7923AF.h) 定义时钟、引脚和外设开关。[board_develop.c](sdk/apps/demo/demo_ui/board/wl83/board_develop.c) 将配置注册给设备驱动。 |
| 查屏幕与触摸 | [CO5300 面板驱动](sdk/apps/common/lcd/lcd_driver/mipi_lcd/lcd_mipi_co5300_262x928.c)、[逻辑分辨率](sdk/apps/common/lcd/include/lcd_config.h)、[CST3530 触摸驱动](sdk/apps/common/lcd/touch_driver/cst3530.c)。 |
| 读电池状态或了解供电 | [demo_pmu.c](sdk/apps/demo/demo_ui/board/wl83/demo_pmu.c) 定义本板电源配置，[axp2101.h](sdk/apps/common/pmu/axp2101/axp2101.h) 提供电池、供电和电源轨接口。 |
| 播放自己的声音 | [demo_pcm.h](sdk/apps/demo/demo_ui/include/demo_pcm.h) 是应用接口，[demo_pcm.c](sdk/apps/demo/demo_ui/demo_pcm.c) 实现 CS43131 初始化和 IIS0 发送。 |

SDK 的其他应用位于 [sdk/apps](sdk/apps)，多个应用共用的驱动和 LVGL 移植位于 [sdk/apps/common](sdk/apps/common)。底层音频代码在 [sdk/audio](sdk/audio)，芯片代码和下载工具在 [sdk/cpu/wl83](sdk/cpu/wl83)，库的接口头文件与预编译库分别在 [sdk/include_lib](sdk/include_lib) 和 [sdk/lib](sdk/lib)。

## 板级速查

IIC 地址均用 **7 位地址**。查驱动或用逻辑分析仪比对时，CST3530 的写地址字节 `0xB0` 对应表中的 `0x58`。

| 项目 | N7 示例默认配置 |
| --- | --- |
| 芯片与存储 | AC7923AF，Flash 16 MiB，DDR 16 MiB。N7 示例的 VM 起址为 `0xDED000`，大小为 64 KiB，定义见 [下载配置](sdk/cpu/wl83/tools/isd_config_rule.c)。 |
| 时钟 | 主晶振 24 MHz，系统 320 MHz，DDR 200 MHz，SFC 96 MHz，LSB 48 MHz。 |
| UART0（开发板） | 板端 TX 为 PB6、RX 为 PB7，2,000,000 baud，8N1。仅供已引出 UART 的开发板使用。量产设备建议使用 USB CDC。 |
| CO5300 AMOLED | 单数据通道 MIPI-DSI，RGB565。面板原生 262 × 928，旋转 270° 后 LVGL 坐标为 **928 × 262**。RESET 为 PB0，VCI_EN 为 PB1，TE 关闭。 |
| CST3530 触摸 | IIC0，SCL 为 PA12、SDA 为 PA13，400 kHz，地址 `0x58`。INT 为 PA14，RST 为 PA15。驱动每 20 ms 轮询。板级宏取值为 `SWAP_X_Y=1`、`X_MIRROR=1`、`Y_MIRROR=0`。 |
| AXP2101 电源管理 | 与触摸共用 IIC0，地址 `0x34`，IRQ 为 PB2。示例启用 ALDO1 并回读 1800 mV，电源键配置为按 1 秒开机、长按 4 秒关机。 |
| CS43131 耳机输出 | IIC1，SCL 为 PB4、SDA 为 PB5，400 kHz，地址 `0x30`。IIS0 TX 通道 0 使用 PE10 输出 BCLK、PE11 输出数据、PE12 输出 LRCLK，PE13 控制 DAC 复位。DAC 使用板上 24.576 MHz 参考时钟。 |
| PCM 格式 | 固定 48 kHz、16 位有符号小端，按 L、R 交错，每帧 4 字节。默认左右声道均衰减 24 dB。 |

## 构建与上板

Windows 安装杰理工具链后，从仓库根目录打开 PowerShell。工程的 [Makefile](sdk/apps/demo/demo_ui/board/wl83/Makefile) 默认在 `C:/JL/pi32/bin` 查找编译器。以下命令使用 SDK 自带的 Make 生成链接配置并构建 ELF，可在开发板未连接时运行。

```powershell
Set-Location sdk/apps/demo/demo_ui/board/wl83
$utils = (Resolve-Path '../../../../../tools/utils').Path
$env:Path = "$utils;C:\JL\pi32\bin;$env:Path"
& "$utils\make.exe" pre_build
if ($LASTEXITCODE -eq 0) {
    & "$utils\make.exe" -j8 '../../../../../cpu/wl83/tools/sdk.elf'
}
```

需要烧录时，将目标板置于杰理 USB 下载模式，在同一目录执行 `& "$utils\make.exe" -j8`。默认目标会打包并调用 USB 下载器，写入后将替换板上应用。生成的 `sdk.elf`、`app.bin`、`jl_isd.fw`、`jl_isd.ufw` 位于 [芯片工具目录](sdk/cpu/wl83/tools)。确认下载器报告 `Download completed.`，再通过屏幕、触摸和耳机检查运行结果。已接入 CDC 日志的固件还可通过 USB 查看运行状态。

## 修改示例时要保留的约定

- **界面**　应用自己的页面和事件处理可放在 [demo_ui](sdk/apps/demo/demo_ui)，从 N7 分支调用。操作 LVGL 控件应在 LVGL 任务中完成。新增编译单元时，同步更新示例的 Makefile 和 Code::Blocks 工程文件。在共享驱动中修改 N7 专用行为时，用板型或对应外设宏限定作用范围。
- **显示方向**　切换面板或旋转方向时，一起核对板级屏幕宏、`TCFG_LCD_DEVICE_NAME`、面板驱动注册名、`LCD_W/LCD_H` 和触摸轴映射。上板用滑块两端检查位置与方向。
- **共享 IIC0**　触摸通过 `late_initcall(tp_init)` 初始化，随后 `app_main()` 启动后台任务配置 AXP2101。新增 IIC0 访问时，沿用 `demo_iic0_lock()` 和 `demo_iic0_unlock()`，锁住从 START 到 STOP 的整笔事务。
- **音频上电**　保持 CS43131 复位，等 AXP2101 确认 ALDO1 后再启动音频。访问 IIS 寄存器前要打开 AC792 音频子系统时钟。CS43131 需启用晶振电路并等待 `XTAL_READY`。只需要显示与触摸时，可将板级 `TCFG_DEMO_PCM_ENABLE` 设为 `0`，保留 PMU 初始化。
- **替换音效**　将音频转成上述格式，替换 [内置 PCM](sdk/apps/demo/demo_ui/assets/poweron_48k_s16le.pcm) 后重新编译即可，转换命令见 [README](README.md)。从代码调用 `demo_pcm_play(samples, frames)` 时，长度单位是双声道帧。接口异步播放，样本缓冲区应保持有效且只读，直到 `demo_pcm_busy()` 返回 0。播放中再次提交会返回 `-EBUSY`。

## 第一次上板的验收

先确认横屏滑块出现，左右拖动时百分比跟随，再点 **Play sound** 检查耳机重播。通过开发板 UART0，或将这些日志接入 USB CDC 后，可看到 `[demo_pmu] ALDO1 enabled, 1800 mV` 和 `ALINK_SR = 48000`。使用随包音效时，播完会打印 `[demo_pcm] played 117504 stereo frames at 48000 Hz`。如果送帧完成但耳机无声，继续检查 DAC 的参考时钟、复位、静音状态和耳机口的实际输出。
