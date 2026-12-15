# 在 ESP32-P4 v3.x 启动 ArceOS

ROM 从 flash 直启，以 RV32IMAC 软浮点 ABI 在 HP CPU0 的 M-mode 运行。
入口初始化 L2 RAM、栈、逐 CPU 区域和 CLIC 陷阱向量，再进入
`__axplat_main`。应用与只读数据在 flash 执行，调度器使用片上 L2 RAM。
Shell 默认仅启用 HP CPU0，使用 TLSF、8 KiB 任务栈和基于 SYSTIMER 的单次时钟事件。
Shell 的周期调度间隔为 10 ms，独立的定时器仍可设置更近的到期时刻。
ROM 直启沿用 HP 根时钟。仅在检测到 XTAL 下的默认分频时，PSRAM 初始化
按 ESP-IDF 的常规 XTAL 配置把 MEM、SYS、APB 设为一分频，CPU 保持 40 MHz。
PSRAM 由独立的 MPLL 驱动。可通过 `camera` 查看实测 CPU 频率和分频系数。
启动时在绑定每核状态前尝试通过 UART0 输出
`ArceOS ESP32-P4: entered kernel`，用于确认 ROM 已交接到内核。
UART0 的接收中断仍由 CPU0 处理。

## 双核启动

显式指定双核时，CPU0 先初始化两个 CPU 区域、调度器、控制台和 RAMFS，再经 PMU、时钟和复位
寄存器释放 CPU1，并用 `BOOT_ADDR_HP_CORE1` 把入口地址交给 CPU1 的 ROM。
CPU1 装载自己的 12 KiB 启动栈，安装 CPU-local 和陷阱入口，再进入
`rust_main_secondary()` 启动本核调度器。SYSTIMER 由两个核共用计数器，
CPU0 和 CPU1 分别使用 Target 0、Target 2。跨核唤醒使用各自的
`FROM_CPU_INTR` 和本地 CLIC 19，先清硬件中断再处理调度通知。
双核配置给 CPU0 保留 16 KiB 启动栈，调度器预留 12 个任务槽（含内核任务），
给第二套每核队列和内核线程留出片上 SRAM。

## 地址转换与设备发现

ESP32-P4 在 M-mode 下使用硬件地址窗口。普通内存访问和设备寄存器使用恒等映射。
设备驱动的 MMIO 请求必须完全落在已声明的寄存器窗口内。
片上 HP SRAM 可通过地址加 `0x4000_0000` 取得非缓存别名。例如
`0x4ff9_0000` 对应 `0x8ff9_0000`，设备仍使用原始物理地址。
DMA 缓冲区切换到别名前会清理并失效缓存，归还前会再次失效缓存。
用户地址空间为空。通用内核堆继续使用片上 HP SRAM。

## RAMFS 使用外部 PSRAM

ESP32-P4 v3.1 及更新修订的 Shell 只启用通过验证的 200 MHz 配置。
按照 ESP-IDF 的 `clk_ll_mpll_set_config_v3`，先设置外部电容和预分频，
释放电容控制后校准 MPLL，并检查模拟分频、时钟源与两个 MSPI 端口的分频寄存器。
PSRAM 模式寄存器采用 200 MHz 参数。先在 20 MHz 写入并读回训练数据，
再用 400 MHz MPLL 二分频，在 200 MHz 校准 DQS 并验证读写。
接着在 `0x4800_0000` 验证 CPU 映射读写，用完整缓存行复核训练数据与内存首尾。
训练后按 ESP-IDF 的做法给 MSPI2 和 MSPI3 开启可变等待周期。控制器使用
400 MHz 核心时钟，串行时钟二分频。保留默认快速写入和读写拼接。
映射后不再发 ROM 命令或复位控制器。默认用 16 线。单独编译对照镜像可使用
`P4_PSRAM_X8=1 bash scripts/p4/build.sh shell 1`，仅改用 8 条数据线，
保持 200 MHz。恢复默认构建时需移除该环境变量。
`first` 和 `last` 分别表示内存首尾缓存行，`store` 为 CPU 写入，`WB` 为回写，
`INV` 为失效，`status` 为检查 MSPI 错误位，`read` 为失效后读回验证。
缓存逐级回写和失效后，交替写入两组数据，共验证四轮。串口输出各阶段，
如遇读回不符会保留首次失败地址、读写值、MSPI2 错误位和 AXI FIFO 状态。
日志中的 PSRAM 频率由时钟配置得出。CPU 频率通过 mcycle 与 SYSTIMER 估算。
启动时验证映射首尾能够读写。容量达到 16 MiB 时，顶部 9 MiB 固定留给预览，
其余部分交给 RAMFS 的独立页池。4 MiB 和 8 MiB 的板卡只启用 RAMFS。文件内容页和文件缓存临时页使用该页池，目录、文件元数据和内核
任务栈仍使用片上 SRAM。PSRAM 探测或验证失败时，串口仍可进入 Shell，
但需要数据页的文件操作会失败。

N16R32 正常启动时应看到 `RAMFS PSRAM [0x48000000, 0x49700000), 23 MiB`，
然后用下方命令验证写入、读取和删除。PSRAM 是易失内存，复位后文件清空。

分配器和调度器就绪后，平台通过 `rdrive::Platform::Static` 初始化设备注册表，
随后运行时载入链接进镜像的驱动登记项并探测设备。UART0 仍由 HAL 直接管理，
串口应正常显示并接收命令，且不再出现 `rdrive is not initialized` 警告。

## 构建 Shell

在仓库根目录的 TGOSKits Docker 环境中执行：

```sh
bash scripts/p4/build.sh
```

脚本默认用 `esp32p4-shell` 配方构建 `arceos-shell`，输出
`target/p4/arceos-esp32p4-shell.bin`。P4 版本使用无分页的 `ax_std`、
RAMFS 根目录及 UART0 接收中断。RAMFS 中的文件在重启后清空。
需要单独构建 ELF 时可运行 `cargo xtask arceos build --preset esp32p4-shell`。
显式指定单核时执行 `bash scripts/p4/build.sh shell 1`，输出
`target/p4/arceos-esp32p4-shell-1cpu.bin`。可用 `bash scripts/p4/build.sh shell 2` 构建双核对照镜像。

## 烧录与验证

在能访问板卡串口的主机中执行，将 `PORT` 换成实际端口（例如 `/dev/ttyUSB0`
或 `COM5`）。先确认芯片为 v3.x，Secure Boot 和 Flash Encryption 均关闭。
烧录会覆盖 flash 起始位置的现有固件，应先备份需要保留的镜像。

```sh
espflash board-info --port PORT --skip-update-check
espflash write-bin --chip esp32p4 --port PORT --baud 460800 --non-interactive --skip-update-check 0x0 target/p4/arceos-esp32p4-shell.bin
espflash monitor --chip esp32p4 --port PORT --monitor-baud 115200 --no-addresses --skip-update-check
```

默认镜像应出现 `smp = 1`，不会打印 CPU1 启动消息。
双核镜像复位后应出现 `smp = 2`、`Secondary CPU 1 init OK.`、
`Available commands:` 和 `arceos:/$`。输入以下命令并回车，验证
UART0 接收、RAMFS 写入、读取和目录遍历。`cat` 应输出 `hello`，`ls` 应列出 `a.txt`。

```text
mkdir /demo
echo hello > /demo/a.txt
cat /demo/a.txt
ls /demo
```

## 摄像头预览

本配置使用 ESPP4-A 的双通道 MIPI 接线。断电后接好 GC4023 摄像头和
ST7102 屏幕，再启动 Shell。传感器使用 GPIO9/10 作为 SDA/SCL、GPIO11
复位、GPIO21 默认输出 24 MHz 时钟。屏幕使用 GPIO46 复位、GPIO47 触控复位、
GPIO24 背光。其他型号的屏幕或传感器需要对应的初始化序列。

在串口输入 `camera panel` 可先用全屏色条验证 PSRAM 帧缓冲、显示 DMA 和
ST7102 屏幕。按 `q` 退回 Shell，再运行 `camera` 开始采集。
V17 色条按行写入，显示 DMA 通道 1 自动重载，等待退出时复用 Shell 的串口阻塞读取。
启动时和退出前各打印一次 `PanelStatus`。对照 `enabled`、`source`、`bridge` 和 `dma`，
检查显示通道是否保持开启，以及 DSI 桥是否记录同步或欠载事件。
每次进入预览前复位 DSI Host 和 PHY。ST7102 命令表只写不读，不请求逐条应答。
每次发送后等待命令和写载荷队列都为空，再等待面板规定的延迟，最短 1 ms。
若出现 `Panel(CommandFifoTimeout { ... })`，先看命令 `cmd`、等待阶段 `stage`、
队列状态 `status`、物理层 `phy` 和错误位 `int0/int1`。此时还没启动传感器。

GC4023 使用双通道 RAW10 输入，CSI 桥与 ISP 根据同一个行同步设置配置，
像素过滤范围从 0x18 开始，排除嵌入式元数据。ISP 选择 PLL160。
先用 24 MHz XCLK 采集 1920×1080 RGB565，DMA CH2 与 CSI 桥按 Slien 的配置每次请求 512 个 64 位字。
若等待 3 秒仍无完整帧且 CSI 桥报告残帧丢弃、缓冲区越界或异步 FIFO 溢出，尝试保持原尺寸，改用实验性的
12 MHz XCLK 和 128 字请求，按原传感器倍频关系将 CSI 每通道目标从 720 调为 360 Mbps。
这是配置估算值，传感器在较低参考时钟下的锁定和实际输出需要上板验证。
若实验时钟下传感器初始化失败或采集超时，会尝试 24 MHz 下的 640×360
中心裁剪。若仍丢帧，先试 12 MHz 裁剪，再试小窗口 RAW8 与 CPU 转色，先 24 MHz、最后 12 MHz。
小窗口每次请求 64 个字，取景范围和精细度会减小。PSRAM 始终保持 200 MHz。

DMA 在两个采集缓冲区间交替写入。首帧旋转、缩放、写回后才启动通道 1 的显示输出。
串口显示 `camera: first frame` 表示软件已更新首帧。看到 `camera: 10 frames delivered` 后移动镜头确认画面持续变化。
按 `q` 关闭预览并返回 Shell，再次执行 `camera` 应能重新启动。
退出后运行 `cat /demo/a.txt`，应仍可读出预览前写入的内容。

若出现 `Sensor(Sccb(Nack))` 或 `UnexpectedChipId`，请核对摄像头型号和排线。
`WindowReadback` 表示传感器输出尺寸与配置不符。`Panel` 表示屏幕控制器初始化失败。
`FrameTimeout` 时可从 `bridge_frame` 和 `isp_frame` 对照尺寸与行同步配置。
快照中的 `bridge` 是 CSI 桥原始中断标志，位 2 表示残帧丢弃，位 3 表示缓冲区越界，
位 4 表示异步 FIFO 溢出，位 5 仅表示 DMA 配置更新。例如 `0x24` 会触发重试，`0x20` 单独出现不会。
`isp` 的位 7 表示 Gamma 表错误。`host`、`phy_fatal`、`packet_fatal`、
`frame_crc`、`payload_crc` 用于核对 CSI-2 链路。`fifo_depth` 是采样时的桥缓存水位。
`channels` 为 DMA 使能位图，`dma` 为通道 2 中断状态，`dma_fifo` 为通道 FIFO 余量，`beats` 为已完成块的计数。
`dst_delta` 是目的地址相对本次起点的字节偏移，仅用于诊断。

## 最小启动镜像

`bash scripts/p4/build.sh hello` 保留原有验证应用，产物为
`target/p4/arceos-esp32p4.bin`。`P4_ARCEOS_OK` 表示应用从定时睡眠恢复；
随后出现 `P4_CONSOLE_READY` 和 `p4>` 表示最小命令终端已就绪。
两种镜像均检查 ROM 直启 magic 和 flash 偏移 `0x2000` 的二级引导头。
