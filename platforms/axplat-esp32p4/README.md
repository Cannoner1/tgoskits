# 在 ESP32-P4 v3.x 启动 ArceOS

ROM 从 flash 直启，以 RV32IMAC 软浮点 ABI 在 HP CPU0 的 M-mode 运行。
入口初始化 L2 RAM、栈、逐 CPU 区域和 CLIC 陷阱向量，再进入
`__axplat_main`。应用与只读数据在 flash 执行，调度器使用片上 L2 RAM。
Shell 默认启用两个 HP 核，使用 TLSF、8 KiB 任务栈和基于 SYSTIMER 的单次时钟事件。
UART0 的接收中断仍由 CPU0 处理。

## 双核启动

CPU0 先初始化两个 CPU 区域、调度器、控制台和 RAMFS，再经 PMU、时钟和复位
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

ESP32-P4 v3.1 及更新修订的 Shell 在创建 RAMFS 根目录之前，以 80 MHz
初始化 AP-Memory Hex PSRAM，探测容量并把它映射到 `0x4800_0000`。
启动时验证映射首尾能够读写，再将整个已验证的外部内存区交给 RAMFS 的
独立页池。文件内容页和文件缓存临时页使用该页池，目录、文件元数据和内核
任务栈仍使用片上 SRAM。PSRAM 探测或验证失败时，串口仍可进入 Shell，
但需要数据页的文件操作会失败。

N16R32 正常启动时应看到 `RAMFS PSRAM [0x48000000, 0x4a000000), 32 MiB`，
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
用于对照的单核镜像可用 `bash scripts/p4/build.sh shell 1` 构建，输出
`target/p4/arceos-esp32p4-shell-1cpu.bin`。

## 烧录与验证

在能访问板卡串口的主机中执行，将 `PORT` 换成实际端口（例如 `/dev/ttyUSB0`
或 `COM5`）。先确认芯片为 v3.x，Secure Boot 和 Flash Encryption 均关闭。
烧录会覆盖 flash 起始位置的现有固件，应先备份需要保留的镜像。

```sh
espflash board-info --port PORT --skip-update-check
espflash write-bin --chip esp32p4 --port PORT --baud 460800 --non-interactive --skip-update-check 0x0 target/p4/arceos-esp32p4-shell.bin
espflash monitor --chip esp32p4 --port PORT --monitor-baud 115200 --no-addresses --skip-update-check
```

双核镜像复位后应出现 `smp = 2`、`Secondary CPU 1 init OK.`、
`Available commands:` 和 `arceos:/$`。输入以下命令并回车，验证
UART0 接收、RAMFS 写入、读取和目录遍历。`cat` 应输出 `hello`，`ls` 应列出 `a.txt`。

```text
mkdir /demo
echo hello > /demo/a.txt
cat /demo/a.txt
ls /demo
```

## 最小启动镜像

`bash scripts/p4/build.sh hello` 保留原有验证应用，产物为
`target/p4/arceos-esp32p4.bin`。`P4_ARCEOS_OK` 表示应用从定时睡眠恢复；
随后出现 `P4_CONSOLE_READY` 和 `p4>` 表示最小命令终端已就绪。
两种镜像均检查 ROM 直启 magic 和 flash 偏移 `0x2000` 的二级引导头。
