# 在 ESP32-P4 v3.x 启动 ArceOS

ROM 从 flash 直启，以 RV32IMAC 软浮点 ABI 在 HP CPU0 的 M-mode 运行。
入口初始化 L2 RAM、栈、逐 CPU 区域和 CLIC 陷阱向量，再进入
`__axplat_main`。应用与只读数据在 flash 执行，调度器使用片上 L2 RAM。
该配置启用单核、TLSF 和基于 SYSTIMER 的单次时钟事件，UART0 用于串口输出和中断接收。

## 构建与验证

在仓库根目录的 TGOSKits Docker 环境中执行：

```sh
bash scripts/p4/build.sh
```

脚本生成 `target/p4/arceos-esp32p4.bin`，并检查 ROM 直启 magic 和
flash 偏移 `0x2000` 的二级引导头。链接脚本验证入口地址、逐 CPU 区域及
堆空间。需要直接编译 ELF 时可运行 `cargo xtask arceos build --preset esp32p4`。

在连接板卡且能访问串口的主机中执行以下命令，将 `PORT` 替换为板卡实际端口
（例如 Linux 的 `/dev/ttyUSB0` 或 Windows 的 `COM5`）。先查询芯片版本，
确认是 v3.x，且 Secure Boot 和 Flash Encryption 均为 Disabled。
写入会覆盖 flash 起始位置的现有固件，应先保存需要保留的镜像。

```sh
espflash board-info --port PORT --skip-update-check
espflash write-bin --chip esp32p4 --port PORT --baud 460800 --non-interactive --skip-update-check 0x0 target/p4/arceos-esp32p4.bin
espflash monitor --chip esp32p4 --port PORT --monitor-baud 115200 --no-addresses --skip-update-check
```

打开监听后复位板卡。看到 `Hello from ArceOS on ESP32-P4!` 表示进入应用。
随后出现 `P4_ARCEOS_OK` 表示应用从定时睡眠恢复，可以作为 SYSTIMER、CLIC
与调度链路的板卡验证标记。出现 `P4_CONSOLE_READY` 和 `p4>` 后，可以输入
`help`、`uptime`、`echo hello` 或 `sleep`，用回车执行。接收通过 UART0 中断
唤醒等待输入的应用。这个命令终端用于验证串口和调度，文件系统命令由
`arceos-shell` 提供。该启动路径面向 v3.x ROM 直启、HP CPU0 和整数任务上下文。
