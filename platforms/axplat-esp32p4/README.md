# 在 ESP32-P4 v3.x 启动 ArceOS

ROM 从 flash 直启，以 RV32IMAC 软浮点 ABI 在 HP CPU0 的 M-mode 运行。
入口初始化 L2 RAM、栈、逐 CPU 区域和 CLIC 陷阱向量，再进入
`__axplat_main`。应用与只读数据在 flash 执行，调度器使用片上 L2 RAM。
该配置启用单核、TLSF 和基于 SYSTIMER 的单次时钟事件，UART0 用于串口输出和中断接收。

## 构建 Shell

在仓库根目录的 TGOSKits Docker 环境中执行：

```sh
bash scripts/p4/build.sh
```

脚本默认用 `esp32p4-shell` 配方构建 `arceos-shell`，输出
`target/p4/arceos-esp32p4-shell.bin`。P4 版本使用无分页的 `ax_std`、
RAMFS 根目录及 UART0 接收中断。RAMFS 中的文件在重启后清空。
需要单独构建 ELF 时可运行 `cargo xtask arceos build --preset esp32p4-shell`。

## 烧录与验证

在能访问板卡串口的主机中执行，将 `PORT` 换成实际端口（例如 `/dev/ttyUSB0`
或 `COM5`）。先确认芯片为 v3.x，Secure Boot 和 Flash Encryption 均关闭。
烧录会覆盖 flash 起始位置的现有固件，应先备份需要保留的镜像。

```sh
espflash board-info --port PORT --skip-update-check
espflash write-bin --chip esp32p4 --port PORT --baud 460800 --non-interactive --skip-update-check 0x0 target/p4/arceos-esp32p4-shell.bin
espflash monitor --chip esp32p4 --port PORT --monitor-baud 115200 --no-addresses --skip-update-check
```

复位后应出现 `Available commands:` 和 `arceos:/$`。输入以下命令并回车，验证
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
