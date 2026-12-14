# 1. 代码固件

本目录包含仿生蝴蝶 ESP32-C3 飞控的完整源码、预编译烧录固件以及设计文档。

## 目录内容

- `butterfly/`：ESP-IDF v5.5.5 飞控工程源码（核心控制、MPU6050 姿态估计、电池监测、Wi-Fi SoftAP 与离线网页遥控、104 项宿主回归测试）
- `firmware/`：已编译好的 ESP32-C3 固件文件（`bootloader.bin`、`partition-table.bin`、`butterfly.bin`、`flasher_args.json`），可直接通过 `esptool` 或乐鑫烧录工具烧录
- `docs/`：软件架构、网页遥控说明、算法迁移记录、变更日志与历史台架手册

## 编译与烧录

### 环境要求

- ESP-IDF **v5.5.5**
- 目标芯片：`esp32c3`（4 MB Flash）

### 编译命令

```bash
cd butterfly
idf.py build
idf.py -p COMx flash monitor
```

> **注意**：如需修改 Kconfig 配置（如热点密码 `CONFIG_BUTTERFLY_AP_PASSWORD`），建议使用 `idf.py menuconfig` 并保持 `sdkconfig` 与 `sdkconfig.defaults` 同步。

### 直接烧录预编译固件

在 `firmware/` 目录下执行（将 `COMx` 替换为实际串口）：

```bash
esptool.py --chip esp32c3 -p COMx -b 460800 --before default_reset --after hard_reset write_flash \
  --flash_mode dio --flash_size 4MB --flash_freq 80m \
  0x0 bootloader.bin \
  0x8000 partition-table.bin \
  0x10000 butterfly.bin
```

## 运行宿主单元测试（可选）

无需连接硬件或安装 ESP-IDF，仅需 Node.js 与宿主 GCC 即可在 `butterfly/` 目录下运行核心状态机、混控、PWM 曲线与网页 JS 回归测试（详细说明见 `butterfly/tests/README.md`）：

```bash
cd butterfly
node tests/run_flight_runtime_tests.cjs gcc
node tests/run_servo_pwm_profile_tests.cjs gcc
node tests/run_servo_motion_tests.cjs gcc
node tests/run_motion_console_tests.cjs gcc
```

## 技术文档索引

| 文档 | 内容说明 |
| --- | --- |
| [`docs/SOFTWARE_ARCHITECTURE.md`](docs/SOFTWARE_ARCHITECTURE.md) | 系统模块划分、控制链路与配置开关矩阵 |
| [`docs/WEB_REMOTE.md`](docs/WEB_REMOTE.md) | 手机热点网页遥控协议、解锁与保护语义 |
| [`docs/STM32_FLIGHT_LOGIC_ANALYSIS.md`](docs/STM32_FLIGHT_LOGIC_ANALYSIS.md) | 扑翼运动与姿态控制算法迁移详解 |
| [`docs/PROJECT_WORKFLOW.md`](docs/PROJECT_WORKFLOW.md) | 硬件接口表与分阶段联调验证流程 |
| [`docs/CHANGELOG.md`](docs/CHANGELOG.md) | 版本迭代与实机验证记录 |
| [`docs/SERVO_BENCH.md`](docs/SERVO_BENCH.md) | 可选历史台架测试模式手册 |
| [`docs/MOTION_CONTROL.md`](docs/MOTION_CONTROL.md) | 可选历史 VOFA+ 串口调参手册 |
