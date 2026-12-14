# ESP32-Bionic-Butterfly（ESP32-C3 仿生蝴蝶扑翼飞行机器人）

基于 **ESP32-C3（ESP-IDF v5.5.5）** 开发的仿生蝴蝶扑翼飞行机器人开源项目，完整开源 **飞控固件源码与预编译固件**、**离线手机网页遥控端**、**3D 打印机械结构模型** 以及 **立创 EDA 飞控 PCB 工程与原理图**。

<p align="center">
  <img src="assets/hardware_overview.jpg" alt="ESP32-C3 仿生蝴蝶飞控与双舵机机身实物图" width="720" />
</p>

> [!IMPORTANT]
> **项目当前状态**：飞控核心固件、手机热点网页遥控（Mode-2 双拇指航电界面）、104 项软件回归测试、3D 打印机械结构（`仿生蝴蝶机械结构.stl`）及立创 EDA 专业版工程（`仿生蝴蝶V3_2026-12-14.epro2`）均已完整归档；空载双舵机运动与手机热点联调已实机验证，**装翼后的整机试飞、机械限位与闭环补偿极性仍在持续实测完善中**。

---

## 目录结构

```text
ESP32-Bionic-Butterfly/
├── 1.代码固件/                # ESP32-C3 飞控源码、预编译烧录固件与技术文档
│   ├── butterfly/             # ESP-IDF v5.5.5 完整工程源码 + 104 项宿主回归测试
│   ├── firmware/              # 预编译 .bin 固件（免搭建开发环境，可直接烧录）
│   └── docs/                  # 软件架构、网页遥控协议、算法迁移分析与变更记录
├── 2.3D打印件/                # 仿生蝴蝶 3D 打印机械结构模型
│   └── 仿生蝴蝶机械结构.stl   # 机身骨架与舵机安装结构 STL 模型
├── 3.PCB板/                   # 飞控板立创 EDA 工程、原理图与硬件复核说明
│   ├── 仿生蝴蝶V3_2026-12-14.epro2   # 立创 EDA 专业版完整工程（含原理图与 PCB）
│   ├── SCH_Schematic1_2026-09-20.pdf # 飞控板原理图 PDF
│   └── SCHEMATIC_REVIEW.md           # 初版原理图复核笔记与供电注意事项
├── assets/                    # 项目展示图片（机身与飞控实物图）
├── LICENSE                    # MIT 开源协议
└── README.md                  # 项目总览
```

---

## 核心特性

- **双舵机扑翼控制**：基于 ESP32-C3 LEDC 硬件 PWM（50 Hz 正式载波，中位 1520 µs，脉宽限幅 500～2500 µs），实现平滑缓启动、共同幅度调节、左右差动转向与俯仰偏置混控。
- **6 轴姿态感知与辅助**：板载 MPU6050（200 Hz 采样）+ 上电静止陀螺仪零偏标定 + Mahony 姿态解算；支持**手动模式**与**姿态辅助模式**（RECOVERY / AUTO 状态机）。
- **零依赖手机网页遥控**：飞控自带 Wi-Fi SoftAP 与离线单文件 Web 控制台，无需安装 App，手机浏览器直连 `http://192.168.4.1` 即可操控：
  - Mode-2 双拇指飞控甲板（左侧油门/扑翼强度推杆 + 右侧双轴矢量摇杆，支持横屏 FPV 布局）
  - 实时 60 fps Canvas 双翼运动学与双通道目标脉宽示波器
  - 2S 电池电压监测、IMU 状态、WebSocket 往返时延（RTT）与实时事件诊断终端
- **多重安全保护机制**：
  - 上电默认关闭 PWM，必须在强度/转向/俯仰三项归零且电源与 IMU 就绪后**显式解锁**才会输出
  - 单会话独占控制权、100 ms 心跳监测与超时停机、页面切后台/断线即停
  - `BOOT` 物理按键与页面常驻红色 `STOP` 急停键随时锁定并关闭 PWM
  - 2S 电池欠压/过压保护（7.0～8.6 V 有效窗口）与 IMU 连续异常保护

---

## 硬件清单与引脚定义

### 主要硬件组成

| 模块 | 型号 / 规格 | 说明 |
| --- | --- | --- |
| 主控芯片 | ESP32-C3-MINI-1（4 MB Flash） | 单核 RISC-V，内置 Wi-Fi |
| 扑翼舵机 | PTK 7465 Plus × 2 | 高压金属齿轮数字舵机（5.0～8.4 V，中位 1520 µs，7.4 V 堵转约 1.6 A/只） |
| 姿态传感器 | MPU6050 | I²C 通信，6 轴陀螺仪 + 加速度计 |
| 供电电池 | 2S LiPo（标称 7.4 V，满电 8.4 V） | 舵机直连 `VBAT_2S` |
| 飞控板 | 自研飞控 PCB | 详见 `3.PCB板/` |

### ESP32-C3 引脚分配

| 功能 | GPIO | 原理图信号 / 说明 |
| --- | --- | --- |
| 左舵机（H1，从机尾朝机头看） | `GPIO4` | `PWM1` → H1-1（H1-2 接 `VBAT_2S`，H1-3 接 GND） |
| 右舵机（H2，从机尾朝机头看） | `GPIO5` | `PWM2` → H2-1（H2-2 接 `VBAT_2S`，H2-3 接 GND） |
| MPU6050 I²C（SDA / SCL） | `GPIO3` / `GPIO1` | 板上 4.7 kΩ 上拉 |
| MPU6050 AD0 / INT | `GPIO6` / `GPIO7` | 地址与中断引脚 |
| 电池电压检测（ADC） | `GPIO0` | `VBAT_2S` 经 300 kΩ / 100 kΩ 电阻分压（1/4 分压比） |
| 状态指示灯 | `GPIO8` | 低电平点亮，指示就绪 / 运行 / 欠压 / 失联状态 |
| BOOT 急停与下载键 | `GPIO9` | 运行期间按下立即急停并关闭 PWM |
| 原生 USB（D− / D+） | `GPIO18` / `GPIO19` | 固件烧录与串口日志 |

> [!WARNING]
> **硬件安全注意事项（务必阅读）**
> 1. **USB 调试前必须断开两只舵机**：现有初版原理图中 Q1 电源切换 MOSFET 的体二极管可能使 USB 供电反灌至 `VBAT_2S` 舵机接口（详见 `3.PCB板/SCHEMATIC_REVIEW.md`）。
> 2. **软件急停不等于切断舵机电源**：舵机供电直连 `VBAT_2S`，拆装摇臂、连杆或翅膀前务必彻底断开电池与 USB。
> 3. **首次装翼前请先空载测试**：确认左右摇臂中位（1520 µs）、运动方向及机械限位无干涉后再带载测试。

---

## 快速开始

### 方式一：直接烧录预编译固件（推荐新手）

无需安装 ESP-IDF，直接使用 `esptool` 或乐鑫官方 Flash Download Tool 烧录 `1.代码固件/firmware/` 中的三个文件（芯片选择 `esp32c3`，Flash 模式 `DIO`，大小 `4MB`，频率 `80MHz`）：

| 烧录地址 | 文件 |
| --- | --- |
| `0x0` | `1.代码固件/firmware/bootloader.bin` |
| `0x8000` | `1.代码固件/firmware/partition-table.bin` |
| `0x10000` | `1.代码固件/firmware/butterfly.bin` |

使用命令行烧录示例（将 `COMx` 替换为实际串口号）：

```bash
esptool.py --chip esp32c3 -p COMx -b 460800 --before default_reset --after hard_reset write_flash \
  --flash_mode dio --flash_size 4MB --flash_freq 80m \
  0x0 1.代码固件/firmware/bootloader.bin \
  0x8000 1.代码固件/firmware/partition-table.bin \
  0x10000 1.代码固件/firmware/butterfly.bin
```

### 方式二：从源码编译（ESP-IDF v5.5.5）

```bash
cd 1.代码固件/butterfly
idf.py set-target esp32c3
idf.py menuconfig          # 可在「仿生蝴蝶网页遥控」菜单中自定义 Wi-Fi 热点密码
idf.py build
idf.py -p COMx flash monitor
```

> **提示**：工程使用 4 MB Flash + `singleapp_large`（1.5 MB 单应用分区），首次烧录或切换分区表后请执行完整 `idf.py flash`（而不仅是 `app-flash`）。

### 手机网页遥控操作

1. 给飞控接通 2S 电池并**保持机身静止数秒**，等待电池电压确认与 MPU6050 静止零偏标定完成。
2. 手机连接飞控发出的 Wi-Fi 热点 `Butterfly-FC-XXXX`（热点密码配置项见 `1.代码固件/butterfly/main/Kconfig.projbuild` 中的 `CONFIG_BUTTERFLY_AP_PASSWORD`，正式使用前建议通过 `idf.py menuconfig` 修改为自定义密码）。
3. 打开手机浏览器访问 **`http://192.168.4.1`**。
4. 确认状态显示就绪且油门/摇杆归零后，点击 **`[ARM]`** 解锁即可开始控制；随时可点击顶栏红色 **`STOP`** 或按板上 **`BOOT`** 键急停锁定。

更多详细文档请查阅 [`1.代码固件/README.md`](1.代码固件/README.md) 及 [`1.代码固件/docs/`](1.代码固件/docs/)。

---

## 开源协议

本项目基于 [MIT License](LICENSE) 开源，欢迎自由学习、修改、复刻与二次开发。
