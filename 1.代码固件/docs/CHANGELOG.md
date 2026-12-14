# 变更记录

每次改代码或配置后必须在此追加一条，并检查 `AGENTS.md` 是否需要同步。
没有核实过的内容写「未确认」，不要写成结论。

## 当前状态与待办

**当前基线**：`CONFIG_BUTTERFLY_ENABLE_WEB_FLIGHT=y`，正式 PWM 50 Hz，BOOT 仅停止，
台架（`SERVO_BENCH`）与 VOFA+ 串口调参（`MOTION_CONSOLE`）均关闭。

**固件状态**：2026-10-05 的栈溢出修复**已实机验证通过**——手机连上热点并打开网页不再重启。
2026-12-05 已完成热点网页彻底重写（Mode-2 双拇指工业航电飞控甲板、实时双翼运动学 + 双通道目标脉宽示波器、常驻顶栏急停、RTT 时延与终端事件流、横屏 FPV 自适应及 3 套 CRT 荧光屏配色）以及一轮系统级固件优化，构建与 104 项宿主回归全部通过，**待实机验证**。
当前固件 `butterfly.bin = 0xe08e0`（919776 字节），1.5 MB 应用分区（`0x177000`）剩 `0x96720` = 616224 字节 ≈ **40%**。
注意：因分区表已从 `singleapp` 切换为 `singleapp_large`，下次烧录须执行完整 `idf.py -C butterfly flash` 以同步写入新分区表。
用于核实的栈水位诊断日志已在确认后删除，正式固件不再有该输出。

**待办**

- [x] ~~烧录 2026-10-05 固件，确认手机连上热点后不再重启~~ —— **2026-10-05 实机通过**。
- [ ] 完整烧录（含新分区表）并实机验证网页飞控链整体（新 Mode-2 飞控甲板、实时示波器、分步 ADC 电压采样、状态灯三短闪/失联二短闪、双轴摇杆、有限宽限、停止原因/次数）。
- [ ] 装翼后的机械限位、闭环极性、舵机负载电流未验证（用户暂无双翼与连杆）。
- [ ] `butterfly/tests/run_battery_guard_tests.cjs` 需带 WebAssembly 后端的 Clang，本机暂不可运行。
- [ ] 历史的「偶发进入停止锁定」（2026-10-04 用户报告）尚无现场日志，未归因；
      新固件的「上次停止原因 / 停止次数」用于实机定位。

---

## 2026-12-05 — 热点遥控网页全面重写（Mode-2 双拇指航电飞控甲板）

**目的**：彻底摒弃旧版单列滚动表单布局，按真实手机双手遥控器人机工程与高端复古航电示波器质感重写 UI 与交互功能，同时 100% 保持原 WebSocket 协议、离线单文件自包含与全部安全约束。

**改动文件**

- `butterfly/main/web/index.html`
  - **一屏零滚动 Mode-2 飞控甲板**：竖屏下将顶栏遥测 + 示波器 + 左侧垂直机械油门推杆（含 21% 启动线与 `0%/35%/60%/90%` 快捷档位）+ 右侧高精度矢量云台摇杆（含动态中心拉线与 6% 死区环）+ 对称 `[ARM]`/`[STOP]` 互锁按键 + 模式切换/归零/直线键完整纳入单屏；横屏自动切换为 3 列双手 FPV 遥控器布局。
  - **常驻顶栏航电条与随时急停**：固定顶栏展示实时 2S 电压进度条（按 6.8～8.4 V 真实电压窗口绘制，不估算百分比）、IMU 状态、CRT 荧光屏配色一键切换（`P1` 荧光绿 / `P3` 复古琥珀 / `ICE` 工业青）以及全页面常驻的红色 `STOP` 急停键。
  - **实时双翼运动学 + 双通道目标脉宽示波器（Canvas 60fps）**：左半屏动态绘制 H1-L / H2-R 双翼角度与左右差动，右半屏实时滚动绘制反相目标脉宽波形与周期/脉宽读数，显式标注 `SIM TARGET`（指令目标可视化，不伪造舵机位置反馈）。
  - **增强诊断终端（`F2`）**：新增实测 WebSocket 往返时延（`RTT ms`）、会话代际号（`GEN`）、带时间戳的 `EVENT_LOG` 实时链路日志流，以及一键复制诊断报告功能；保留离线本地回环演示入口（`?demo=1`，不影响真实 `192.168.4.1` 连接）。

**未改动**：飞行算法与参数、`web_server.c`、`remote_state.c`、`WEB_FLIGHT` 配置与安全语义。

**验证方式**

- 宿主回归：全部 7 套运行器共 **104 个场景**全部通过（含网页实际 JS 9 项回归）。
- 真实浏览器视觉验证：在 `390×844` 竖屏（控制台 + 诊断页）及 `844×390` 横屏双手 FPV 布局下通过两轮渲染检查与微调，验证已解锁 + 60% 扑翼运行状态、波形渲染、对比度与单屏适配。
- 固件构建：`idf.py -C butterfly build` 通过（退出码 0），`butterfly.bin = 0xe08e0`（919776 字节，1.5 MB 应用分区剩 40%）。

**状态**：**构建、视觉检查与 104 项软件回归全部通过；待实机完整烧录验证。**

---

## 2026-12-05 — 固件系统级优化（分区与体积、零堆状态帧、NVS 容错、分步 ADC、状态灯对齐）

**目的**：在不改动任何飞行算法与控制参数的前提下，解决应用分区仅剩 6%、高频状态帧堆分配、每 100 ms 阻塞 17 次 ADC 采样、NVS 异常启动失败、台架死代码链接及状态灯枚举未对齐等工程隐患。

**改动文件**

- `butterfly/sdkconfig`、`butterfly/sdkconfig.defaults`（成对修改）
  - 分区表由 `CONFIG_PARTITION_TABLE_SINGLE_APP`（1 MB）切为 `CONFIG_PARTITION_TABLE_SINGLE_APP_LARGE`（`0x177000` ≈ 1.5 MB）。
  - 编译优化由 `CONFIG_COMPILER_OPTIMIZATION_DEBUG`（`-Og`）切为 `CONFIG_COMPILER_OPTIMIZATION_SIZE`（`-Os`）。
- `butterfly/main/web_server.c`
  - `send_status()` 改用静态缓冲 + 手写 `format_json_string()` 转义诊断文字，消除 10 Hz 状态帧下每次 2 次 `cJSON_CreateString` + `cJSON_PrintUnformatted` 的动态堆分配。
- `butterfly/main/wifi_ap.c`
  - `nvs_flash_init()` 返回 `ESP_ERR_NVS_NO_FREE_PAGES` 或 `ESP_ERR_NVS_NEW_VERSION_FOUND` 时自动 `nvs_flash_erase()` 并重试。
- `butterfly/main/battery_monitor.h`、`butterfly/main/battery_monitor.c`
  - 保留原有 `battery_monitor_read()`；新增 `battery_monitor_step()` 分步采样接口（每次仅执行 1 次 `adc_oneshot_read`，满 16 次输出均值）。
- `butterfly/main/CMakeLists.txt`
  - `servo_motion.c`、`servo_bench.c` 改为仅在 `CONFIG_BUTTERFLY_ENABLE_SERVO_BENCH` 启用时编译。
- `butterfly/main/butterfly.c`
  - `WEB_FLIGHT` 5 ms 主循环改用 `battery_monitor_step()`（约 80 ms/组，消除每 100 ms 连续 17 次阻塞读取尖峰）；移除已被 `flight_runtime_service_stop()` 覆盖的重复 `remote_state_expire_command()` 调用；条件化 `servo_bench.h` 引用。
  - 状态灯优先级补全 `STATUS_LED_BATTERY_LOW`（电池持续异常/过期三短闪）与 `STATUS_LED_LINK_LOST`（曾连接后断开热点每秒二短闪），与 `SOFTWARE_ARCHITECTURE.md` 第 3 节一致。

**未改动**：`flight_params.h`、PID/混控/Mahony 姿态算法与参数、50 Hz / 666 µs、MPU6050 I²C 100 kHz 速率（未实测上拉波形前保持不变）、`WEB_FLIGHT=y` 正式配置。

**验证方式**

- 宿主回归：全部 7 个运行器共 **104 个场景**全部通过（`remote_state` 10 + `web_server` 5 + 网页 JS 9 + `flight_runtime` 21 + `servo_pwm` 11 + `servo_motion` 12 + `motion_console` 22 + `imu_flight_algorithms` 8 + `flight_control` 6）。
- 固件构建：`idf.py -C butterfly build` 全量 845 步通过，0 warning / 0 error；`butterfly.bin = 0xd8500`（886016 字节，较优化前缩小 102352 字节），1.5 MB 分区剩 `0x9eb00`（649984 字节，42%）。

**状态**：**构建与 104 项软件回归全部通过；待实机完整烧录验证。**

---

## 2026-12-05 — 热点遥控网页改版为复古代码风

**目的**：按用户要求将手机热点遥控界面优化为复古代码终端风格，同时保持离线单文件自包含、既有 WebSocket 协议及安全语义完全不变。

**改动文件**

- `butterfly/main/web/index.html`
  - 视觉重构为深色 CRT 终端/荧光绿复古代码风：终端顶栏与闪烁光标、线框几何蝴蝶徽标、示波器十字准星双轴摇杆、`[ARM]`/`[STOP]`/`[ZERO]`/`[TRIM]` 命令行风格按键、寄存器命名式诊断网格（`ADC_GPIO0`、`IMU_BIAS`、`FC_STATE`、`LAST_STOP` 等）以及 `[F1]`/`[F2]`/`[F3]` 底部标签栏。
  - 全部使用离线系统等宽字体与原生 SVG，无外部网络请求，不显示任何未测量字段（温度/高度/电量百分比）。
  - 小优化：解锁按钮状态更新改为仅写 `#arm-label` 的 `textContent`，避免高频拖拽摇杆时重复重建按钮 DOM。

**未改动**：飞行算法与参数、`web_server.c`、`remote_state.c`、`WEB_FLIGHT` 配置、台架与 VOFA+ 开关、分区表。

**验证方式**

- 软件回归：`node butterfly/tests/run_remote_state_tests.cjs`（遥控授权 10 项 + WebSocket 5 项 + 网页 JS 9 项）、`run_flight_runtime_tests.cjs`（21 项）、`run_servo_pwm_profile_tests.cjs`（11 项），共 56 项全部通过。
- 视觉检查：在 `390×844` 移动端视口下完成离线页面渲染检查，控制页与状态页均无横向溢出、文字裁切或控件重叠。
- 固件构建：`idf.py -C butterfly build` 通过（退出码 0），`butterfly.bin = 0xf14d0`（988368 字节，1 MB 应用分区剩 60208 字节 ≈ 6%）。

**状态**：**构建与软件回归通过；待实机烧录验证。**

---

## 2026-10-05 — 修复手机连上热点后崩溃重启

**目的**：消除手机加入热点后 0.3～1.5 秒内出现
`Guru Meditation Error: Core 0 panic'ed (Stack protection fault)` 并循环软重启的问题。

**现象（用户实机日志，crash.log）**：两次崩溃都发生在 `wifi:station join` 与
「手机已连接飞控热点」之后不久；崩溃点在 newlib 的 `vfprintf/snprintf`，第二次回溯还进了 cJSON；
崩溃任务名乱码；`wifi:config nano formatting: disabled`（完整版 printf，浮点/格式化更吃栈）；
启动堆约 140 KB，不是内存不足。日志另有校验和不匹配，说明板上固件与当时 `build/` 不是同一份，
回溯里的函数名与行号只能当线索。

**诊断（已核实）**

- 崩溃任务确定为 **httpd 任务**：`cJSON` 全工程只用于 `web_server.c`，
  而 `cJSON_Print*` 只出现在 `send_status()` 里。
- 溢出量由 `build/butterfly.elf` 反汇编实测（非估算）：
  `socket_handler` 帧 656 B + `send_status` 帧 2144 B + newlib `_svfprintf_r` 帧 1152 B ≈ **3952 B**，
  再叠加 httpd 内部调用链，**超过 `HTTPD_DEFAULT_CONFIG()` 的默认 4096 B 栈**。
- `send_status` 那 2144 B 中包含栈上分配的 `char body[1536]`。
- RISC-V 栈向下增长，而任务 TCB 位于栈内存块的低地址端 → 溢出会覆盖 TCB → **任务名乱码**，与日志吻合。
- 硬件栈保护 `CONFIG_ESP_SYSTEM_HW_STACK_GUARD=y` 被触发即为 `Stack protection fault`。
- `CONFIG_FREERTOS_CHECK_STACKOVERFLOW_CANARY=y`（Method 2）**本来就已启用**，无需新开。

**诊断（仍属推测，未验证）**

- 触发时刻：`butterfly/main/web/index.html` 的 `socket.onopen` 会**立刻**发送一帧 `type:"status"`，
  随即进入 `send_status`。日志中看不到网页请求，是因为 `CONFIG_LOG_DEFAULT_LEVEL=3`（INFO）
  把 httpd 的请求日志整个编译掉了——**不能据此认为手机没有访问网页**，
  也不能排除是手机系统自动打开的强制门户（captive portal）页面。
- 「首次迁移版网页实测正常、这一轮才崩」：推测与新增状态字段及两处 `cJSON_PrintUnformatted`
  （用于转义中文诊断文字）有关。**未做逐版本二分验证。**

**改动文件**

- `butterfly/main/web_server.c`
  - `httpd_config_t.stack_size` 由默认 4096 提升到 **8192**。
  - `send_status()` 的 `char body[1536]` 改为 `static`（HTTP 服务只有 httpd 一个任务、
    处理函数串行执行，不存在并发写入）。
- `butterfly/main/butterfly.c`
  - 临时新增每 5 秒的栈水位日志（`uxTaskGetStackHighWaterMark()`，跑在 `esp_timer` 回调里，
    不占 5 ms 控制节拍、不新建任务），用于实机核实。
  - **2026-10-05 实机确认修复后，该诊断日志已全部删除**，正式固件不再输出栈水位信息。
- `butterfly/sdkconfig.defaults`
  - 显式写出 `CONFIG_FREERTOS_CHECK_STACKOVERFLOW_CANARY=y`（Method 2）。
    `butterfly/sdkconfig` 中本来就是 `y`，两处现已一致。
- `butterfly/tests/run_remote_state_tests.cjs`
  - 宿主测试用的 `httpd_config_t` 替身补上 `size_t stack_size` 成员，否则 `web_server.c` 编译不过。
- `butterfly/tests/web_server_test.c`
  - `initialize()` 增加回归护栏 `assert(saved_config.stack_size >= 8192)`，
    防止默认值被改回去后再次打穿栈。

**未改动**：飞行算法与参数、`WEB_FLIGHT` 配置、台架与 VOFA+ 开关、分区表。

**验证方式**

- 软件：`idf.py -C butterfly build` 通过，0 warning / 0 error；修复后对 ELF 反汇编复核，
  `send_status` 栈帧 **2144 → 608 字节**（降约 71%）。宿主回归 7 个运行器共 104 个场景通过。
- **实机（2026-10-05，用户执行，已通过）**：手机连上热点并打开网页，串口未再出现
  `Guru Meditation Error` 与 `rst:0xc` 循环，原来的必崩路径已消除。
- 实机同时读到各任务栈水位（诊断日志现已删除）：

  | 任务 | 栈 | 实测最大用量 | 剩余 |
  | --- | --- | --- | --- |
  | `httpd` | 8192 | **2984**（服务过网页之后） | 5208 |
  | `main` | 3584 | 2352 | 1232 |
  | `sys_evt` | 2304 | 1284 | 1020 |
  | `esp_timer` | 3584 | 1268 | 2316 |

  `httpd` 的 2984 字节与修复前按帧累加的估算（约 2.7 KB）吻合，8192 的选值有实测支撑。
  另：诊断日志里 `tcpip_thread` 一直报「未找到任务」，是任务名取错（IDF 的 lwIP 线程名不是上游默认值）。
  该日志已删除，未再追查。

**状态**：**已实机验证通过。** 诊断日志已删除，正式固件不含栈水位输出。

---

## 2026-10-04 — 按用户要求下线 VOFA+ 串口调参，源码移出 main/

**目的**：用户要求不再让 ESP32 运行 VOFA+ 串口调参相关代码，并把代码移到别处以便日后恢复。

**改动文件**

- `motion_console.c/.h`、`vofa_telemetry.c/.h` 由 `butterfly/main/` 移到 `butterfly/optional/vofa/`。
- `butterfly/main/CMakeLists.txt`：仅当 `CONFIG_BUTTERFLY_ENABLE_MOTION_CONSOLE` 时加入新路径的源文件与头文件目录。
- `butterfly/main/Kconfig.projbuild`：该选项 `default n`，且 `depends on SERVO_BENCH && SERVO_BENCH_CONTROL`。
- `butterfly/sdkconfig.defaults`：显式 `# CONFIG_BUTTERFLY_ENABLE_MOTION_CONSOLE is not set`。
- `butterfly/main/butterfly.c`：相关 include / 初始化 / 轮询 / 遥测调用全部包进 `#ifdef`，并加 `#error` 交叉校验。
- `butterfly/tests/run_motion_console_tests.cjs`：改到 `../optional/vofa` 新路径。
- 文档：`SOFTWARE_ARCHITECTURE.md`、`PROJECT_WORKFLOW.md`、`MOTION_CONTROL.md`、`SERVO_BENCH.md`、
  `butterfly/tests/README.md` 补上「已移出 main/、当前不编译、如何恢复」的现状说明。

**验证方式**：禁用配置从零构建 856 步、退出码 0、0 警告，`butterfly.bin` 983696 字节（分区剩 6%），
目标文件、`libmain.a`、链接映射与 ELF 符号表中均无 VOFA 符号；
启用配置（台架 + CONTROL + 串口）同样从零构建成功（858 步、252080 字节），
两个模块确实从新路径进入链接。完整日志见 `butterfly/vofa-disabled-fullbuild.log`
与 `butterfly/vofa-enabled-fullbuild.log`。宿主回归 104 场景通过。

**状态**：构建与软件回归通过；VOFA+ 从未做过实机联机验证（该控制源已停用）。

**重要约束**：`MOTION_CONSOLE` 依赖 `SERVO_BENCH && SERVO_BENCH_CONTROL`，而 `SERVO_BENCH`
与 `WEB_FLIGHT` 互斥——**恢复 VOFA+ 只能恢复成台架固件，不能叠加在网页飞行固件上**。

---

## 2026-10-04 — 新增双轴圆形摇杆、有限宽限与停止原因诊断

**目的**：响应「首次迁移固件功能测试正常、但偶发进入停止锁定」，并改善网页操控。

**改动**：网页端改为双轴圆形摇杆（横轴连续转向、纵轴沿用原 CH2 俯仰请求，强度保持独立滑条）；
放宽短时漏采与调度宽限；修复并发命令时间差导致的误超时；新增「上次停止原因」与「停止次数」诊断字段。

**验证方式**：独立 59 个软件场景通过；随后正式与台架配置均完成 847 步完整构建、退出码 0。
详见 `STM32_FLIGHT_LOGIC_ANALYSIS.md` 第 10 节。

**状态**：软件回归通过；**未实机验证**（其后实机测试即暴露本文件顶部的栈溢出崩溃）。

---

## 2026-10-04 — 迁移完整 STM32 飞行逻辑，恢复网页遥控

**目的**：按用户要求把 `D:\仿生蝴蝶\仿生蝴蝶666\仿生蝴蝶源码`（只读参考）中的飞行逻辑完整迁移到 ESP32。

**改动**：新增 `flight_runtime` / `flight_control` / `flight_stabilizer` / `flight_pid` / `wing_motion` /
`flight_mixer` / `imu_attitude`，参数集中在 `flight_params.h`；恢复 SoftAP + HTTP/WebSocket 网页遥控，
`remote_state` 负责会话代际、显式解锁、心跳超时与 STOP 锁定。正式链 50 Hz，共同半幅 666 µs。

**验证方式**：算法/网络 29 场景、运行时保护 16 场景、PWM 驱动 11 场景及既有回归共 97 场景通过，
含与原 C 源码的逐步差分（Butterfly 17500 步、FlightApp 6000 步）。详见 `STM32_FLIGHT_LOGIC_ANALYSIS.md` 第 9 节。

**状态**：软件回归与构建通过；当时用户报告网页功能实测正常（该版本不含后续新增字段）。

---

## 更早

阶段 0（工程基线）与阶段 1（无舵机上电检查：电池 ADC、MPU6050、状态灯）的实机验证记录，
以及阶段 2 的历史台架舵机验证，见 `PROJECT_WORKFLOW.md` 与 `SERVO_BENCH.md`。
