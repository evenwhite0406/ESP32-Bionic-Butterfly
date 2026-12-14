# 仿生蝴蝶软件架构与新增功能方案

本文以已确认的飞控原理图、ESP32-C3、2S 标称 7.4 V 电池和手机遥控为前提。安全启动、GPIO8状态灯、GPIO0电压、MPU6050身份与六面原始方向、历史100Hz采样和静止零偏已有用户实物验证。2026-10-04完成STM32飞行算法迁移，新增Mahony姿态估计、原混控、手动PID和自动辅助，正式采样200Hz、控制5ms。现板保留1520µs已定位中位；装翼后的限位、闭环方向和飞行效果待实机确认。源码分析、全部参数及验证见 `STM32_FLIGHT_LOGIC_ANALYSIS.md`。

## 1. 手机遥控：Wi-Fi 热点与本地网页

用户已实测热点与网页遥控可用、H1/H2独立和双路小幅空载运动正常，并确认摇臂中位。此前因发热暂停热点、使用BOOT台架和VOFA+；按最新要求本轮恢复既有网络架构，配置为 `BUTTERFLY_ENABLE_WEB_FLIGHT=y`、台架/串口调参关闭。当前仍无双翼与连杆，先验证正式网页指令、原始运动参数和保护动作；机构负载、端点与实飞后续验证。操作见 `WEB_REMOTE.md`，历史台架见 `SERVO_BENCH.md` 与 `MOTION_CONTROL.md`。

飞控作为 Wi-Fi 热点，手机连接后在浏览器访问 `http://192.168.4.1`。网页和 WebSocket 服务均由 ESP32-C3 提供，不依赖互联网或手机 App。此前的 BLE GATT 方案暂不启用；网页通过 IP 访问使用的是 Wi-Fi，而不是蓝牙。具体使用和验证范围见 `WEB_REMOTE.md`。

当前 WebSocket 指令和遥测分为以下几类：

| 数据 | 方向 | 内容 |
| --- | --- | --- |
| 解锁 | 手机 → 飞控 | 显式arm，强度/转向/俯仰必须为0、物理条件就绪，授予唯一会话及新generation |
| 控制值 | 手机 → 飞控 | 序号、generation、独立强度0～100、摇杆转向/俯仰−100～100、自动辅助请求；经flight_control生成左右翼目标 |
| 停止 | 手机 → 飞控 | STOP最高优先级，撤销授权并关闭PWM；重新运动必须重新解锁 |
| 状态 | 飞控 → 手机 | 电压与数据龄、IMU健康/标定、实际解锁/幅度运行状态、GLIDE/STRAIGHT/左右转、RECOVERY/AUTO与当前故障、最近停止原因/停止次数 |

网页服务回调只解析、校验和保存高层指令，主循环经 `flight_runtime` 提交唯一正式PWM输出。已解锁时网页每100ms发运动心跳，1000ms控制超时撤销授权；控制会话真实断开、STOP、BOOT及页面进入后台仍立即停止，重连不恢复旧授权。提交前在状态锁下核对generation，旧快照不能跨越STOP重新启动PWM；锁内以有符号时间差处理较旧调用时间，避免并发刷新命令后无符号下溢误超时。摇杆负转向左、正转向右；前推俯仰负、后拉正，松手两轴回零，强度滑条保持。GLIDE低强度仍有静态保持PWM，STOP才关闭输出。

## 2. 电池电压与电量显示

原理图中 `VBAT_2S` 经 300 kΩ 上臂、100 kΩ 下臂接到 GPIO0，理论关系为 `Vbat = Vadc × 4`。满电 8.4 V 时 ADC 端约 2.1 V。软件使用 ADC1 单次采样、12 dB 衰减和芯片校准，将 ADC 毫伏值换算为电池毫伏值。

起始方案为每 100 ms 采样一组、丢弃首样并对后续样本做滤波；每 0.5～1 s 更新显示和遥测。记录静止、单舵机和双舵机负载下的万用表对照值，再确定软件校正系数、欠压阈值、持续时间与恢复滞回。2S 电池的电压受负载、电芯类型和温度影响；在没有电流传感器的现有硬件上，只显示实时电压与“正常/偏低/危险”分档，不把电压换算结果称为精确剩余电量。

该分压器的等效源阻抗为 75 kΩ，原理图未见 ADC 输入旁路电容；若实测抖动或偏差明显，先通过多次采样和万用表校正评估，再考虑在后续 PCB 版本为 ADC 输入增加约 100 nF 旁路电容。原理图复核提出 Q1 的体二极管可能在只接 USB 时反灌 `VBAT_2S`；用户说明 PCB 设计意图为同时供电且防倒灌，实际电源切换仍需实测。在电池与 USB 同时接入时，ADC 读数已与万用表结果基本一致；后续仍需在舵机负载下核对供电与采样。

## 3. 单色状态灯

原理图的 GPIO8 经 LED 与电阻接到 3.3 V，预计低电平亮。GPIO8 同时是 ESP32-C3 启动配置脚；上电和复位期间保持原理图的上拉配置，只在应用启动后配置为输出。单色灯通过闪烁节奏区分模式，建议先采用下表，实物确认亮灭极性后固定：

| 状态 | 灯效 | 优先级 |
| --- | --- | --- |
| 故障 | 每秒约 5 次连续闪烁 | 最高 |
| 电池危险 | 每秒重复三次短闪 | 高 |
| 链路失联 | 每秒重复两次短闪 | 高 |
| 已解锁 | 常亮 | 中 |
| 已连接但未解锁 | 每 2 秒重复两次短闪 | 中 |
| 热点等待手机连接 | 每 2 秒单闪 | 低 |
| 启动自检 | 短暂单闪 | 最低 |

状态灯模块只接收**最终状态**，不自行判断电池、连接和解锁条件。模式冲突由状态机按优先级处理。灯效用周期定时更新 GPIO，不在控制任务中阻塞等待。

## 4. 代码结构

先保持一个 ESP-IDF `main` 组件，在其中按职责拆分 `.c/.h`；各模块只通过接口传递数据，不直接修改其他模块的内部变量：

```text
butterfly/main/
  butterfly.c          启动顺序与任务创建
  board.c/.h           板级初始化与舵机信号默认低电平
  board_pins.h         唯一引脚映射
  battery_monitor.c/.h ADC、校准、滤波与电压状态
  battery_guard.c/.h   电压范围、连续确认与采样超时判定
  status_led.c/.h      GPIO8 灯效
  wifi_ap.c/.h         本机热点、固定 IP、手机连接事件
  web_server.c/.h      网页与 WebSocket 指令入口
  web/index.html       自包含手机遥控界面
  remote_state.c/.h    会话/代际、显式解锁、控制校验、遥测快照、停止与超时
  flight_params.h      原STM32机械/输入/PID/辅助参数集中管理
  flight_runtime.c/.h  物理门禁、BOOT停止、姿态供给和唯一正式PWM提交
  flight_control.c/.h  原动力缓启动、强度周期、手动/自动切换和操纵混控编排
  flight_stabilizer.c/.h 原RECOVERY/AUTO、周期平均、姿态P/D及应急状态
  flight_pid.c/.h      原定点PID、积分与输出保护
  wing_motion.c/.h     原负余弦、连续相位和完整周期计数
  flight_mixer.c/.h    左右半幅差动、基线偏置、镜像及最终脉宽限幅
  servo_pwm.c/.h       所选单路或双路 LEDC PWM、限幅和输出关闭
  servo_motion.c/.h    纯曲线、连续相位、参数渐进、差动/偏置与左右目标
  servo_bench.c/.h     CENTER/SWING/CONTROL 调度、BOOT、停止、目标与状态接口
  imu_mpu6050.c/.h     I²C 读取与量程配置
  imu_calibration.c/.h  静止检测与陀螺仪零偏计算
  imu_attitude.c/.h    原Mahony六轴/低通，物理单位与当前机身轴映射
```

```text
butterfly/optional/vofa/   暂存目录：默认不编译，仅当 CONFIG_BUTTERFLY_ENABLE_MOTION_CONSOLE=y 时加入构建
  motion_console.c/.h  USB 文本命令解析、整数校验与目标提交
  vofa_telemetry.c/.h  FireWater 10 通道状态帧、50 ms 调度与曲线开关
```

`main/CMakeLists.txt` 显式列出源文件和 IDF 组件依赖；当前启用的精简构建会只编译声明依赖的组件。VOFA+ 串口调参与遥测源码已移至 `butterfly/optional/vofa/`，由 `CONFIG_BUTTERFLY_ENABLE_MOTION_CONSOLE` 条件加入源文件与头文件路径；关闭时不编译、不接收命令、不发送曲线帧，普通启动与故障日志仍保留。网页指令不会直接调用 PWM 驱动；停止命令由主循环处理。

当前上述模块已按职责拆分，正式链为 `网页→remote_state→flight_runtime→flight_control→wing_motion→flight_mixer→servo_pwm`，姿态/PID由独立纯算法模块提供。源工程实际使用StdPeriph/CMSIS，不复制其TIM/GPIO/中断或LSM驱动。正式与台架编译互斥，本轮网页控制实际映射左右舵机，VOFA+控制源关闭。首次迁移97场景和完整构建记录见分析文档第9节，用户随后报告功能测试通过；此次双轴摇杆与有限宽限另有独立回归，记录见第10节。软件测试不代表新功能实物动作或带翼飞行已通过。

此次独立59个软件场景通过，正式及独立台架完整构建均847步、退出码0，日志未检出编译错误或警告；正式固件983696字节，构建记录见分析文档第10.5节。本次未烧录硬件，台架兼容构建不改变正式配置。

上一阶段 BOTH 小幅往复构建、用户双路空载验收均已通过。CENTER + BOTH 在实际 D 盘工程通过 ESP-IDF v5.5.5 完整构建（退出码 0），生成 `sdkconfig.h` 已确认 CENTER + BOTH；`butterfly.bin=0x390d0` 字节，应用分区剩余 78%。使用正式 GCC 参数独立编译真实 `servo_bench.c` 的 SWING + BOTH/H1/H2、CENTER + H1/H2 分支均通过。上述为历史固定模式软件记录。摇臂中位已由用户确认，连杆固定中位和带载运动待实测；驱动故障注入尚未执行。

历史VOFA+阶段：BOTH + CONTROL + 串口 + VOFA+ 在 D 盘工程通过 ESP-IDF v5.5.5 / ESP32-C3 完整构建，`butterfly.bin=0x3a8c0`（239808 字节），1 MB 应用分区剩余 77%。实际 C 运动模块回归 12 项、串口/台架/运动/遥测两分支22项通过。该模式的源码保留在 `butterfly/optional/vofa/`，当前不参与构建、不启用。

2026-10-04：按用户要求把 `motion_console`/`vofa_telemetry` 移出 `main/`、关闭编译入口并保留恢复能力，正式配置仍为 `WEB_FLIGHT=y`。

2026-10-05 独立复核（使用独立构建目录与临时 `SDKCONFIG`，未改动本仓库的 `sdkconfig`；完整日志存于 `butterfly/vofa-disabled-fullbuild.log` 与 `butterfly/vofa-enabled-fullbuild.log`）：

- 禁用配置从零构建 856 步、退出码 0、0 条编译警告，`butterfly.bin=0xf0290`（983696 字节，分区剩 6%）；目标文件、`libmain.a`（21 个成员）、链接映射与 ELF 符号表中均无 `motion_console`/`vofa_telemetry`，ELF 中也不再含任何 VOFA/FireWater 字符串。`main/butterfly.c` 中那句“串口调参已关闭”的启动提示只在“台架 + CONTROL”构建下编译；网页飞行固件里 VOFA 不可能启用，故不再打印该提示。
- 启用配置（台架 BOTH + CONTROL + 串口）同样从零构建成功，858 步、退出码 0、0 条编译警告，`butterfly.bin=0x3d8b0`（252080 字节，剩 76%）；日志中可见 `__idf_main.dir/__/optional/vofa/{vofa_telemetry,motion_console}.c.obj` 的编译行，证明两个模块确实从新路径进入链接。该配置仅用于验证恢复路径，不改变当前正式配置。
- 宿主回归：7 个运行器共 104 个场景通过（含串口/台架/遥测 22 项）；`run_battery_guard_tests.cjs` 需要带 WebAssembly 后端的 Clang，本机暂不可运行，与本次搬移无关。

### 正式网页飞行参数与安全链

- `servo_pwm_init_flight()`：两路GPIO仍为4/5，LEDC通道0/1共享低速定时器0、14位、hpoint=0；正式50Hz、500～2500µs，初始输出关闭。台架使用独立333Hz、1470～1570µs配置。
- `flight_control`：原666µs共同半幅、450～350ms周期、每5ms幅度变化10µs、原整数周期平滑、左右±166µs差动、+1/−1镜像、原无动力静态保持。
- 网页强度先转换原CH3；20%以下无动力，21%以上渐升至共同666µs，60%目标周期391ms。强度不是简单乘以666的幅度百分比。方向先转换原CH1并沿用±50raw死区，−30/+30分别产生+42/−42µs飞手差动。
- 摇杆纵轴`pitch_percent`先转换原CH2；动力手动模式请求P±55µs左右反向基线偏置，辅助AUTO请求原±10°目标。roll仍为原默认0°目标，横轴仍飞手差动加自动补偿；RECOVERY先用原0°启动恢复，结束后AUTO跟随俯仰杆，未改变PID/机械参数。
- `imu_attitude`：当前MPU±2g/±250°/s先扣零偏并转换物理单位，正式200Hz采样；Mahony twoKp=1/twoKi=0、7/8低通、0.75～1.25g可信纠正。有效dt支持1～50ms，内部积分分段≤20ms，正常5ms路径与原算法保真。当前机身输出roll、−pitch、yaw及gx、−gy、gz，闭环机械方向待实机确认。
- `flight_runtime_note_imu_failure()`：连续少于5次读取失败且有效姿态不超过50ms时保留已完成零偏和最近姿态；成功样本清错误计数。第5次失败、姿态无效/超过50ms或控制间隔超过50ms撤销授权，持续故障才重新建立标定。
- 正式控制主任务优先级6，高于默认HTTP任务5、低于Wi-Fi/lwIP系统任务，减小网页交互挤占控制调度；名义控制周期仍5ms。
- 上电/未解锁不扑翼；BOOT只急停。STOP、真实断线/1000ms无运动心跳、电池连续3次异常、确认IMU故障或控制过期、驱动错误均撤销授权并停止；恢复后强度/转向/俯仰归零、重新解锁，驱动故障要求复位。新增最近停止原因与次数用于实机定位，不由代码推定用户每次停机的实际原因。
- `flight_runtime`负责最终授权和单一执行器提交，网络回调只存高层控制。正式模式不执行 `servo_bench` 或串口运动命令；姿态辅助可显式开启，初始手动基础模式。

### 舵机模块与双路配置（保留的历史台架）

下述BOOT启动、333Hz与小幅/VOFA+约束属于可选台架模式。当前使用上述正式50Hz网页链；需要返回台架时关闭WEB_FLIGHT、启用BENCH并重新编译烧录。

历史台架按相同机械结构参考原 `Hardware/Butterfly.c` 组织负余弦、左右方向和差动/偏置：`servo_motion`负责目标，`servo_bench`负责BOOT与运行状态，`servo_pwm`负责限幅和LEDC。串口只提交运动目标，历史阶段加入空载参数校验、连续相位和平滑调参，未启用大幅飞行参数；本轮正式原参数位于独立flight模块。

`main/Kconfig.projbuild` 的 `BUTTERFLY_SERVO_BENCH_OUTPUT` 为互斥choice，可选H1/H2/BOTH；`BUTTERFLY_SERVO_BENCH_MOTION` 可选CENTER/SWING/CONTROL。该历史阶段选择BOTH + CONTROL并启用串口。只有台架固件在电池和IMU就绪后点按并松开BOOT才输出；正式网页固件BOOT仅停止。切换编译接口或模式须停机、修改配置并重新编译烧录。

`servo_pwm_init(servo_pwm_output_t output)` 只配置选择的接口。双路时 LEDC 通道 0 接 H1/GPIO4，通道 1 接 H2/GPIO5，共享低速定时器 0、333 Hz、14 bit、`hpoint=0`。初始化 duty 为 0 并关闭输出；`servo_pwm_set_pulses_us(h1_us, h2_us)` 分别按 1470～1570 µs 限幅，单路模式只更新已选接口。双路先串行写入两路 duty，再依次调用 `ledc_update_duty()`，无需渐变服务；共享定时器不意味着两路具有原子锁存或零更新时间差。驱动错误时关闭已配置接口，台架锁定本次运行。停止后已配置接口回到低电平，未选接口保持板级低电平。

`servo_motion` 的原始纯曲线保留：启动保持 1520 µs 中位 1000 ms，随后令 `phase = (elapsed_ms - 1000) % 2000`，将 `-cosf(2π × phase / 2000 + π/2) × 20` 四舍五入后加到中位。新增 `servo_motion_targets_t`，包含 `h1_pulse_us` 与 `h2_pulse_us`；`servo_motion_targets(elapsed)` 根据同一运行时间返回 H1 原曲线与 H2 的 `3040 - 原曲线` 镜像目标。因此两路均为 1500～1540 µs，目标之和恒为 3040 µs，往复周期 2000 ms（0.5 Hz）。从启动计时，1000/1500/2000/2500/3000 ms 的 H1 为 1520/1540/1520/1500/1520 µs，H2 为 1520/1500/1520/1540/1520 µs。目标脉宽按余弦变化，PWM 本身仍是脉冲信号。

`servo_motion` 的 CONTROL 状态把设置目标与实际渐进参数分开，使用共同连续相位；公式为左 `1520-P+(A+T)×w`、右 `1520+P-(A-T)×w`，`w=-cos(相位)`。默认 A/PERIOD/T/P=20/2000/0/0，校验 A=0～20 µs、周期 1000～4000 ms、T/P=±10 µs 且 `abs(T)<=A`。BOOT 后中位保持 1000 ms，再从零运动参数渐进；A/T/P 各最多 10 µs/s，周期最多 500 ms/s，两路脉宽各最多 300 µs/s，单次时间步长最多 20 ms，长延迟不一次追赶。T/P 的空载脉宽含义不代表实际转向/俯仰效果，具体见 `MOTION_CONTROL.md`。

`servo_bench` 每 10 ms 调度并检查运行条件。CENTER 始终使用两路 1520 µs；SWING 调用保留的纯曲线；CONTROL 调用运动状态更新接口，统一提交两路目标，不在调度层复制曲线或混控公式。它继续负责 BOOT 启动/停止和每次上电只运行一次；停止后须 RESET 重试，无 10 秒自动停止。电池准入、IMU 条件或驱动失效时关闭全部已配置输出。命令 `center` 平滑回中位但保持 PWM，`stop` 立即停 PWM 并锁定，不等待渐进。

### VOFA+ 命令与遥测（当前停用）

源码位于 `butterfly/optional/vofa/`，默认不参与构建。恢复步骤：`idf.py menuconfig` 依次启用 `BUTTERFLY_ENABLE_SERVO_BENCH`、选择 `BUTTERFLY_SERVO_BENCH_CONTROL`、启用 `BUTTERFLY_ENABLE_MOTION_CONSOLE`，然后重新编译烧录。注意 `MOTION_CONSOLE` 依赖 `SERVO_BENCH && SERVO_BENCH_CONTROL`，而 `SERVO_BENCH` 与 `WEB_FLIGHT` 互斥，因此恢复得到的是台架调试固件，不能叠加在网页飞行固件上；`main/butterfly.c` 顶部另有 `#error` 交叉校验防止手工配置越界。解除后按 `MOTION_CONTROL.md` 联机。

`motion_console` 在主循环中非阻塞读取 USB Serial JTAG 次级控制台 `/dev/secondary`，保留主 UART 配置。输入必须是 ASCII 文本、空格分隔、实际 LF/CRLF 结束；校验完整十进制整数、参数个数和范围后，通过 `servo_bench_set_motion_config()` 整组提交。命令为 `motion A PERIOD T P`、`amp N`、`period N`、`turn N`、`pitch N`、`center`、`stop`、`help`、`status` 与 `stream on/off`。非法或超长行整行拒绝，不改变原目标；参数只存 RAM，复位恢复默认。命令不能直接启用 LEDC、替代 BOOT 启动或解除停止锁定。

`vofa_telemetry` 每 50 ms 读取台架快照，输出 `motion:` 标签的 FireWater CSV 行：H1 脉宽目标、H2 脉宽目标、电池 mV、电压有效、PWM 开启、半幅目标、周期目标、差动目标、偏置目标、锁定状态。PWM 关闭时前两通道为 0；开关标志为 0/1，默认开启，可用 `stream off` 关闭。此模块只发送状态、不控制执行器。脉宽为软件目标而非舵机位置反馈，参数通道为设置目标而非实际渐进参数，20 Hz 曲线不用于测量精确 PWM 边沿。

VOFA+ 选择当前 USB COM、115200 8N1 与 FireWater，用文本发送并附加换行；退出 ESP-IDF Monitor 后才打开该串口。常规日志与曲线帧共用串口，命令应答在原始接收区核对。`stream off` 或 VOFA+ 断开均不停止 PWM；空载停止使用 BOOT 或 `stop`。本轮不修改 VOFA+ 安装文件或用户配置，也不新增未经验证的软件项目文件。完整通道表和操作见 `MOTION_CONTROL.md`。

2026-10-03：用户确认从后向前看H1为左、H2为右；H2先下再上，双路实际运动同向。历史固定台架保留333Hz、1520µs与±20µs；台架CONTROL组合目标最多1480～1560µs，驱动边界1470～1570µs。当时没有启用原50Hz、666µs、350～450ms飞行参数；本轮正式链按上文继承。摇臂中位已确认，连杆中立姿态、安全端点和负载参数待测定。

电压采集与台架准入分别由 `battery_monitor` 和 `battery_guard` 负责：每 100 ms 读取真实电压，每 1 秒打印常规日志；连续 3 次正常才准入，运行中连续 3 次越界或读取失败才停止。正常样本清零异常计数，采样间隔超过 500 ms 后重新确认。遥测仍报告真实电压与读取状态，不用旧数据掩盖异常。

## 5. 接入顺序与验证

当前按 `PROJECT_WORKFLOW.md` 第4.1节与 `WEB_REMOTE.md` 验证正式网页链：静置就绪→零强度解锁→手动强度/方向→GLIDE与STOP→断线/超时/重连→辅助状态。以下保留前阶段硬件、台架与VOFA+验证顺序，不能用作本轮固件的启动方式。

1. USB 单独供电、舵机断开：烧录现有安全启动固件，确认日志和 GPIO8 启动行为。
2. 加入电池 ADC 与状态灯模块；万用表核对电压、检查灯效，并按 `SCHEMATIC_REVIEW.md` 核实 USB 反灌对电池读数的影响。
3. 在修复或更换主控板后，断开舵机，验证 Wi-Fi 热点、网页加载、电池电压与 IMU 状态显示；发送强度和转向指令，确认只回显不输出 PWM。
4. 验证控制包超时清零、网页停止锁定、Wi-Fi 断开与重连；再设计独立解锁和失联动作。
5. H1/H2 独立及双路空载固定小幅往复已通过，实际同向且用户确认无所列异常，BOOT/RESET 正常；CENTER 中位固件已通过历史构建，摇臂中位已确认。若复测信号，H1-1/GPIO4、H2-1/GPIO5 为信号，地夹只接公共 GND（第三脚），第二脚为电池正极。
6. 历史VOFA+阶段烧录BOTH + CONTROL + 串口固件，断开舵机先核对命令和通道，再连接两只空载舵机，按BOOT验证中位保持、渐进同步、T/P、连续调周期、center/stop及复位默认。该可选流程见 `MOTION_CONTROL.md`，当前正式固件使用网页解锁。
7. 机构到位后再停机断电装配，用 CENTER 核对机构中立姿态、左右对称、预紧与干涉；通过后沿用小幅参数做带载试验，再验证独立安全端点和负载电流。照片不作为精确角度或全行程测量。详细步骤见 `SERVO_BENCH.md`。

## 参考资料

- [ESP32-C3 数据手册](https://documentation.espressif.com/esp32-c3_datasheet_en.html)
- [ESP-IDF v5.5 ESP32-C3 ADC 单次采样](https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32c3/api-reference/peripherals/adc_oneshot.html)
- [ESP-IDF v5.5.1 ESP32-C3 ADC 校准](https://docs.espressif.com/projects/esp-idf/en/v5.5.1/esp32c3/api-reference/peripherals/adc_calibration.html)
- [ESP-IDF ESP32-C3 SoftAP 示例](https://github.com/espressif/esp-idf/blob/master/examples/wifi/getting_started/softAP/main/softap_example_main.c)
- [ESP-IDF v5.5 ESP32-C3 HTTP 服务器](https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32c3/api-reference/protocols/esp_http_server.html)
- [ESP32-C3 启动脚说明](https://docs.espressif.com/projects/esptool/en/latest/esp32c3/advanced-topics/boot-mode-selection.html)
- [VOFA+ 官方 FireWater 数据协议](https://www.vofa.plus/docs/learning/dataengines/firewater/)
