# STM32 仿生蝴蝶飞控分析与 ESP32-C3 迁移记录

分析日期：2026-10-04。参考工程：`D:/仿生蝴蝶/仿生蝴蝶666/仿生蝴蝶源码`。

本文件依据当前磁盘上的源码和 Keil 工程文件分析。用户已说明两个版本采用同一套机械结构、同型号舵机，因此机械轨迹和飞行参数优先继承参考工程。源码目录中的 `codex_rebuild_auto_flight_verified.log` 等文件仅包含编译、链接和程序大小，不能单独证明相应版本实际飞行成功。具体哪个参数版本完成过实飞，源码中没有飞行记录可供核对，标记为 **待实机确认**。

## 1. 阅读范围与实际生效的工程

已逐模块检查全部自定义控制代码及其头文件，并核对 `MDK-ARM/TIM_PWMOutput.uvprojx` 的实际编译清单：

| 模块 | 已检查的文件 | 结论 |
|---|---|---|
| 应用 | `Application/FlightApp.c/.h`、`FlightControl.c/.h`、`PID.c/.h` | 解锁、手动/自动切换、缓启动、混控、周期平均、姿态恢复和 PID 都在实际控制链路内 |
| 机构/执行器 | `Hardware/Butterfly.c/.h`、`Servo.c/.h`、`Board/BoardServoPwm.c/.h` | 负余弦轨迹、左右镜像、幅度差动、反向中位偏置、脉宽限幅与 50 Hz PWM |
| 遥控 | `Hardware/Crsf.c/.h` | 420000 波特率、CRC 校验、16 路通道、500 ms 失联判定 |
| IMU | `Hardware/Imu.c/.h`、`LSM6DSO.c/.h` | 六轴 Mahony、低通、陀螺零偏、传感器到机身轴转换 |
| 按键/灯/电池 | `Hardware/Key.c/.h`、`LED.c/.h` | 消抖、长短按、工作模式指示与 ADC 低压迟滞 |
| 参数存储 | `Hardware/SettingsStorage.c/.h` | Flash 保存左右中位、陀螺零偏，支持历史记录版本迁移 |
| 时间基础 | `System/Timebase.c/.h`、`Delay.c/.h` | TIM5 微秒时间戳、SysTick 阻塞延时 |
| 入口与时钟 | `Core/Src/main.c`、`stm32f4xx_it.c`、`system_stm32f4xx.c`，相应 `Core/Inc` 头文件 | main 只调用 FlightApp；串口 ISR 在 Crsf 内；F411 时钟分支对应 100 MHz |
| 工程与说明 | `MDK-ARM/TIM_PWMOutput.uvprojx`、启动汇编、`ARCHITECTURE.md`、构建日志 | 编译目标 STM32F411CEUx，使用 StdPeriph 与 CMSIS；没有另一套隐藏的 HAL 飞行控制器 |

ST 标准外设库和 CMSIS 属于平台实现，核对其工程引用、时钟和寄存器接口用途，不迁移这些库。目录中旧 `.o/.d` 文件及旧构建日志不能替代当前 `.c/.h` 的逻辑。当前实际入口为：

```text
Core/Src/main.c:5
  → FlightApp_Run
  → 读取 CRSF、IMU、按键和电池状态
  → 解锁与模式选择
  → Control_RunArmed / Control_SoftStop / Control_StopImmediate
  → Butterfly_SetAmplitude / SetPeriod / SetTurn / SetPitch
  → Butterfly_Update
  → Servo_SetBothUs
  → BoardServoPwm_Write
  → 左 PB9/TIM4_CH4，右 PB8/TIM4_CH3
```

### 1.1 应当采用实际值的地方

`Butterfly.c:10-16` 自带的默认配置为半幅 250 µs、周期 1000 ms，但 `FlightApp.c:698-714` 在初始化时明确覆盖为 **1500 µs 中位、666 µs 半幅、450 ms 周期、左方向 +1、右方向 −1**。因此 250/1000 不是应用的飞行初值。

若注释与定义不一致，采用实际定义和调用：

| 位置 | 过期注释 | 实际生效值 |
|---|---|---|
| `FlightApp.c:80-82` | 写有 ±1.5°/s | `YAW_RATE_DEADBAND_DPS_X10=30`，实际 ±3.0°/s |
| `FlightApp.c:84-86` | 举例 Kp=0.300 | `YAW_RATE_PID_DEFAULT_KP=50`，实际定点系数 0.050 |
| `FlightApp.c:94-96` | 写有输出符号 −1 | `YAW_STABILIZE_OUTPUT_SIGN=+1` |
| `FlightApp.c:698-701` | 666 一行旁写“启动时不扑翼” | 配置半幅是 666；禁止扑翼依靠 `Butterfly_Enable(0)` 与应用解锁状态 |
| `system_stm32f4xx.c:845-849` | 注释写 APB2 /2、APB1 /4 | 实际寄存器值 APB2 /1、APB1 /2 |

## 2. 左右翼扑翼与 PWM 的物理单位

### 2.1 PWM 时间基准

`BoardServoPwm.c:29-35` 设置 TIM4 预分频 99、周期计数 19999。F411 主时钟为 100 MHz，APB1 为 50 MHz、定时器时钟因分频规则回到 100 MHz，故：

```text
计数频率 = 100 MHz / (99 + 1) = 1 MHz
每个计数 = 1 µs
PWM 周期 = (19999 + 1) µs = 20 ms
PWM 载波频率 = 50 Hz
实际高电平时间 = CCR × 1 µs
```

`BoardServoPwm_Write` 接收的变量本身已经命名为 `pulse_us`，左写 CCR4，右写 CCR3。迁移时保留微秒含义，ESP32 端由 LEDC 驱动将微秒换算成 duty 计数，不复制 PSC、ARR 或 CCR 寄存器值。

50 Hz 是舵机控制脉冲的刷新频率，约 2.2～2.9 Hz 是完整机械扑翼频率，二者不是同一个参数。

正式ESP驱动使用14位LEDC，换算为 `duty=round(pulse_us×50×16384/1000000)`。在理想50Hz时，每duty刻度约1.2207µs，四舍五入的理想量化误差不超过约0.6104µs；原STM每计数1µs。差分测试精确对齐的是**目标微秒脉宽**，不是示波器上的真实脉宽。两路共享定时器、hpoint=0，但通过串行 `ledc_update_duty` 提交，不声称两路更新具有同时锁存的硬件保证。

### 2.2 轨迹、相位与方向

`Butterfly.c:235-243` 使用 16 位周期相位：

```text
phase = (phase + dt_ms × 65536 / period_ms) mod 65536
wave_us = round(−A × cos(2π × phase / 65536))
```

相位回绕时扑翼计数加 1，供自动控制按完整扑翼周期统计姿态。当前实际轨迹是余弦，不是更早注释提到的三角波。初始化相位为 0，余弦从负端开始；第一轮更新会先推进一个 dt。

原程序已解锁但A=0时也推进相位，禁止输出时相位冻结，收油/停止并不重新置相位为0。本轮保留这一规则，因此实际第一次动力摆动的方向会受到解锁后等待时长和此前相位影响，不能把“每次先下再上”当作源码保证。左右始终使用同一相位，保持同向机械拍动。

半个周期从 −A 走到 +A，另半个周期从 +A 返回 −A，两个半周期时长相同。源码没有独立的上拍/下拍频率、不同速比、折线轨迹或翼面主动扭转控制。源码注释把负端称为下端，但装翼后翼尖实际“下拍/上拍”的对应关系为 **待实机确认**。现板空载摇臂的上下同向已由用户验证。

### 2.3 左右混控公式

定义：`C_L/C_R` 为左右中位，`A` 为共同半幅，`T` 为左右幅度差动，`P` 为反向中位偏置，`S` 为仅在零幅度静态模式使用的同向偏移。

`Butterfly.c:244-271` 的实际公式为：

```text
A_L = clamp(A + T, 0, 1000)
A_R = clamp(A − T, 0, 1000)
左基线 = C_L − P
右基线 = C_R + P

A > 0：
  L = clamp(左基线 + wave_us × A_L / A × (+1), 500, 2500)
  R = clamp(右基线 + wave_us × A_R / A × (−1), 500, 2500)

A = 0：
  L = clamp(左基线 + S, 500, 2500)
  R = clamp(右基线 + S, 500, 2500)
```

原程序先把共同 wave 四舍五入为整数，再按左右半幅进行整数除法。`S` 在正常扑翼路径不参与输出。

两个舵机脉宽变化相反，配合机械镜像安装，左右翼在机身坐标中同向拍动。当前 ESP32 接线是 **H1/GPIO4 左侧，H2/GPIO5 右侧**，保留接线，不迁入 STM32 引脚。

## 3. 前进、直线与连续转弯

### 3.1 前进与直线

STM32 没有名为 FORWARD 的单独轨迹，也没有根据速度闭环生成前进指令。解锁且 CH3>500 后，幅度渐升到 666 µs；CH1 居中则左右共同半幅相等，形成基础直飞扑翼。前进运动依靠这套机构和翼面产生的气动力，源码没有速度传感器、前进速度目标或独立推力模型。

FORWARD 与 STRAIGHT 采用同一基础轨迹。自动直飞可以额外加入横滚、俯仰和偏航角速度补偿，区别是辅助控制启用状态，不另造一种扑翼波形。

### 3.2 左转与右转来源

`FlightApp.c:562-565`：

```text
CH1 中心 992，中心死区 ±50
方向量 T = −MapCenteredChannelToUs(CH1, 50, 166)
```

死区外按剩余摇杆行程连续映射，而非只有左右两档。CH1 向正端时 T<0，因此右半幅增加、左半幅减小；向负端时 T>0，因此左半幅增加、右半幅减小。这已是 STM32 原始连续差动算法。

当前网页定义 **steering<0 为左，steering>0 为右**。迁移沿用这一约定：先把百分比还原到原 CRSF 通道量程，再使用相同 ±50 计数死区和整数量化，而非另设差动比例：

```text
steering ≥ 0：CH1 = 992 + steering × (1811−992) / 100
steering < 0：CH1 = 992 + steering × (992−172) / 100

CH1 > 1042：T_pilot = −(CH1−1042) × 166 / (1811−1042)
CH1 < 942： T_pilot = +(942−CH1) × 166 / (942−172)
942 ≤ CH1 ≤ 1042：T_pilot = 0
A_L = 666 + T_pilot
A_R = 666 − T_pilot
```

上式除法按 C 的整数规则截断，保留参考工程死区外剩余杆量映射。网页约 ±6% 以内不产生差动。

| 网页转向 | 原混控差动 | 左右翼基础半幅 | 指令含义 |
|---|---|---|---|
| −100 | +166 µs | 左 832，右 500 µs | 最大左转 |
| −30 | +42 µs | 左 708，右 624 µs | 轻微左转 |
| 0 | 0 | 左右 666 µs | 直线 |
| +30 | −42 µs | 左 624，右 708 µs | 轻微右转 |
| +100 | −166 µs | 左 500，右 832 µs | 最大右转 |

该表是源码差动关系，不把它当作实际飞行转弯半径或角速度。装翼后的实际左/右转方向为 **待实机确认**。

### 3.3 强度原始语义

STM32 CH3 不连续改变稳态共同幅度，超过启动阈值就使用 666 µs；CH3 在 172～1811 全量程线性调整周期 450～350 ms。CH3=500 约对应全量程 20%，只有严格大于 500 才进入动力扑翼。

迁移网页 0～100 强度时继承这一语义：`CH3=172+strength×1639/100`，`period_ms=450−(CH3−172)×100/1639`，除法取整。20% 对应 CH3=499，仍为无动力；21% 对应 CH3=516，进入动力扑翼。60% 对应 CH3=1155、稳态共同半幅666µs、目标周期391ms，不能把它理解为 666×60%=399.6µs。网页仍传高层 `intensity/strength` 和 `steering`，不直接传 GPIO、脉宽或舵机角度。

### 3.4 中位偏置与无动力落叶

手动 CH2 把全量程映射成 P=−55～+55 µs，左右基线反向移动。CH4 中心死区 ±50，满杆 ±55 µs，在缓启动时再乘当前 A/666 后加入 P，避免尚未建立扑翼时突然偏置。它不是改变左右半幅的 CH1 差动。

已解锁但无动力时，原程序使用“落叶”静态混控：CH1/CH2 各映射至 ±350 µs，左静态偏移=(方向−俯仰)/2，右=(方向+俯仰)/2；转换为 S、P 后 A=0 输出。本次 `flight_control` 保留该路径：强度≤20%时幅度渐减，最终进入静态保持，转向与俯仰杆仍可产生静态左右偏移；首次迁移网页未暴露pitch，随后双轴圆形摇杆通过`pitch_percent`接入原CH2；CH4配偏仍置零。**GLIDE 低强度状态仍是已解锁、有 PWM 的状态；STOP 则撤销解锁并关闭 PWM，两者明确区分。**

## 4. IMU、PID 与姿态补偿

### 4.1 IMU 链路

原硬件是 LSM6DSO，不是 MPU6050。`LSM6DSO.c:199-203` 配置加速度计 CTRL1_XL=0x50、陀螺 CTRL2_G=0x5C；`Imu.c:8-17` 使用 ±2 g 对应约 0.061 mg/LSB、±2000°/s 对应 0.070°/s/LSB。

`Imu.c` 处理顺序：

1. 读取完整六轴样本，失败不更新姿态。
2. 从陀螺原始值减去已标定的三轴零偏，再换算 °/s。
3. 六轴一阶低通：`filtered=(7×old+new)/8`。
4. 初次由加速度估计 roll/pitch 并初始化四元数。
5. Mahony 六轴更新：`twoKp=1.0`、`twoKi=0`，加速度模长 0.75～1.25 g 时才参与重力纠正。
6. 四元数归一化、转换 Euler，输出角度为 0.1°、角速度为 0.1°/s。

原机安装使传感器 X/Y 与机身轴互换：输出机身 gyroX=传感器 gyroY、gyroY=传感器 gyroX、gyroZ 不变；输出 roll=内部 Euler pitch、pitch=内部 Euler roll。该映射属于原传感器安装，不属于机械运动参数，不能直接复制到当前 MPU6050。

当前 ESP32 传感器驱动与标定保持 MPU6050，±2g 加速度、±250°/s 陀螺量程，对输出先换成相同物理单位再进入姿态算法。正式采样 DIV4 对应200Hz，与5ms控制一致；不复制 LSM6DSO 的 raw 系数和量程。本轮按此前六面测试得到传感器 X 朝前、Y 朝左、Z 朝上，输出机身角度 `(sensor_roll, −sensor_pitch, sensor_yaw)`，角速度 `(gx, −gy, gz)`，角度和角速度的俯仰符号一起改变。装翼后的实际闭环补偿方向仍为 **待实机确认**。

没有磁力计，绝对航向会漂移；原算法只用 Z 轴角速度抑制偏航，不是磁航向锁定。原 Mahony/低通参数保持不变；新增初始重力可信门禁，以及非有限输入、异常 dt 和无效四元数拒绝，防止无效姿态进入控制器。

### 4.2 手动直飞偏航 PID

`FlightApp.c:390-435` 仅在 IMU 就绪、标定完成、无故障、CH1 位于中心死区时启用。主动打方向会复位并退出该 PID，避免与操纵者争夺方向。

```text
输入：setpoint=0，measurement=gyroZ_dps_x10
输出：yaw_stabilize_us = PID输出 × (+1)
最终差动：T = T_pilot + yaw_stabilize_us
```

实际 Kp=50/1000=0.050，Ki=Kd=0，输出 ±20 µs，积分限幅 ±120 µs，|gyroZ|≤3.0°/s 时直接输出 0 并复位。由于输入为 0.1°/s 计数，物理增益等于 0.5 µs/(°/s)，不能把 0.050 直接配在 °/s 输入上。

通用 `PID.c` 采用 setpoint−measurement 误差、对测量求导以避免目标突变冲击，积分按 dt 秒单位计算，包含积分限幅、输出限幅和饱和时条件积分。默认 Ki/Kd 为零，但迁移仍保留这套 PID 状态规则。

### 4.3 自动姿态控制是角度 P + 角速度 D

`FlightControl.c` 的自动姿态补偿没有额外积分项，也不是直接调用通用 PID 对 roll/pitch 求导。它直接使用 IMU 测得的角速度作为阻尼项：

```text
roll_error = wrap(roll_measurement − roll_target)
pitch_error = wrap(pitch_measurement − pitch_target)
T_attitude = Kp_roll × roll_error + Kd_roll × gyroX
P_attitude = Kp_pitch × pitch_error + Kd_pitch × gyroY
```

误差按 ±180° 包绕；AUTO 状态移除 2°角度死区。增益定义 x100，输入 x10，经乘积 /1000 得到 µs：roll/pitch Kp=2.00 µs/°，rate Kd=0.20 µs/(°/s)，AUTO 偏航 Kp=2.00 µs/(°/s)。

按扑翼周期平均：roll 使用 sin/cos 圆周均值，pitch 和角速度使用算术均值，避开 ±180°附近直接平均的问题。首次完整周期前使用即时样本；恢复状态保留即时 gyroX/Y 反应。

正常自动输出：T/P 总限幅各 ±30 µs；pitch 角度项先限 ±20 µs，再加角速度项；每 5 ms 输出最多改变 1 µs。若 roll/pitch 瞬时角速度超过 ±120°/s，追加超过阈值部分的阻尼项。自动偏航只在飞手没有主动转向、roll 目标≤2°且测量≤5°时参与，先保证 roll 所需输出，再用剩余 ±30 µs 空间容纳偏航。

自动转向仍保留飞手差动：`T_assisted=T_manual+T_attitude`；自动 pitch 是姿态控制输出，不简单叠加全部手动 pitch。手动/自动切换用 0～1000 混合因子在约一个扑翼周期内渐变。

### 4.4 起飞恢复与大俯仰保护

内部状态为 MANUAL、RECOVERY、AUTO：

- 动力从无到有且自动已选中：进入 RECOVERY，目标 roll/pitch 默认 0°。
- 由手动切自动且已有动力：进入 AUTO，初始目标取当前姿态，然后以 roll 30°/s、pitch 20°/s 逐渐回到自动目标，减少突变。
- RECOVERY 输出限幅 roll ±80 µs、pitch ±150 µs，每 5 ms 变化 2 µs。
- 周期平均 roll/pitch 误差均≤5°，连续 2 个完整周期达标，或恢复经过 4 个完整周期，退出 RECOVERY 进入 AUTO。
- 自动目标可调，roll/pitch 默认 0°，目标全局限幅 ±30°；CH2 额外自动 pitch 请求为 ±10°。

大俯仰应急：|pitch_error|≥60° 进入，≤30°退出；输出取误差方向×60 µs加阻尼后再限 ±60 µs，每 5 ms 变化最多 4 µs；最多持续 4 个扑翼周期，随后锁住再次触发，必须误差降至≤30°才解除锁定。这个“4 个周期”是姿态应急限制，不是用户已删除的“运动 10 秒自动停止”。

## 5. STM32 状态机与安全边界

| 状态/条件 | STM32 实际行为 | 源码来源 |
|---|---|---|
| 上电 | 舵机先输出中位，机构禁止扑翼；等待 2 秒后开启接收；未解锁不扑翼 | `FlightApp.c:711-755` |
| 解锁 | CH6>1200 且 arm_lockout=0 | `FlightApp.c:931-943` |
| 自动请求 | CH5≥1300选自动，≤700选手动，中间保持；IMU就绪且已校准无故障才实际自动 | `FlightApp.c:781-791` |
| 正常动力 | CH3>500，幅度缓升至666，周期350～450，输出左右混控 | `FlightApp.c:543-683` |
| 无动力但解锁 | 幅度缓降至0，进入落叶静态操纵 | `FlightApp.c:566-582` |
| 普通上锁 | 幅度每周期减10，差动/pitch每周期向0减4，完成后回中位 | `FlightApp.c:471-511` |
| 失联 | 500ms超时，立即停止扑翼、回中位，arm_lockout=1；重连需先上锁再解锁 | `Crsf.c:8,287-289`、`FlightApp.c:438-468,952-965` |
| 中位微调 | 上锁时短按进入；每50ms改1µs，限制1388～1611；退出保存Flash并要求重新解锁 | `FlightApp.c:853-926` |
| 陀螺校准 | 上锁且非微调、无低压、IMU正常才接受4秒长按，200样本后存三轴偏置 | `Key.c:4-5`、`FlightApp.c:795-843`、`Imu.c:301-350` |

需要明确的源码缺口：

1. 原 `battery_low_voltage_alarm` 实际用于 LED 指示、阻止校准及 Flash 写入，`Control_RunArmed` 和解锁表达式没有用它停止扑翼。
2. 原连续 IMU 读取失败达到 10 次会禁用自动及手动偏航辅助，但仍可能手动扑翼。
3. 原 `Butterfly_Enable(0)` 会回中位，TIM4 PWM 本身持续工作；它不是关闭输出引脚。

本次 ESP32 保留用户已验证的电池采样确认、异常停止、传感器健康门禁和输出禁用，不把这些原工程缺口复制进来。网页 STOP、断开、控制超时必须立即停止并撤销授权；重连不自动恢复。上电不自动输出扑翼，正式网页模式与台架模式互斥。

## 6. 关键参数、单位与来源总表

### 6.1 机械、输入与动力参数

| STM32 参数/位置 | 数值 | 物理意义与处理 |
|---|---|---|
| `SERVO_CENTER_US`，`Servo.h:10` | 1500 µs | 源码默认左右中位；Flash中实际配平值未知 |
| `SERVO_MIN_US / MAX_US`，`Servo.h:9,11` | 500 / 2500 µs | 最终执行器合法脉宽 |
| `SERVO_CENTER_MIN_US / MAX_US`，`Servo.h:14-15` | 1388 / 1611 µs | 左右中位微调范围 |
| `left_dir / right_dir`，`FlightApp.c:702-703` | +1 / −1 | 左右镜像方向 |
| `FLAP_BASE_AMPLITUDE_US`，`FlightApp.c:36` | 666 µs | 正常动力扑翼共同半幅；全脉宽行程1332µs |
| `BUTTERFLY_MAX_AMPLITUDE_US`，`Butterfly.c:5` | 1000 µs | 左右混控半幅最大值 |
| `FLAP_SLOW_PERIOD_MS / FAST_PERIOD_MS`，`FlightApp.c:45,48` | 450 / 350 ms | 完整上下往复周期约2.22 / 2.86Hz |
| `CONTROL_LOOP_DT_MS`，`FlightApp.c:18` | 5 ms | 200Hz名义控制更新节拍 |
| `AMPLITUDE_RAMP_STEP_US`，`FlightApp.c:52` | 10 µs/5ms | 缓启动/缓收油速度2000µs/s |
| 周期平滑，`FlightApp.c:549-557` | `(3×old+target)/4` | 每控制步一阶平滑，保持原相位 |
| `SOFT_STOP_ANGLE_STEP_US`，`FlightApp.c:56` | 4 µs/5ms | 普通上锁时差动和pitch回零 |
| `DIRECTION_MAX_US`，`FlightApp.c:61` | ±166 µs | 飞手左右翼半幅差动上限 |
| `DIRECTION_STICK_DEADBAND`，`FlightApp.c:65` | ±50 CRSF计数 | 方向杆中心死区约6.1%单侧行程 |
| `MANUAL_PITCH_MAX_US`，`FlightApp.c:73` | ±55 µs | 手动左右反向基线偏置 |
| `CH4_CENTER_OFFSET_MAX_US`，`FlightApp.c:39` | ±55 µs | CH4反向基线配偏，再乘当前幅度/666 |
| `CH4_CENTER_OFFSET_STICK_DEADBAND`，`FlightApp.c:41` | ±50计数 | CH4杆中心死区 |
| `Butterfly_SetTurn`，`Butterfly.c:170-181` | ±600 µs | 机构层差动防御限幅，与飞手166不同 |
| `Butterfly_SetPitch`，`Butterfly.c:198-209` | ±200 µs | 机构层pitch偏置限幅 |
| `Butterfly_SetStaticOffset`，`Butterfly.c:184-195` | ±500 µs | 无动力静态同向偏移限幅 |
| `FALLING_LEAF_MAX_US`，`FlightApp.c:106` | ±350 µs | 无动力CH1/CH2静态混控范围 |
| `CRSF_CHANNEL_MIN / CENTER / MAX`，`Crsf.h:6-8` | 172 / 992 / 1811 | 原遥控单位；网页使用百分比，须映射 |
| `THROTTLE_START_CHANNEL`，`FlightApp.c:31` | >500启动 | 约大于20%全油门量程 |
| `ARM_CHANNEL_THRESHOLD`，`FlightApp.c:22` | 1200 | 原解锁通道阈值，网页以显式解锁替代 |
| `AUTO_MODE_ENTER/EXIT_THRESHOLD`，`FlightApp.c:26-27` | 1300 / 700 | 原CH5模式迟滞，网页显式模式替代 |
| `AUTO_BLEND_SCALE`，`FlightApp.c:127,514-525` | 1000 | 自动混合0～1000，步长ceil(1000×5/周期) |
| `TRIM_STEP_US / UPDATE_DIVIDER / DEADBAND`，`FlightApp.c:117-123` | 1µs / 10 / 80 | 50ms改变1µs，原遥控中位配平逻辑 |

### 6.2 姿态辅助参数

| STM32 参数/位置 | 数值 | 对应物理值 |
|---|---|---|
| `YAW_RATE_PID_DEFAULT_KP/KI/KD`，`FlightApp.c:86-89` | 50 / 0 / 0，x1000 | 对0.1°/s计数Kp=0.05，等价物理0.5µs/(°/s) |
| `YAW_STABILIZE_MAX_US`，`FlightApp.c:78` | 20 | 手动偏航输出±20µs |
| `YAW_RATE_DEADBAND_DPS_X10`，`FlightApp.c:82` | 30 | 手动偏航整死区±3°/s |
| `YAW_RATE_PID_INTEGRAL_LIMIT_US`，`FlightApp.c:92` | 120 | 积分状态±120µs；Ki=0时不累积 |
| `YAW_STABILIZE_OUTPUT_SIGN`，`FlightApp.c:96` | +1 | PID输出直接加入差动 |
| roll/pitch angle Kp，`FlightControl.c:33,35` | 200，x100 | 2.0µs/° |
| roll/pitch rate Kd，`FlightControl.c:34,36` | 20，x100 | 0.2µs/(°/s) |
| auto yaw Kp，`FlightControl.c:37` | 200，x100 | 2.0µs/(°/s) |
| fast roll/pitch rate，`FlightControl.c:38-39` | 1200，x10 | ±120°/s以上额外阻尼 |
| launch/auto roll/pitch targets，`FlightControl.c:41-44` | 0 / 0 / 0 / 0 | 起飞和正常自动目标均0° |
| roll/pitch target rate，`FlightControl.c:4-5` | 30000 / 20000，x1000/s | roll30°/s、pitch20°/s |
| `FC_TARGET_LIMIT_DEG_X10`，`FlightControl.c:20` | 300 | 自动角目标限±30° |
| `AUTO_PITCH_TARGET_MAX_DEG_X10`，`FlightApp.c:69` | 100 | 飞手自动pitch请求±10° |
| `AUTO_PITCH_TARGET_STICK_DEADBAND`，`FlightApp.c:71` | 50计数 | 自动pitch杆死区 |
| `FC_ANGLE_DEADBAND_DEG_X10`，`FlightControl.c:7` | 20 | 正常自动角度死区2° |
| `FC_NORMAL_OUTPUT_LIMIT_US`，`FlightControl.c:13` | 30 | 正常自动T/P±30µs |
| `FC_NORMAL_PITCH_ANGLE_LIMIT_US`，`FlightControl.c:14` | 20 | 正常自动pitch角度项±20µs |
| `FC_NORMAL_OUTPUT_STEP_US`，`FlightControl.c:18` | 1µs/5ms | 正常辅助变化速度200µs/s |
| recovery error/stable/max cycles，`FlightControl.c:9-11` | 50 / 2 / 4 | 误差≤5°连续2周期，最多4周期 |
| recovery roll/pitch limits，`FlightControl.c:15-16` | 80 / 150µs | 起飞恢复T/P上限 |
| `FC_RECOVERY_OUTPUT_STEP_US`，`FlightControl.c:19` | 2µs/5ms | 恢复变化速度400µs/s |
| emergency enter/exit，`FlightControl.c:21-22` | 600 / 300 | 大俯仰60°进入、30°退出 |
| emergency cycles/output/step，`FlightControl.c:23-25` | 4 / 60µs / 4µs | 4周期、±60µs、800µs/s |
| `FC_YAW_RATE_DEADBAND_DPS_X10`，`FlightControl.c:27` | 15 | 自动偏航移除1.5°/s死区 |
| auto yaw enable target/roll，`FlightControl.c:28-29` | 20 / 50 | roll目标≤2°、测量≤5°时才增稳 |

### 6.3 传感器与外围参数

| STM32 参数/位置 | 数值 | ESP32 迁移边界 |
|---|---|---|
| IMU filter old/total，`Imu.c:12-13` | 7 / 8 | 算法权重继承，传感器驱动不复制 |
| Mahony twoKp/twoKi，`Imu.c:14-15` | 1.0 / 0 | 继承六轴算法，不承诺绝对航向 |
| accel correction range，`Imu.c:16-17` | 12288 / 20480 raw | 换算为0.75～1.25g后适配MPU量程 |
| gyro calibration samples/delta，`Imu.c:6-7` | 200 / 75raw | 200样本概念可用；75raw乘LSM灵敏度=5.25°/s，不能照搬到MPU原始计数 |
| IMU dt min/max，`Imu.c:18-19` | 1000 / 20000µs | 算法有效时间步范围 |
| `IMU_READ_FAIL_LIMIT`，`FlightApp.c:101` | 10次 | 原退出增稳；ESP保留现有故障停止 |
| CRSF timeout，`Crsf.c:8` | 500ms | 网页采用现有WebSocket控制超时，不迁串口中断 |
| battery low enter/exit，`LED.c:4-5` | 1448 / 1489 raw | 原板ADC与分压专属，ESP沿用其已验证mV检测 |
| battery sampling，`LED.c:6` | 20ms | 原板采样周期，ESP沿用现有采样和连续异常确认 |
| key debounce/long，`Key.c:4-5` | 30ms / 4000ms | 参考按键策略；当前BOOT台架行为不改为Flash微调 |
| board manual/auto blink，`LED.c:10-14` | 150ms亮/灭，暂停1000ms；3/2次 | 原RGB灯专属；ESP保留现有LED并增加正式状态映射 |
| settings flash，`SettingsStorage.c:5-10` | 0x0807F000，版本3 | 不迁Flash地址；实际保存的中位和零偏待实机确认 |

## 7. ESP32 迁移实现与参数对应

已完成的纯算法模块按原工程逻辑分拆，底层继续使用现有 ESP-IDF 驱动。调用方向如下：

```text
现有 SoftAP + HTTP网页 + WebSocket
  → remote_state（高层指令、会话所有权、解锁与失联）
  → flight_runtime（物理门禁、BOOT急停、IMU单位/数据龄、最终授权核对）
  → flight_control（动力缓启动、原通道语义、姿态辅助编排）
  → wing_motion（同相位负余弦、周期计数）
  → flight_mixer（共同幅度、差动、中位偏置、位置限幅）
  → servo_pwm（唯一主循环提交点，LEDC微秒转换）
  → H1左 / H2右
```

台架试验保留原功能，但与正式飞行模式通过配置互斥；本阶段关闭 VOFA+ 串口调参控制源，避免两套命令同时写舵机。

| STM32 模块 | ESP32 模块 | 本轮移植边界 |
|---|---|---|
| `FlightApp` 平台编排与保护 | `flight_runtime.c/.h` | 主循环调用，MPU单位/姿态供给、50ms有限时效门禁、BOOT停止、授权核对与唯一正式PWM提交；不复制STM外围 |
| `FlightApp` 动力与混控编排 | `flight_control.c/.h` | 原通道语义、缓升/缓收幅、周期平滑、落叶、手动偏航、自动混合；安全授权由现有网络状态层提供 |
| `FlightControl` | `flight_stabilizer.c/.h` | MANUAL/RECOVERY/AUTO、周期平均、角度P+角速度D、偏航剩余幅度分配、大俯仰应急 |
| `PID` | `flight_pid.c/.h` | x1000定点增益、测量导数、积分/输出限幅和条件积分 |
| `Butterfly` 相位更新 | `wing_motion.c/.h` | uint16相位、负余弦整数wave、完整周期计数；不接触GPIO |
| `Butterfly` 输出混合 | `flight_mixer.c/.h` | 左右幅度差动、镜像、反向中位偏置、零幅静态偏移、500～2500µs最终限幅 |
| `Imu` 算法 | `imu_attitude.c/.h` | Mahony六轴、7/8低通、可信加速度纠正；输入物理单位、当前PCB机身轴映射 |
| `LSM6DSO` 驱动 | 现有 `imu_mpu6050.c/.h` | 继续MPU6050/I2C/WHO_AM_I/零偏验证，保留±2g和±250°/s；正式采样调整至200Hz |
| `Servo` 与 `BoardServoPwm` | 现有 `servo_pwm.c/.h` | LEDC微秒转换；按编译模式选正式/台架范围，保留输出错误处理 |
| `Crsf` 的高层遥控作用 | 现有 `remote_state`、`web_server`、`web/index.html` | 保留SoftAP/HTTP/WebSocket，显式解锁、强度/转向/俯仰/自动请求、遥测，不引入CRSF串口驱动 |
| `LED` 与低压检测 | 现有 `status_led`、`battery_monitor`、`battery_guard` | 已验证的2S分压、校准、连续异常计数及状态灯继续使用 |

### 7.1 集中参数对应关系

机械与控制参数集中在 `butterfly/main/flight_params.h`，IMU融合权重在 `imu_attitude.h`。下列数值与第6节来源对应：

| STM32 参数 | 物理意义 | ESP32 对应参数/模块 | 继承或转换 |
|---|---|---|---|
| TIM4 1MHz、ARR19999 | 50Hz、脉宽单位µs | `FLIGHT_SERVO_PWM_HZ=50`，`servo_pwm` | 将微秒换LEDC duty；不迁寄存器值 |
| `SERVO_MIN_US / MAX_US` | 总脉宽限制 | `FLIGHT_SERVO_MIN_US/MAX_US=500/2500` | 直接继承正式范围 |
| 默认1500、实际Flash未知 | 左右机械中位 | `FLIGHT_LEFT_CENTER_US/RIGHT_CENTER_US=1520/1520` | 保留当前已装摇臂定位；有明确现板依据 |
| `SERVO_CENTER_MIN_US/MAX_US` | 微调边界 | `FLIGHT_SERVO_CENTER_MIN_US/MAX_US=1388/1611` | 直接继承边界，未增加在线中位写入功能 |
| `left_dir/right_dir`，pitch符号 | 左右镜像及反向基线 | `FLIGHT_LEFT/RIGHT_DIRECTION=+1/−1`，`FLIGHT_LEFT/RIGHT_PITCH_SIGN=−1/+1` | 直接继承，当前GPIO4左/GPIO5右 |
| `FLAP_BASE_AMPLITUDE_US` | 正常共同半幅 | `FLIGHT_BASE_AMPLITUDE_US=666` | 直接继承 |
| `BUTTERFLY_MAX_AMPLITUDE_US` | 半幅限幅 | `FLIGHT_MAX_AMPLITUDE_US=1000` | 直接继承 |
| `FLAP_SLOW/FAST_PERIOD_MS` | 完整机械周期 | `FLIGHT_SLOW/FAST_PERIOD_MS=450/350` | 直接继承；网页百分比先转原CH3 |
| `Butterfly_SetPeriod` 最低100 | 最小允许周期 | `FLIGHT_MIN_PERIOD_MS=100` | 直接继承防御边界；正式输入仍350～450 |
| `CONTROL_LOOP_DT_MS` | 控制周期 | `FLIGHT_CONTROL_DT_MS=5` | 名义节拍继承；FreeRTOS 1000Hz tick |
| `AMPLITUDE_RAMP_STEP_US` | 缓启动与低强度收幅 | `FLIGHT_AMPLITUDE_RAMP_STEP_US=10` | 直接继承每5ms变化10µs |
| `(3×old+target)/4` | 周期平滑 | `flight_control` 相同整数IIR | 直接继承 |
| `DIRECTION_MAX_US / DEAD_BAND` | 左右转连续半幅差 | `FLIGHT_DIRECTION_MAX_US=166`、`FLIGHT_DIRECTION_STICK_DEADBAND=50` | 百分比先转原通道，再同死区映射并取负 |
| `MANUAL_PITCH_MAX_US` | 手动反向偏置 | `FLIGHT_MANUAL_PITCH_MAX_US=55` | 直接继承；圆形摇杆纵轴请求先转原CH2，再按原范围映射 |
| `CH4_CENTER_OFFSET_MAX_US/DEADBAND` | 幅度联动的反向配偏 | `FLIGHT_CENTER_OFFSET_MAX_US=55`、`FLIGHT_CENTER_OFFSET_STICK_DEADBAND=50` | 直接继承并乘当前幅度/666 |
| `FALLING_LEAF_MAX_US` | 低强度静态混控 | `FLIGHT_FALLING_LEAF_MAX_US=350` | 直接继承原S/P推导 |
| 原Turn/Pitch/Static限幅 | 机构层保护 | `FLIGHT_TURN_LIMIT_US/PITCH_LIMIT_US/STATIC_OFFSET_LIMIT_US=600/200/500` | 直接继承 |
| 原通道172/992/1811、CH3>500 | 输入量程与动力门槛 | `FLIGHT_CRSF_MIN/CENTER/MAX`、`FLIGHT_THROTTLE_START_CHANNEL` | 网页0～100、−100～100先转换；CRSF硬件不迁 |
| `AUTO_BLEND_SCALE` | 辅助渐变 | `FLIGHT_AUTO_BLEND_SCALE=1000` | 同步长ceil(1000×5/周期) |
| `AUTO_PITCH_TARGET_*` | 自动俯仰操纵目标 | `FLIGHT_AUTO_PITCH_TARGET_MAX_DEG_X10=100`、`FLIGHT_AUTO_PITCH_STICK_DEADBAND=50` | 直接继承，单位0.1° |
| 原手动偏航7项常量 | PID增益、输出、积分、死区、方向 | `YAW_*` 常量，`flight_pid` | 50/0/0、±20、±120、30、+1均同原定义 |
| 原 `FC_*` 及角度/角速度增益 | 自动P/D、目标斜坡、限幅、应急、周期条件 | `FC_*` 常量，`flight_stabilizer` | 第6.2节全部数值直接继承，保留x10/x100/x1000单位 |
| 原IMU7/8、twoKp1、twoKi0 | 低通与重力反馈 | `IMU_ATTITUDE_FILTER_*`、`IMU_ATTITUDE_MAHONY_*` | 直接继承融合权重 |
| 原accel raw12288～20480 | 可信重力范围 | `IMU_ATTITUDE_ACCEL_MIN/MAX_G=0.75/1.25` | 转成g，适配MPU灵敏度 |
| 原dt1000～20000µs | 原有效积分dt范围 | `IMU_ATTITUDE_MIN/MAX_DT_S=0.001/0.050`，积分分段上限0.020s | 初次迁移直接转单位；后续给漏采50ms有限宽限，每个积分分段不超过原20ms，正常5ms路径保真 |
| LSM gyro0.070°/s/LSB | 原传感器raw比例 | MPU减原始零偏后按131LSB/(°/s)转物理量 | 必须换硬件系数；控制器仍收0.1°/s |
| 原LSM X/Y交换 | 旧PCB安装坐标 | 当前MPU `(roll,−pitch,yaw)`、`(gx,−gy,gz)` | 当前六面结果适配；闭环极性待实机确认 |
| CRSF500ms失联 | 撤销运动授权 | `FLIGHT_REMOTE_TIMEOUT_MS=1000`及generation | 首次继承500ms；后续适配手机100ms运动心跳，容许1000ms短时延迟；真实断线和STOP仍立即撤销 |

### 7.2 直接继承的物理量

666µs共同半幅、350～450ms周期、±166µs飞手差动、±55µs手动/配偏、+1/−1镜像方向、负余弦对称轨迹、10µs/5ms缓启动、原姿态辅助增益/限幅/恢复状态机，均有明确源码来源，优先按这些初值实现。

### 7.3 必须适配而非复制的内容

1. 当前ESP板左右中位已在1520µs台架输出下装好摇臂并由用户确认；原STM代码默认1500，但原机Flash配平未知。现板中位保留其已确认值，不能只因同结构而将已装好的摇臂改偏20µs。
2. 当前ESP旧台架驱动只允许1470～1570µs、333Hz；正式飞行单独继承STM的500～2500µs、50Hz物理范围，台架限幅仍独立保留。互斥编译配置确保两种范围和控制源不混用。
3. MPU6050单位、量程、I2C驱动、轴映射和零偏都按当前PCB处理；LSM6DSO的0.070°/s/LSB、原X/Y交换不复制。
4. STM32名义5ms实际周期是计算时间加阻塞Delay；ESP以自身单调时间和任务节拍运行，输出保护不依赖假定时间。
5. STOP和失联由ESP现有网络状态和安全策略执行，撤销解锁并关闭PWM，不沿用STM持续中位PWM。
6. 原ADC raw阈值与Flash地址不迁，继续现有2S电池mV校验、连续异常确认和现有GPIO。
7. 首次迁移网页将CH2/CH4置0；后续圆形摇杆纵轴接入原CH2，范围和模式语义不变；CH4仍保持0。不根据示意图增加前后倒飞、自动降落或高度控制。
8. STM32原校准静止判定75raw属于±2000°/s LSM；MPU仍使用当前已验证的静止标定与零偏机制，不把75直接当作MPU计数阈值。

### 7.4 正式控制与保护约束

- 编译模式：`BUTTERFLY_ENABLE_WEB_FLIGHT` 与 `BUTTERFLY_ENABLE_SERVO_BENCH` 互斥；串口控制仅依赖台架模式，本轮正式网页模式中不启用。原 Wi-Fi SoftAP 与 WebSocket 结构继续使用，未增加蓝牙或另一套网络架构。
- 上电未解锁：控制状态为 DISARMED，PWM 关闭；收到普通 control 包不会自动解锁。显式 arm 包要求强度0、转向0、俯仰0、物理条件已就绪。
- 解锁仅授予一个 WebSocket 控制会话。会话所有者、授权 generation 和高层控制范围都必须匹配，过期授权包不能恢复运动。
- STOP 优先：撤销解锁、清强度/转向/俯仰、递增 generation，主循环立即停输出；不会执行原普通上锁的渐降幅度。收油进入 GLIDE 时仍使用原渐降幅度，二者分开。
- 控制会话真实断开、SoftAP失联或控制包超过1000ms未刷新时撤销授权。网页以100ms发送运动心跳，遥测/status不续授权；重新连接必须重新解锁，不能续用上一次控制包。
- PWM提交前再次核对generation及STOP状态，在状态互斥锁下提交，避免主循环早先拿到的授权快照在STOP之后继续启动PWM；等锁之后再次核对姿态数据龄和BOOT状态，失败则撤销授权。网络回调不直接驱动舵机。
- 电池沿用当前 `battery_guard`：7000～8600mV、3次连续读数确认、样本最长500ms有效；一两次异常不终止已合格运行，连续3次异常或数据失效则停止并要求重新解锁。这是本轮沿用的现板初值，后续负载欠压阈值为 **待实机确认**。
- 未完成静止零偏标定、姿态无效、连续第5次IMU读取失败、姿态样本超过50ms或控制间隔超过50ms时停止；偶发读取失败但数据仍新鲜时保留最近有效姿态和已完成标定，成功读数清异常计数。最终PWM提交仍再次检查姿态数据龄；条件恢复不自动重新解锁。MPU ±250°/s量程下快速运动的饱和情况为 **待实机确认**。
- 最终左右位置由 `flight_mixer` 限至500～2500µs，左右半幅限至0～1000µs；`servo_pwm`再次检查正式范围并处理硬件写入错误。正式模式仅由主循环这一最终提交路径调用PWM执行器。

网页遥测继续包含电压、ADC有效性/数据龄、IMU健康/标定和连接状态，并新增实际飞行状态、运行模式和故障原因：

| 状态字段 | 实际含义 |
|---|---|
| `generation`、`is_controller` | 当前授权代际与当前网页是否拥有控制权 |
| `control_armed` | 网络状态层已经授予解锁，不等于舵机已经扑翼 |
| `actuation_enabled`、`flight_ready` | 正式执行器编译开关、当前物理门禁是否满足 |
| `flight_armed/active` | 实际控制器已解锁/当前幅度是否非零 |
| `flight_state` | DISARMED、ARMED_IDLE、FLYING、RECOVERY、AUTO |
| `flight_mode` | STOP、GLIDE、STRAIGHT、TURN_LEFT、TURN_RIGHT；FORWARD与STRAIGHT共用算法 |
| `flight_fault` | 电池、IMU、输出等实际故障信息 |

控制包仍是高层 `intensity:0～100`、`steering:−100～100`、`pitch_percent:−100～100`、`auto_mode`，并附带授权generation；页面不传脉宽、角度、GPIO或任意硬件配置。遥测轮询/status包不会刷新控制授权的1000ms计时。

## 8. 待实机确认与后续验证

以下无法从源码推定为已完成：

- 哪个STM32源码版本/参数完成实际飞行，以及原板Flash存储的左右中位值。
- 当前MPU6050六面读数已用于机身轴映射；动态旋转的角速度符号和装翼后的姿态修正极性，尤其右转偏航符号。
- 装翼后负余弦两半周期与实际上拍/下拍的关系、满幅是否碰机构限位。
- 同型号舵机在现板电池电压、50Hz载波、666µs半幅、350ms周期下的实际跟随、真实脉宽/两路同步、峰值电流与温升。
- ±166µs差动在现机械安装下的真实左/右转方向；是否需要只改集中方向符号。
- 起飞恢复/大俯仰补偿是否使实际姿态向目标回归。
- 双翼材质、装配、整机重心变化对实飞效果的影响。

这些项目均为 **待实机确认**。迁移源码与测试可以证明控制路径、单位、范围和失效停止行为；不能替代装翼后的飞行验证。

## 9. 首次迁移基线的编译与测试记录

本节97场景和固件大小/哈希属于首次完整迁移的已完成记录。用户随后报告功能测试通过；第10节的摇杆与宽限调整需独立重编译、回归及实机验证，不能把本节旧固件哈希视为调整后的交付固件。

### 9.1 纯算法差分验证

测试入口：`butterfly/tests/run_imu_flight_algorithms_tests.cjs`，使用宿主 GCC 编译真正的 `flight_pid.c`、`imu_attitude.c`、`flight_stabilizer.c`，并把原 STM32 的 `PID.c`、`Imu.c`、`FlightControl.c` 编译进临时对比程序。原传感器读取使用固定样本桩，算法使用原源码。正常输入下的单位和安装坐标转换先对齐，然后比较输出，不用重新写一份算法当作测试期望。

复现：

```powershell
node butterfly/tests/run_imu_flight_algorithms_tests.cjs
```

默认 GCC 路径为 `D:/c++/Dev-Cpp/MinGW64/bin/gcc.exe`，原工程路径为本文开头的STM32目录，也可通过命令行参数指定。

本轮7个场景通过，包含以下连续输入差分：

| 测试 | 样本数 | 对比对象 |
|---|---|---|
| PID原逻辑一致性 | 4000 | 原STM32 `PID.c` 的定点增益、积分及输出 |
| 姿态融合原逻辑一致性 | 2500 | 原STM32 `Imu.c` 的低通/Mahony，物理单位和机身坐标对齐 |
| 自动补偿原逻辑一致性 | 7500 | 原STM32 `FlightControl.c` 的状态、周期平均、恢复、目标斜坡、补偿和应急输出 |

额外覆盖当前MPU六面方向、无效输入拒绝、PID保护和控制器边界场景。数学输出一致仅证明移植保真，不代表姿态补偿机械极性已实飞验证。

### 9.2 完整链路、网络安全与ESP32构建

完整飞行逻辑测试入口：`butterfly/tests/run_flight_control_tests.cjs`，编译实际ESP算法，并直接编译原 `Butterfly.c` 以及从原 `FlightApp.c` 提取的真实 `Control_RunArmed/Control_StopImmediate` 函数，使用接口桩代替平台外围。没有手写另一份相似混控公式作为期望。

```powershell
node butterfly/tests/run_flight_control_tests.cjs
node butterfly/tests/run_remote_state_tests.cjs
node butterfly/tests/run_flight_runtime_tests.cjs
node butterfly/tests/run_servo_pwm_profile_tests.cjs
```

| 测试范围 | 本轮结果 |
|---|---|
| wing_motion/flight_mixer与原Butterfly轨迹 | 35组参数×500步，共17500步；wave、左右脉宽、周期计数逐步完全一致 |
| flight_control与原FlightApp编排 | 6000步跨强度、转向、CH2、CH4、自动模式、授权/条件撤销与generation；幅度、周期、差动、偏置、手动PID、双翼脉宽、周期计数完全一致 |
| 完整运动控制断言 | 6场景通过，覆盖原缓启动/收幅、连续转向、手动PID与飞手方向避免冲突、STOP、自动模式切换和门禁 |
| 网络状态真实C | 7场景通过，覆盖上电未解锁、arm条件/唯一会话、STOP/代际、控制超时、关闭/断开及重连授权 |
| WebSocket真实C+cJSON | 4场景通过，覆盖高层包解析、格式/数值/类型边界、STOP优先与会话身份 |
| 现网页实际JavaScript | 5场景通过，覆盖显示/控制包、明确解锁、断开/重连及后台停止，不自动恢复飞行 |
| 最终运行时真实C集成 | 16场景通过，编译runtime+remote+flightcore+attitude；每次PWM成对提交断言授权锁，覆盖BOOT、电池/姿态/节拍门禁、驱动故障及快照/提交/等锁竞态 |
| PWM驱动真实C | 11场景通过，编译servo_pwm；333Hz/50Hz配置、独立限幅/duty、初始0输出、初始化互斥、单/双路、配置/写入/update/stop错误关断与GPIO低电平回退锁定 |

加上第9.1节的7场景，本轮新增算法、网络、最终运行时和PWM驱动测试合计56场景。运行时测试还覆盖旧授权撤销后新generation拒绝旧目标、提交或等锁期间IMU过期必须撤销解锁，以及PWM更新/停止错误锁定。驱动检查使用严格 `-Wall -Wextra -Werror`，理想50Hz时1520µs→duty1245、500µs→410、2500µs→2048；这些是模拟驱动调用检查，不是示波器测量。对比测试将原中位设置为1520µs，以隔离本文已说明的现板中位例外；没有将原1500µs默认与现板人工定位1520µs差异藏入误差容限。

既有功能回归本轮重新执行：`servo_motion`12场景、两种串口入口的台架/运动/遥测组合22场景、电池`battery_guard`7场景均通过。电池测试使用实际C与宿主GCC临时断言入口，覆盖3次连续准入/撤销、1～2次跳变继续运行、采样过期、恢复确认和时间回绕。因此新增56+既有41，**本轮总计97场景通过**；不能把数学/替身测试计作真实烧录或飞行试验。

### 9.3 完整ESP-IDF构建

正式D盘工程已使用ESP-IDF v5.5.5完成841步完整构建、退出码0；最终运行时竞态修复后又完成9步增量重编译，退出码0，并检查新故障字符串确实包含在最终固件中。最后把已解锁但幅度为0的网页徽标改成“位置保持”，避免把GLIDE仍有PWM误显示为已关闭；重新嵌入网页后完成10步最终构建，退出码0。正式日志未检出编译错误或编译警告。

在已初始化ESP-IDF v5.5.5的终端可从正式工程执行：

```powershell
idf.py -C D:/ESP32code/ESP32-fly-codex/butterfly build
```

| 最终结果 | 正式网页飞行 | 独立历史台架兼容构建 |
|---|---|---|
| 目标/SDK | ESP32-C3 / ESP-IDF v5.5.5 | ESP32-C3 / ESP-IDF v5.5.5 |
| 模式 | WEB_FLIGHT=y，BENCH/串口未启用 | BOTH + CONTROL + 串口台架，WEB_FLIGHT未启用 |
| 控制tick/网络 | FreeRTOS1000Hz，WebSocket支持启用 | 使用独立台架配置，不修改用户正式sdkconfig |
| 构建结果 | 完整841步、运行时修复9步、最终网页10步；均退出0 | 完整858步，退出0 |
| 最终butterfly.bin | `0xeab80` = 961408字节 | `0x3d7a0` = 251808字节 |
| 1MB应用分区剩余 | `0x15480` = 87168字节，约8% | `0xc2860` = 796768字节，约76% |
| 构建输出目录 | `butterfly/build` | `butterfly/build/bench-regression` |
| 配置文件 | 用户正式 `butterfly/sdkconfig` | `butterfly/build/bench-sdkconfig` |
| 日志 | `butterfly/flight-build.log`、`butterfly/flight-build-final.log` | `butterfly/bench-build.log` |

上表日志位于实际D盘工程 `D:/ESP32code/ESP32-fly-codex`。正式固件最终SHA256：

```text
4DB1A0A4282029A1030D3E071066D97B90546442393BF0917EE45730D0C1D78E
```

独立台架构建证明保留分支可完整编译，未将台架控制源重新打开到正式sdkconfig。没有进行本轮烧录或真实飞行试验，固件更新后仍按 `PROJECT_WORKFLOW.md` 第4.1节完成实物验证。

## 10. 圆形摇杆、模式说明与有限宽限调整

2026-10-04，用户反馈首次迁移固件功能测试均正常，要求圆形摇杆接入飞行控制，并报告偶发停止锁定。本次仍沿用STM32机械参数、PID、轨迹、状态机和现有SoftAP/WebSocket架构；此次变更属于交互与故障确认路径的适配，不重设计飞行算法。没有触发时的现场诊断记录，无法确认用户遇到的每次停止具体原因。

### 10.1 双轴圆形摇杆接入原CH1/CH2

强度滑条独立保留，摇杆采用横向转向、纵向俯仰、松手回中的操作方式，可同时斜向输入：

| 输入 | 方向及范围 | 原STM32逻辑/当前模块 |
|---|---|---|
| `intensity` | 0～100，独立滑条 | 原CH3量程172～1811，动力门槛>500，共同半幅666µs，周期450～350ms |
| `steering` | −100左、+100右 | 原CH1连续差动，死区50raw、飞手T±166µs |
| `pitch_percent` | −100前推、+100后拉 | 原CH2：手动MapRange至P±55µs；AUTO按原死区50raw映射目标±10° |
| 摇杆释放 | 两轴归0，强度保持 | 已有动力继续直飞，不触发STOP或自动收油 |

原手动P在混控中改变左右基线：左`C_L−P`、右`C_R+P`，不替换扑翼余弦或直接发送PWM。满前推为P=−55µs，对应左+55/右−55；满后拉反向。原CH4配偏仍为0。低强度时仍按原落叶静态CH1/CH2混控，不做高度/速度控制。前后摇杆对应的实际装翼机身响应仍为**待实机确认**。

旧网页包缺省`pitch_percent=0`保持兼容；新网页arm要求三项输入均为0。STOP、断线及授权撤销清三项输入，页面重连不能恢复旧杆量。

### 10.2 手动与姿态辅助的准确区别

- 手动：原飞手差动和原CH2俯仰偏置直接进入混控；转向居中仍保留原手动偏航角速度PID，输出限±20µs。因此“手动”不是完全不使用IMU。
- 姿态辅助：保留飞手转向差动，叠加原侧倾/偏航补偿；AUTO俯仰用CH2请求的目标角度和角速度生成P，默认目标0°。原侧倾目标仍为0°，不是摇杆横轴直接指定侧倾角。姿态P/D、限幅和目标斜坡未修改。
- 动力在辅助已选中时启动，先进入原RECOVERY，目标roll/pitch均0°；满足原恢复退出条件后AUTO才跟随±10°俯仰请求。已有动力从手动切辅助则从当下姿态渐变进入AUTO，降低切换突变。
- 低强度GLIDE，两种选择都进入原落叶静态操纵，不继续自动姿态闭环。STOP与GLIDE继续区分。
- 六轴IMU没有绝对磁航向；页面没有高度、位置或速度反馈。姿态辅助不等于悬停、定高、自动起降或绝对航向锁定，闭环机械补偿极性和带翼效果仍需实机验证。

### 10.3 有限宽限与停止诊断

| 检查 | 首次迁移 | 本次调整 |
|---|---|---|
| IMU读取失败 | 单次失败清零偏、姿态失效并停机 | 最近有效姿态不超过50ms且连续错误少于5次时保留已完成标定；成功读数清错误计数；持续错误/过期仍撤销授权 |
| 姿态龄/控制间隔 | 20ms | 50ms；最终提交及等锁后仍复核，不用过期姿态继续输出 |
| Mahony有效dt | 1～20ms | 1～50ms，内部每段≤20ms；正常5ms仍走原路径 |
| 手机运动心跳/超时 | 原500ms超时 | 100ms发送运动心跳、1000ms无有效运动包停止；遥测/status不续授权 |
| 网络时钟竞争 | 授权检查使用调用方时间 | 等锁时另一任务可能已经写入更新时戳；有符号毫秒差把较旧检查时间视为0龄，并保持命令时间单调，避免无符号下溢造成误超时 |
| 控制任务调度 | 默认主任务优先级 | 正式控制主任务提升至优先级6，高于默认HTTP任务5、低于Wi-Fi/lwIP系统任务；仍保留50ms调度过期停止 |
| ADC跳变 | 3次异常确认、样本500ms时效 | 保持不变，避免放宽真实持续低压/高压 |
| STOP/BOOT/真实断线/后台/PWM错误 | 立即停止 | 保持立即停止；PWM错误仍须复位 |
| 故障诊断 | 当前fault | 增加`last_stop_reason`、`stop_count`；同一已锁定事件不重复计数、保留首个触发原因，恢复就绪后仍可查看 |

宽限只是容忍短时漏采与手机调度延迟，不允许故障后自动复飞。确认故障撤销代际授权，条件恢复后仍须强度/两轴归零并明确重新解锁。此次实际停止原因需记录新页面字段，不依据代码推断替代实机证据。

### 10.4 本次软件回归

本次实际运行59个场景全部通过：

| 运行器 | 实际通过 | 本次重点 |
|---|---|---|
| `run_imu_flight_algorithms_tests.cjs` | 8 | 原姿态/PID/辅助差分及50ms分段积分，滤波只更新一次 |
| `run_flight_control_tests.cjs` | 6 | 原Butterfly17500步、FlightApp6000步逐步差分继续通过，CH2原俯仰和模式逻辑保真 |
| `run_flight_runtime_tests.cjs` | 21 | 1～4次漏采继续、第5次停机、50ms时效、30ms延迟保留姿态、双轴俯仰到PWM、原STOP/授权竞态和驱动故障 |
| `run_remote_state_tests.cjs` | 24 | 真实授权10、WebSocket5、实际网页JavaScript9；并发时间戳、三项归零解锁、双轴/死区/斜向/回中、心跳、停止原因与重连安全 |

硬件GPIO/PWM/网络/时钟外围使用替身，未把软件回归算作真实机身姿态、带翼负载或飞行效果验证。原PWM驱动11场景仍属于第9节首次迁移基线；本次59场景没有重复累计旧基线数字。

### 10.5 本次完整ESP-IDF构建

本次在实际D盘工程使用ESP-IDF v5.5.5、目标ESP32-C3，分别完成正式固件和独立历史台架完整构建，均847步、退出码0；两份日志检索`warning:`、`error:`、`FAILED:`均无匹配。正式配置仍为`WEB_FLIGHT=y`，`SERVO_BENCH`未启用，没有重新打开VOFA+控制源。

| 本次最终结果 | 正式网页飞行 | 独立历史台架兼容构建 |
|---|---|---|
| 输出目录 | `butterfly/build` | `butterfly/build/bench-regression` |
| 固件大小 | 983696字节，`0xf0290` | 252048字节，`0x3d890` |
| 1MB应用分区剩余 | 64880字节，`0xfd70`，约6% | 796528字节，`0xc2770`，约76% |
| 构建日志 | `butterfly/joystick-build.log` | `butterfly/joystick-bench-build.log` |

以上均位于`D:/ESP32code/ESP32-fly-codex`。本次正式固件SHA256：

```text
B4BB3EFA1FA4856E0BF19B9356FA3010A9DE6A903EBC7A2EFD5521E22FE2BEE4
```

本次独立台架固件SHA256：

```text
6FCE46095E3C7A49BC630BF02E77DE9A2AF631C499045195A019A63B9ACBFECB
```

独立台架构建不修改用户正式模式，不产生第二个运行中的PWM控制源。本次没有烧录硬件；按`PROJECT_WORKFLOW.md`第4.1节重新验证双轴摇杆、松手回中、停止原因记录与失联保护，装翼后再核对机械补偿极性。
