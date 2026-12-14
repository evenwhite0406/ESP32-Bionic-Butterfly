# 软件回归测试

## 当前：圆形摇杆与短时故障宽限

当前正式固件增加两轴圆形摇杆：横轴`steering`、纵轴`pitch_percent`，强度继续独立滑条。手动/辅助俯仰直接使用原CH2算法，没有改机械半幅或PID。IMU连续5次错误或有效姿态超过50ms才撤销授权，控制间隔上限50ms，网页每100ms发送运动心跳、1000ms超时；明确STOP/真实断线/后台立即停，ADC仍连续3次确认。

本次回归继续使用下列正式模块运行器，新增重点为圆形行程/死区/斜向/松手、俯仰字段及非法值、三项归零解锁、停止原因保留/次数、时间戳竞争、1～4次短时IMU读取失败、第五次停止、50ms数据龄边界、漏采积分分段及故障恢复不自动复飞。测试真实C和实际网页JavaScript，硬件I/O仍用替身；实机交互和带翼效果另行验证。

本次实际通过59场景：姿态/PID8、原飞行控制6、最终运行时21、网络/网页24（授权10、WebSocket5、网页JavaScript9）。原轨迹17500步和FlightApp6000步逐步差分继续通过；新增50ms分段积分检查滤波只更新一次，运行时短时漏采及阈值停止、双轴俯仰到真实混控PWM、并发时间戳误超时修复均通过。不把下节首次迁移97场景和旧固件哈希当作此次结果。

此次正式与独立台架ESP-IDF完整构建各847步、退出码0，日志未检出编译错误或警告；正式固件983696字节，台架252048字节，最终哈希和日志见根目录分析文档第10.5节。未烧录硬件；测试替身结果不代替实机交互或姿态补偿方向验证。

## 首次迁移基线：STM32算法与正式网页飞行

当前固件为 `BUTTERFLY_ENABLE_WEB_FLIGHT=y`，台架与VOFA+控制源关闭。使用本机宿主GCC编译真实生产C模块，外围GPIO/PWM/串口/时钟/HTTP/锁使用测试替身，不连接硬件。下列新增56场景已通过：

```powershell
node butterfly/tests/run_imu_flight_algorithms_tests.cjs
node butterfly/tests/run_flight_control_tests.cjs
node butterfly/tests/run_remote_state_tests.cjs
node butterfly/tests/run_flight_runtime_tests.cjs
node butterfly/tests/run_servo_pwm_profile_tests.cjs
```

| 运行器 | 通过数 | 验证内容 |
|---|---|---|
| `run_imu_flight_algorithms_tests.cjs` | 7 | 原PID4000样本、原Imu2500样本、原FlightControl7500样本逐步差分；融合轴向/无效输入及PID/辅助边界 |
| `run_flight_control_tests.cjs` | 6 | 原Butterfly35组×500步=17500步轨迹/双翼脉宽/周期差分；直接提取原FlightApp实际私有控制函数6000步动力/操纵/辅助编排差分；缓启动、连续转向、STOP和门禁 |
| `run_remote_state_tests.cjs` | 16 | 实际remote_state C7项、WebSocket C+cJSON4项、网页实际JavaScript5项；明确解锁、唯一会话/generation、500ms控制超时、STOP/断开/重连不复飞 |
| `run_flight_runtime_tests.cjs` | 16 | 实际runtime+remote+flightcore+attitude；上电/arm、BOOT只停止、电池/IMU门禁、PWM故障锁定、数据龄/节拍、snapshot/commit/等锁间STOP或IMU过期竞态；每次提交核对持有授权锁 |
| `run_servo_pwm_profile_tests.cjs` | 11 | 实际servo_pwm；333Hz台架/50Hz正式的独立范围和微秒/duty转换、初始0输出/初始化互斥、单路/双路、配置/写入/update/stop故障关断与GPIO低电平回退锁定 |

算法运行器可在脚本名后指定GCC路径及STM32工程根；默认 `D:/c++/Dev-Cpp/MinGW64/bin/gcc.exe` 与 `D:/仿生蝴蝶/仿生蝴蝶666/仿生蝴蝶源码`。它们直接编译原C算法进行对比，不以手写近似公式充当期望。原中位对比时明确设置1520µs，以对齐当前用户定位的中位；原默认1500µs及实际Flash未知值的例外见根目录 `STM32_FLIGHT_LOGIC_ANALYSIS.md`。

纯算法差分精确验证的是微秒目标，不代表真实LEDC边沿、机构限位、机身闭环方向或实飞效果。正式模式50Hz，保留台架333Hz；下列历史台架回归继续可运行，但当前不会同时启用其控制源。

本轮还重新执行既有运动12场景、串口/台架/遥测两入口22场景、实际C电池guard7场景；新增56+既有41，合计97场景通过。电池7项本轮通过宿主GCC临时断言入口执行，保留3次连续准入/撤销和1～2次跳变不停止机制。正式完整构建与独立台架兼容构建的结果见根目录分析文档第9节。

## 历史台架：空载运动控制与串口调参

2026-10-04：使用本机已有的宿主 GCC（`D:\c++\Dev-Cpp\MinGW64\bin\gcc.exe`）编译并执行实际生产 C 模块，运动控制 12 个场景、串口与保护 22 个场景全部通过。硬件 GPIO、PWM 和串口 I/O 使用测试替身；结果不代替 VOFA+ 联机及舵机实测。

`motion_console.c/.h`、`vofa_telemetry.c/.h` 已移至 `butterfly/optional/vofa/`（默认不参与固件构建），运行器仍可从该暂存目录编译并执行真实模块，2026-10-05 复核 22 项全部通过。

以下命令均在**仓库根目录**（含 `butterfly/` 的目录）执行：

```powershell
node butterfly/tests/run_servo_motion_tests.cjs
node butterfly/tests/run_motion_console_tests.cjs
```

可在脚本名称后传入宿主 GCC 路径；运动测试也保留通用 Clang/WASM 路径。两个运行器只在临时目录生成测试产物，完成后清理。

- `servo_motion_test.c`：保留原固定曲线、非法整组参数拒绝、保持与幅度斜坡、周期切换相位连续、正负差动和偏置、极端参数限幅、渐进回中位、长延迟、计时回绕与重新启动。
- `motion_console_test.c`：执行真实串口、台架、运动和遥测代码，分别验证 USB 副控制台与主控制台入口；覆盖整数与参数校验、分片 CRLF/退格、超长或非法字符整行丢弃、每次轮询只执行一条命令、短暂无数据与断连、接收失败保留 BOOT、停止锁定以及遥测开关不改变 PWM。

## 电池准入判定回归

`battery_guard_test.c` 只调用 `main/battery_guard.c` 的公开 API，覆盖 7 组场景：

- 启动时连续 3 次确认，7000/8600mV 边界均有效。
- 低电压、高电压、ADC 失败分别中断启动确认。
- 已就绪时各类 1/2 次异常不会停机，正常样本清除异常计数，连续第 3 次撤销准入。
- 混合异常连续计数，恢复需要连续 3 次正常样本，恢复途中异常会重新计数。
- 样本年龄 500ms 有效、501ms 失效，超时后重新确认。
- 启动期间超时会丢弃已累计的确认样本。
- `uint32_t` 时间回绕时的确认、超时与异常计数。

使用现有 Node、带 WebAssembly 后端的 Clang 和 LLD 运行，无第三方依赖：

```powershell
node butterfly/tests/run_battery_guard_tests.cjs 'C:\LLVM\bin\clang.exe'
```

第二个可选参数可指定 LLD 路径。运行器会在临时目录编译实际 C 源码、执行断言，并清理生成文件；失败时报告 C 文件行号。

ESP-IDF 的 `esp-19.1.2_20250312` Clang 只包含 RISC-V/Xtensa 后端，不能执行上述 WebAssembly 回归。该编译器可检查源码：

```powershell
& 'D:\Espressif\tools\esp-clang\esp-19.1.2_20250312\esp-clang\bin\clang.exe' -std=c11 -ffreestanding -Wall -Wextra -Werror -fsyntax-only -I butterfly/main butterfly/main/battery_guard.c butterfly/tests/battery_guard_test.c
```

语法检查不等同于回归场景执行成功。
