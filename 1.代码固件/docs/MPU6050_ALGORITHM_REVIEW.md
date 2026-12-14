# MPU6050 通信诊断与姿态算法选型

## 当前诊断

首次烧录日志显示 I²C 事务返回 `ESP_ERR_INVALID_STATE`，因此同一行的 `WHO_AM_I=0xA3` 不是有效的寄存器读数。ESP-IDF v5.5.5 在未启用内部上拉时会无条件给出上拉提醒；原理图已有 SDA/SCL 的 4.7 kΩ 外部上拉，仍须靠实测或地址探测确认是否正常。原理图将 SCL/SDA/AD0 接到 GPIO1/GPIO3/GPIO6，AD0 由软件拉低时预期地址为 `0x68`，身份寄存器 `0x75` 预期读出 `0x68`。

诊断固件将依次记录 SDA、SCL、AD0 电平，探测 `0x68` 与 `0x69`，仅在 `0x68` 有应答后读取身份寄存器。读失败时不再显示无效的身份值。若两地址均无应答，优先核对 MPU6050 的 VDD、VLOGIC、地线、SDA/SCL 线路以及外部上拉；若仅 `0x69` 应答，则核对 AD0；若地址应答但读寄存器失败，则检查 I²C 波形、走线与电源稳定性。原理图中 REGOUT/VLOGIC 的电容值与厂商典型电路不一致，详见 `SCHEMATIC_REVIEW.md`。舵机继续断开，直到传感器和供电检查通过。

参考：[ESP-IDF v5.5.5 I²C 文档](https://docs.espressif.com/projects/esp-idf/zh_CN/v5.5.5/esp32c3/api-reference/peripherals/i2c.html)、[TDK MPU-6050 产品规格书](https://product.tdk.com/system/files/dam/doc/product/sensor/mortion-inertial/imu/data_sheet/mpu-6000-datasheet1.pdf)、[TDK 寄存器说明](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map.pdf)。

## 算法候选

| 方案 | 能改善的方面 | 对本项目的判断 |
| --- | --- | --- |
| 静止标定、陀螺零偏估计、芯片内数字低通滤波 | 降低零偏和高频噪声；为后续融合提供可信输入 | 第一优先级；应先记录静止和扑翼时的原始加速度、角速度、温度，确定量程、采样率与滤波带宽。零偏只在确认静止时更新。 |
| [Mahony 显式互补滤波](https://core.ac.uk/download/pdf/52787176.pdf) | 用重力方向修正横滚、俯仰；可估计部分陀螺零偏 | 结构简单，可作为基线；扑翼加速度大时应降低或暂时停止加速度校正。 |
| [Madgwick 原始算法](https://x-io.co.uk/open-source-imu-and-ahrs-algorithms/) | 六轴姿态估计，嵌入式实现较成熟 | 可与 Mahony 在同一组原始数据上比较，不能仅凭名称判断优劣。 |
| [x-io Fusion C 库](https://github.com/xioTechnologies/Fusion) | 提供六轴更新、动态加速度拒绝、静止零偏估计和采样周期补偿 | 优先尝试的工程实现；先在记录数据上验证，再移植到 ESP32-C3。该库是 Madgwick 后续修订的 AHRS 方案，不等同于其早期原始算法，采用 MIT 许可。 |

实施顺序：先解决 I²C 通信，再稳定读取并记录原始数据；进行静止零偏标定与坐标轴核对；根据实测扑翼频率选择数字低通与采样率；用同一段台架数据比较基础互补滤波和 Fusion 六轴实现；最后在系留条件下评估姿态与控制效果。无磁力计或其他航向基准时，六轴算法无法给出长期不漂移的绝对航向角。算法也无法修复传感器未上电、总线故障或电源/去耦问题。
