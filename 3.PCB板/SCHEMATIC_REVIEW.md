# 飞控原理图复核（2026-09-26）

复核对象：`SCH_Schematic1_2026-09-20.pdf`。以下是对**原理图**的检查；元件型号、封装焊盘、PCB 走线和实际焊接仍须在实物上核对。实物已通过 COM23 烧录并输出启动日志；用户说明截图时已接入 2S 电池和 USB，但 GPIO0 采样对应的电池电压仅约 56 mV，仅 USB 供电时还会重启。这些现象需要在连接器和分压电阻焊盘上核查，不必接触 ESP32 模组引脚。

## 优先处理的问题

1. **Q1 电源选择不能按预期隔离电池与 USB。** 图中 Q1 为 P 沟道 `SI2301`，源极接 `VBAT_2S`、漏极接 `VCC`，栅极接 USB `+5V` 并经 R9 下拉。2S 电池与 USB 同时接入时，标称电压下 `VGS ≈ 5 − 7.4 = −2.4 V`，满电时约 `−3.4 V`；P 沟道管仍可能导通，稳压器继续由电池供电。只接 USB 时，Q1 的体二极管可从 `VCC` 向 `VBAT_2S` 送电，使舵机电源接口带电，也使 ADC 无法可靠区分“没有电池”。D1 只阻止 `VCC` 反灌到 USB 5V，不能修复前述两个方向的问题。应重新设计双电源切换；现有板先断开舵机，测量两种供电状态下的 `VCC` 和 `VBAT_2S`，再决定返工方式。
2. **Q1 的栅源耐压需要核对实际采购型号。** 若为 Vishay `Si2301CDS`，其 `VGS` 绝对最大值为 ±8 V；仅接满电 2S 电池且 USB 未接时，R9 把栅极拉到 0 V，理论 `VGS ≈ −8.4 V`，超出该型号额定值。原理图只写 `SI2301`，因此应先按实物料号确认，不能把所有同名管的额定值视为相同。
3. **AMS1117-3.3 的供电裕量和散热不足以直接认定合格。** USB 5V 经 SS14 到 `VCC`，二极管压降使 U2 输入低于 USB 5V；AMS1117-3.3 厂家给出的完整负载输出电压条件从输入 4.75 V 起，USB 电压偏低或负载增加时可能掉出稳压范围。2S 满电由 Q1 送入 U2 时，线性稳压器耗散约为 `(8.4 − 3.3) × I_3V3`，例如 200 mA 时约 1.02 W；是否过热取决于实际铜皮和平均电流。U2 符号将 2 脚 VOUT 标为不连接，只用 4 脚散热片输出；两脚在标准 SOT-223 器件内部相连，但应检查 4 脚焊盘与 `+3.3V` 的实际连接和焊接。下一版宜重做稳压与电源切换，并按所购器件资料选择输出电容。

## 其他需要改进的地方

- **MPU-6050 的去耦值。** 图中 C10（REGOUT）为 10 µF、C9（VLOGIC）为 10 µF，TDK 典型电路分别指定 0.1 µF 和 10 nF；C11（VDD）虽有 10 µF，但建议在引脚附近另加 0.1 µF。C12（CPOUT）2.2 nF 与厂家表格一致。特别是 REGOUT 的 10 µF 远大于推荐值，传感器能否可靠启动需要实测；下一版应按数据手册修改。AD0 接 ESP32-C3 GPIO6，复位时该脚没有外部固定电平，建议增加上拉或下拉并明确默认 I²C 地址。
- **电池 ADC。** R11/R10 为 300 kΩ/100 kΩ，满电 8.4 V 在 GPIO0 约为 2.1 V，连接关系正确；等效源阻抗为 75 kΩ，GPIO0 对地缺少乐鑫建议的 0.1 µF 滤波电容，采样误差与噪声应实测。
- **舵机供电。** H1/H2 的 2 脚直接接 2S 电池，图中没有紧靠舵机电源入口的储能电容，也没有独立断电开关。两只舵机同时动作时要测电池与 3.3 V 的压降、走线/接插件温升，并核对实物插头正负极；USB 调试时不要连接舵机。
- **启动与 USB。** USB-C 的 CC1/CC2 各有 5.1 kΩ 下拉，D− 接 GPIO18、D+ 接 GPIO19，BOOT 接 GPIO9，GPIO8 有 10 kΩ 上拉；原理图中未见这些信号接反。C6 在 GPIO9 对地放了 100 nF，上电时会延缓该启动脚升高；若出现偶发启动异常，检查 GPIO9 在 EN 释放时的实际波形，下一版考虑不装 C6。乐鑫建议 USB 数据线预留 22/33 Ω 串联电阻位置及 ESD 保护，当前图中未见。

## 当前板的优先测量顺序

1. **断开电池和舵机，只接确认可传数据的 USB 线。** 测 USB VBUS、D1 两侧的 `+5V`/`VCC`、U2 输入与 `+3.3V`，以及 U1 的 EN。若 `+3.3V` 不在 ESP32-C3 的 3.0～3.6 V 工作范围，先修供电，不继续尝试烧录。
2. 保持 USB 连接，按住 BOOT（GPIO9 应接近 0 V），短按并松开 RESET（EN 应先接近 0 V 再回到 3.3 V），再松开 BOOT；同时确认 GPIO8 在复位时为高电平。随后查看 Windows 是否出现 Espressif USB 设备或 COM 口。
3. 若供电和启动脚都正常，仍完全没有 USB 设备，再检查 USB-C 插座焊接、CC 电阻、D+/D− 到 U1 的连通性与是否短路。只接 USB 时测 `VBAT_2S`，用来确认 Q1 反灌是否在实物上发生。

## 参考器件资料

- [ESP32-C3 硬件设计检查表](https://docs.espressif.com/projects/esp-hardware-design-guidelines/zh_CN/latest/esp32c3/schematic-checklist.html)
- [ESP32-C3-MINI-1 模组数据手册](https://documentation.espressif.com/esp32-c3-mini-1_datasheet_en.pdf)
- [Vishay Si2301CDS 数据手册](https://www.vishay.com/docs/68741/si2301cd.pdf)
- [AMS1117 厂家数据手册](https://www.datasheets.com/advanced-monolithic-systems/ams1117/datasheet.pdf)
- [TDK MPU-6000/MPU-6050 产品规格书](https://product.tdk.com/system/files/dam/doc/product/sensor/mortion-inertial/imu/data_sheet/mpu-6000-datasheet1.pdf)
