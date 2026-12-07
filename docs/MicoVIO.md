# MICOAIR743V2_EXTMAG 的 MicoVIO 采集固件

本阶段用 UART4 以 921600 baud 接收 MAVLink 2。传感器 TX 接飞控 RX4，并共地。串口配置中 UART4 各功能留空，固件只在该口空闲时打开接收。第二阶段仅旁录。第三阶段可显式选择 MicoVIO 作为原生测距仪，在 ANGLE 下记录 AGL。水平里程计继续旁录，油门仍由飞手控制。两阶段均使用飞控接收时间，未启用 50 ms 外推。

## 检查接收

连接 INAV Configurator，在 CLI 输入 `micovio`。等待模块完成初始化后间隔几秒执行两次。应看到 `UART4 921600 RX: open`、递增的 `distance` 与 `odometry`、合理的距离和较新的 `age_ms`。设备发送的原始报文为 #132 DISTANCE_SENSOR 和 #331 ODOMETRY，包括质量不佳和坐标系不支持的样本。

有 MAVLink 数传时可在独立串口的地面站 MAVLink Inspector 查看 `NAMED_VALUE_FLOAT`。名称 `VIO_D_CM` 表示测距，`VIO_X_CM`、`VIO_Y_CM` 表示传感器局部坐标，`VIO_YAW` 为从局部 X 轴顺时针计的角度，`VIO_QUAL` 为里程计质量，`VIO_R_HZ`、`VIO_O_HZ` 为两类报文的接收频率。数值轮流低频发送，过期位置、距离和航向显示为 NaN。完整帧率的数据在 SD 文件中。

## 首次记录

1. 先备份当前 INAV 的 `diff all`，用 INAV Configurator 9.1 刷同目标本地 HEX，保留配置。重启后检查 `version`、`micovio`、`sd_info`，确认首飞的接收机、模式与电机配置仍正确。保持 `BLACKBOX` 已启用、设备 `SDCARD`，可沿用首飞的 1/2 黑盒速率。
2. 拆桨，在 CLI 输入 `set blackbox_arm_control = -1`、`save`。关闭 Configurator 的连接，飞控保持供电，使用数传观察或离线记录。台架全程可以保持未解锁。活跃的 Configurator 会抑制这种未解锁记录。
3. 记录至少 150 秒。静置后在地面标好 A、B 两点，以初始机头朝向沿 A → B → A 平移。回到 A，原地右转约 90°，保持新朝向，沿同一条地面线再走 A → B → A。各端点短暂停住。上下平移一次以核对测距方向，结束前静置。
4. 保持飞控供电，未解锁状态重新连接 Configurator，让其在常规页面持续轮询以结束未解锁记录。进入 CLI，重复执行 `micovio`，等 `state=idle`，确认 written 等于 offered、无写卡错误，再断电取卡。台架结束后将 `blackbox_arm_control` 恢复成首飞的值（本机默认 0）并 `save`，ANGLE 飞行就会按遥控解锁记录。实际起飞前先验收台架文件。
5. 带回 SD 的同号 `LOGS/LOGnnnnn.TXT` 和 `LOGS/LOGnnnnn.TLM`。TXT 为 INAV 黑盒，TLM 保留两类 MAVLink 报文原始字节，另附记录器自己的诊断。记录器按 SD 目录中的最大编号选择新的一对文件。

## 回放和验收

在工程根目录执行：

```sh
python3 src/utils/micovio_decode.py /path/to/LOG00002.TLM -o /tmp/micovio-csv
```

按报文分别输出完整 CSV，并输出 `HORIZONTAL.csv` 和 `DIAGNOSTICS.csv`。每帧的 `fc_time_us` 是末字节被飞控 UART 中断接收的开机时间，`time_usec` 或 `time_boot_ms` 来自传感器。对齐黑盒和测量时保留两个时钟各自的起点。局部位置 X/Y 直接来自 LOCAL_FRD，单位为厘米。原始 BODY_FRD 速度经四元数旋转到同一局部系，航向相对于局部 X 轴。缺失或无效的派生字段留空。复位计数改变时应分段比较位移。局部轴不代表地理正北和正东。

诊断为同一 TLM 内的 MAVLink 2 STATUSTEXT，来源为 sysid 1、compid 155。每秒的 B/F/Q/S 记录和最后同时间戳的 END 用于以下核对：

- B 统计 UART 驱动交给接收器的字节、接收 FIFO 溢出字节、解析错误及推测的序号缺失。序号按发送端统计。序号回绕、重复、发端重启与发送其他话题均需结合包内容解释。
- F 统计 CRC 有效的 MAVLink 2 帧总数及两类传感器帧数。所有传感器报文都参与记录，包括失效的观测。
- Q 统计交给记录器的传感器帧、已完整提交给文件系统的帧、队列满丢帧和异常关闭时放弃的帧。
- S 统计主黑盒写缓冲丢失字节数、旁路文件队列峰值、I/O 错误和日志编号。written 是软件文件系统接收计数，取卡解码后应再按数据条数核对实际文件。
- 正常结束时，两个传感器 CSV 的总行数（不含表头）应等于 written。理想情况下两类帧数之和、交给记录器的帧数、written 和实际文件记录数均一致，各丢失计数为零。没有 END 时，解码器可导出已完整记录的报文，但不能确认文件正常收尾。若 TXT 有空档，将两文件按飞控时间叠加，对比两侧的序号和累计计数。

验收看右转前后 A → B 的局部地面位移方向能否重合、B → A 能否返回、右转的航向变化约为 +90°（按最短角差计算），并核对静止时和运动时的质量、复位和丢帧。通过后在相同配置下飞一次 ANGLE 仅记录。定高、定点在后续分步接入。

## 第三阶段：测距和离地高度（AGL）

刷入同目标的第三阶段 HEX，保留已验证的机型、姿态、遥控和电机配置。UART4 仍留给 MicoVIO。在 CLI 执行：

```
set rangefinder_hardware = MICOVIO
save
```

重启后用 `get rangefinder_hardware`、`get inav_max_surface_altitude` 和 `micovio` 检查选择、使用高度上限和输入。台架与 ANGLE 飞行只需 ARM/ANGLE 的原有设置。本轮不打开 NAV ALTHOLD、SURFACE 或 NAV POSHOLD。

飞控选用下视（orientation 25）、id 0 的 #132。仅在传感器时间前进时接收新观测，模块重启后允许重新同步。读数必须在报文声明的量程内，0 cm、明确无效的信号质量或非法质量均被拒绝。原生测距任务对斜距进行一次倾角修正，倾斜超过 45° 时修正距离无效。阶段三使用的原生参数 `inav_max_surface_altitude` 默认 200 cm，超出此高度后 AGL 降为低可信。最后一条新观测已满 150 ms 时，在下一次测距任务轮询使其过期。失效后需积累新的有效样本，可信度才会恢复。

在 `micovio` 的输出中，`range_cm` 是最近一帧选中的原始斜距；`native_range_cm` 是原生倾角修正距离。飞控黑盒 TXT 按黑盒主帧采样，字段如下。TLM 按收到的原始报文逐帧记录 #132 和 #331，可用飞控时间对齐两个文件。

| TXT 字段 | 读数含义 |
|---|---|
| `vioRangeRawCm`、`vioRangeTiltCm` | 原始斜距和原生修正距离，cm。原始值会保留最后一帧；原生距离失效时为 −1。若读数仅超出 INAV 的 AGL 上限，修正距离仍可有值。 |
| `vioAglCm`、`vioAglVelCms` | 离地高度 cm、离地垂速 cm/s，向上为正。低可信时仍有估计输出。 |
| `vioAglQual`、`vioSurfaceRel` | INAV AGL 质量 0/1/2（低/中/高），原生测距可靠度 0–1000。 |
| `vioRangeAgeMs`、`vioSignalQual` | 最近选中读数的接收年龄 ms 和传感器原始信号质量。收到第一帧前均为 −1；原始信号质量 0 表示未知、1 表示无效。 |

**拆桨台架。** 按「首次记录」开启未解锁记录，断开配置器连接，飞控保持供电。模块到平地的距离量取 30、80、120 cm，每档静止至少 5 秒，再降回原高度。固定测距头的离地高度，倾斜约 25° 再摆平；看 `vioRangeTiltCm` 与尺量高度能否保持一致。最后在约 80 cm 高度稳定停住，仅暂停传感器向 UART4 输出 #132，分别短停约 0.4 秒和长停约 2 秒；若不能分开暂停话题，可用预接好的信号开关断开 TX，飞控继续供电，共地保持连接。此时 #331 也会同步中断。恢复后静止至少 5 秒。使用手或板遮住测距头可能会产生有效近距离读数，无法模拟串口停发。

**ANGLE 飞行。** 台架确认距离、倾角、失信、恢复和日志计数符合预期后，恢复原 `blackbox_arm_control` 设置。以手动油门使用 ANGLE，在平整地面上方平稳悬停、缓慢升降、再悬停，保持在测距估计上限内。完整保留同号 TXT 和 TLM。关闭记录并等 SD 写完后取卡。飞行中保持传感器连接，断流测试仅在拆桨台架进行。

## 第四阶段的 AGL 失信与恢复验证

本阶段继续使用 ANGLE 手动油门，水平里程计 #331 继续旁录。刷入同目标第四阶段 HEX 前备份 `diff all` 并保留已验证的配置。UART4 维持 921600、`rangefinder_hardware = MICOVIO`，黑盒沿用 SD 卡、1/2、`debug_mode = NONE`。静止等待 `micovio` 显示 `agl_quality=2` 再开始测试。首次开机取得可信测距采用原生初始化。

获得可信测距后再失信时，估计器从上一拍的离地高度和垂速继续，用垂直 IMU 短时推算。全局高度可靠时使用其相对变化与垂速约束漂移。两个参考都不可用时，逐渐减弱惯性外推，可信等级保持 LOW。重新获得高可信测距后，原生高度和垂速修正逐步恢复。

1. **拆桨验证真实断流。** 沿用上面未解锁记录步骤，在平地上方约 80 cm 保持平稳，分别暂停 #132 约 0.4 秒和 2 秒，每次恢复后留至少 5 秒。若能手持移动，可在一次 2 秒断流期间升降约 20 cm 后保持静止。比较 `vioAglQual` 从 2 降到 0 以及恢复到 2 前后的 `vioAglCm` 和 `vioAglVelCms`。原始测距停止更新、`vioRangeAgeMs` 增长，原生修正距离过期后为 −1。恢复收包、重获高可信和输出重新贴近测距可发生在不同时刻。
2. **手动油门 ANGLE 试飞。** 恢复原 `blackbox_arm_control`（本机为 0），保留 ARM 和 ANGLE。先在平坦地面上方缓升、悬停、缓降，检查连续测距的跟踪。飞行中保持 UART4 连接。
3. **需要在飞行中观察失信和恢复时**，可单独做一段高度上限测试。先记下 `get inav_max_surface_altitude` 的原值（本工程默认 200 cm），在地面设 `set inav_max_surface_altitude = 100` 并 `save`。只用 ANGLE，以手动油门在约 70 cm 悬停 5 秒，平稳升至 120–130 cm、保持约 2 秒，再降回约 70 cm 并保持至少 5 秒。在开阔、平坦处进行，起降和试验过程中均保持传感器连接。该试法通过超出估计器高度上限使 AGL 降为低可信，原始测距和修正距离持续有值，可从帧年龄判断 UART 是否还在收包。落地后把该参数恢复为刚记下的原值并 `save`。
4. 每次带回同号的 TXT 和 TLM，注明台架断流、正常 ANGLE 或越限试验。检查相邻帧的高度和垂速、失信期间的累计偏离和恢复后重新跟上测距所需的时间。

## 第五阶段的水平位置和航向验证

使用 MICOAIR743V2_EXTMAG 的 XY_stage5 固件，沿用 LOG00007 的 UART4、测距、黑盒和 NAV ALTHOLD + SURFACE 配置。这一阶段增加了独立的水平状态估计器，输出写入黑盒和 `micovio` CLI。原生 AGL 闭环继续控制油门，横滚、俯仰继续由飞手操作。测试时关闭 NAV POSHOLD。

估计坐标沿用 MicoVIO 的 LOCAL_FRD。X、Y 是模组的局部固定轴，航向是从局部 X 轴顺时针计的角度。水平预测使用 INAV 姿态和水平加速度，把加速度转到这组局部轴后积分。每个有效 #331 用水平位置修正位置及速度估计，用四元数航向修正飞控航向与局部坐标间的夹角。观测时刻暂取飞控串口收包时间减 50 ms，在 IMU 历史中做修正，再推算到当前时刻。50 ms 沿用同一硬件在 Betaflight 上的试验设定。#331 的速度和 Z 只保存在原始记录中，原生姿态解算、导航水平控制均使用原有路径。

| 新增黑盒字段 | 用途 |
|---|---|
| `vioObsXCm`、`vioObsYCm`、`vioObsYawDd` | 最近解码的水平位置（cm）和局部航向（0.1°）。`vioObsMask` 的位 0 表示位置解码有效，位 1 表示航向解码有效，位清零时对应值填零。 |
| `vioEstXCm`、`vioEstYCm`、`vioEstVxCms`、`vioEstVyCms`、`vioEstYawDd` | 外推到当前 IMU 时刻的水平位置（cm）、速度（cm/s）和航向（0.1°）。 |
| `vioInnovXCm`、`vioInnovYCm`、`vioInnovYawDd` | 在观测对应的历史时刻，本次观测减去修正前预测的差。原始观测和当前估计代表不同时刻，运动时比较两者需先对齐。 |
| `vioOdomQual`、`vioFuseAgeMs`、`vioXyEpoch`、`vioXyStatus` | 最近一帧 #331 的质量、距上次采纳帧接收时刻的毫秒数、估计器初始化次数、估计状态。状态为 0 等待、1 预热、2 正常跟踪、3 观测无效或被拒、4 观测超时、5 IMU 历史不足或中断。状态为 2 时使用估计速度做分析。 |

质量无效、坐标系不符、观测超时、传感器复位或 IMU 历史断档后，检查状态、帧龄和初始化次数。遇到不可信的观测，黑盒中的估计字段可能保留上一有效值。TLM 继续逐帧保存收到的 #132 和 #331，包括低质量帧。飞控 CLI 的 `micovio` 输出含 `local_status`、`epoch` 和 `accepted`，可在地面检查是否进入状态 2、采纳计数是否递增。

**实飞步骤**

1. 备份 `diff all`，刷同目标 XY_stage5，保留 LOG00007 的定高参数和 SD 设置，确认 UART4 接收、测距及记录正常。
2. 在平地上标 A、B 两点，相距约 0.5–0.8 m，留出横向空间。使用 NAV ALTHOLD + SURFACE，在约 1 m 高度悬停 5 秒。保持机头朝向，缓慢沿 A → B → A 平移，每个端点停约 3 秒。停住期间仍需手动维持水平位置。
3. 在 A 上方原地缓慢右转约 90°，保持新机头方向，沿同一对地面标记再飞 A → B → A。最后悬停 5 秒再降落。保证两趟的地面轨迹同向，右转后可能需要改用横滚杆来走同一条线。
4. 带回 SD 卡同号 TXT 和 TLM，并注明两次平移及转向的大致顺序。检查两次 A → B 的估计位移是否同向、停住时的估计速度、右转航向增量、状态和测距定高。交叉验证通过后，再单独接入水平闭环。

## 第六阶段的 NAV POSHOLD 首飞

本阶段在多旋翼上为手动选择的 NAV POSHOLD 增加局部水平数据源。使用 #331 水平位置、飞控 IMU 和位置观测估计的水平速度、VIO 局部航向。位置误差、目标速度和水平加速度在 LOCAL_FRD 坐标中计算，机体横滚和俯仰指令用局部航向转换。测距及垂直控制沿用 LOG00009 的 SURFACE 路径。

**刷机与模式**

1. 备份当前飞控的 `diff all`，刷入同目标 `MICOAIR743V2_EXTMAG_MicoVIO_POSHOLD_stage6.hex`，保留现有 UART4、MICOVIO 测距、飞控安装方向、PID、SD 黑盒和接收机设置。
2. 在 CLI 设置 `set nav_mc_micovio_poshold = ON` 和 `set nav_user_control_mode = ATTI`，执行 `save`。默认本地定点开关为 OFF。ATTI 适用于首次验证，横滚、俯仰杆超出定点死区时由飞手控制倾斜；两杆回中后按原生减速时间和当前水平速度预测停止点并锁定。首次切入及失信恢复时，两杆已回中就取当时位置。CRUISE 下横滚、俯仰杆给出机体方向上的目标速度。
3. 在 Modes 页面沿用 LOG00009 的模式开关。若用三档，低档为 ANGLE，中档为 ANGLE + NAV ALTHOLD + SURFACE，高档在中档基础上叠加 NAV POSHOLD。也可在原定高开关保持打开时，用一个独立开关单独控制 NAV POSHOLD。ARM 使用原来的独立开关。优先检查从定点退一档时 NAV ALTHOLD 和 SURFACE 仍然亮起。
4. 拆桨确认开关和接收机通道，再在 CLI 用 `micovio` 确认 UART4 正常、`local_status=2`、`accepted` 持续增加且 `agl_quality=2`。保持 NAV POSHOLD 关闭后解锁。若配置了 RTH、航点或 GPS 返航失控动作，原生 GPS/返航点解锁条件仍然适用。

**空中切入**

在平坦、有纹理且留有横向余量的场地，用 NAV ALTHOLD + SURFACE 升至约 1 m，观察测距定高，手动减小水平速度。横滚、俯仰杆回中后打开 NAV POSHOLD，先悬停 3–5 秒；若明显向单侧持续加速或倾斜增大，立即退回上一档，用原定高模式手动控制水平位置。首次悬停稳定后，在这个点缓慢右转约 90°，观察机头转动期间能否保持同一地面点。再轻推一次横滚或俯仰，回中观察新锁点。降落前退回 NAV ALTHOLD + SURFACE，保存 SD 卡同号 TXT、TLM，并注明切入、转向和退出的大致顺序。定位中断和坐标跳变在回放或拆桨台架验证。

正常跟踪时，若 #331 报告无效、估计器拒绝位置或航向跳变，或新鲜观测超过 250 ms，控制器释放水平杆、清除旧目标和积分。保持原开关时等待重新跟踪；估计坐标重置后按新坐标重新锁点。杆仍偏出的 ATTI 状态继续服从飞手。飞手主动把 NAV POSHOLD 关掉后，定位恢复也不会自动打开。

**黑盒读数**

| 字段 | 含义 |
|---|---|
| `vioHoldState`、`vioHoldLocks` | 0 关闭、1 等待可信定位、2 锁点、3 ATTI 手动倾斜、4 CRUISE 杆控移动。锁点计数用于识别初次接管、恢复或杆回中建立新目标。 |
| `vioTgtXCm`、`vioTgtYCm` / `vioEstXCm`、`vioEstYCm` | 局部固定坐标系内的水平目标与机上估计位置（cm）。结合控制状态读取目标。 |
| `vioTgtVxCms`、`vioTgtVyCms` / `vioEstVxCms`、`vioEstVyCms` | 局部坐标系内的目标与估计水平速度（cm/s）。 |
| `vioCmdRollDd`、`vioCmdPitchDd` | 水平控制器给出的机体倾斜指令（0.1°），横滚正值向右、俯仰正值向前压低机头。与 `attitude[0]`、`attitude[1]` 对比可以区分外环指令和机体响应。手动接管时可用 `rcCommand` 检查实际杆输入。 |
| `vioEstYawDd`、`vioXyStatus`、`vioXyEpoch`、`vioFuseAgeMs` | 局部航向、估计器状态、估计初始化次数及观测年龄。与 `vioHoldState` 同看，可区分模式已请求和水平控制器实际接管。 |
