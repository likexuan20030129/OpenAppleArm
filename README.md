# OpenAppleArm / LeRobot

基于 LeRobot 达妙驱动和 Linux SocketCAN 的机械臂插件，支持位置/MIT控制、Pinocchio重力补偿、相机、遥操和录制。

## 安装与接口

在仓库根目录执行：

```bash
./setup_environment.sh
source .venv/bin/activate
```

环境固定为Python 3.12、LeRobot 0.7.0、python-can 4.6.1、Pinocchio 4.0.0。安装脚本会应用[达妙MIT接口补丁](patches/README.md)，保留并备份原驱动源码。

本机原生 `openarm_leader`/`bi_openarm_leader` 的默认电机ID1–8全部为DM-H3510，由同一安装脚本应用主臂配置补丁；仍使用官方 `lerobot-calibrate --teleop.type=openarm_leader` 入口。

当前Dual模块由用户确认使用1004固件，can0接左臂、can1接右臂。接口需要配置时，在系统终端执行：

```bash
lerobot-setup-can --mode=setup --interfaces=can0,can1
```

使用CAN-FD仲裁1M/数据5M；电机已在上位机配置MIT模式，程序不改电机通信参数。

## MIT 映射参数

PMAX、VMAX、TMAX分别决定MIT位置、速度和前馈力矩的编码幅值，软件与每台电机内的设置必须对应；它们不是机械软限位、速度保护阈值或额定力矩。LeRobot的原生接口传入度/度每秒，编码前换算成rad/rad每秒。

当前在用型号的驱动预设（来自LeRobot `MOTOR_LIMIT_PARAMS`，不是硬件读回）：

| 型号 | PMAX（rad） | VMAX（rad/s） | TMAX（N·m） | 用途 |
| --- | ---: | ---: | ---: | --- |
| dm8009 | 12.5 | 45 | 54 | 左右从臂J1–J2 |
| dm4340 | 12.5 | 8 | 28 | 左右从臂J3–J4 |
| dm4310 | 12.5 | 30 | 10 | 左右从臂J5–J7、夹爪 |
| dmh3510 | 12.5 | 280 | 1 | 左右主臂ID1–8 |

2026-12-05用户确认：左J4的TMAX映射参数设置高了10倍，校正后重力补偿恢复正常。忽略量化时，电机还原的前馈约为 `软件请求前馈 × 电机TMAX / 软件TMAX`；通信正常、零位静止或左右URDF一致，都不能证明幅值配置正确。遇到类似问题应先逐台核对上下位机的PMAX/VMAX/TMAX及单位，再排查方向、模型或增益。

## 重力补偿

主程序的 `OpenAppleArmRobot` 默认开启持续重力补偿：连接并允许运动后，后台循环通过原有LeRobot MIT接口发送全量g(q)。尚未收到第一个有效动作时，手臂使用Kp=0、Kd=0.2的纯重力补偿；收到位置动作后执行位置控制＋重力前馈，并保持最后有效目标和增益，直到新动作替换。主臂静止仍持续产生相同角度的有效动作；没有新动作或收到空动作 `{}` 都不切换模式、不改变电机使能。夹爪保持最后位置，不参与重力模型。`gravity_rate_hz`、`gravity_kd`和`gravity_urdf`可配置；`gravity_compensation: false`显式恢复原有位置控制。

主臂插件允许启动时无信号，并以只读方式每1秒重试；信号恢复后重新提交位置动作，仍执行原有目标跳变检查。官方遥操入口可直接使用；官方录制入口通过安装脚本应用的小补丁跳过缺少主臂动作的时段，不产生虚构示教帧。正常退出、显式断开和从臂故障仍停止循环并尝试失能；只读连接不启动补偿。

重力线程完成整轮反馈读取后，用独立短锁发布完整姿态快照；数采读取该快照并检查原有反馈时效，不等待CAN事务。动作提交与后台CAN读写仍共用原有锁，`send_action()`仍在驱动提交完成后返回实际裁剪目标。后台循环超过请求周期时短暂让出执行时间，避免反复抢锁饿住数采。正常停止使用独立的取消异常退出线程，真实反馈/发送故障仍报告并执行原有清理。

下面的独立测试入口保留用于调试，和主程序共用重力模型及软限位函数。两者不要同时写入同一批电机。

```bash
# 离线计算，不打开CAN
python -m lerobot_robot_openapplearm.gravity_compensation --offline --side left

# 只读实际姿态和计划力矩，不使能
python -m lerobot_robot_openapplearm.gravity_compensation --inspect --side left

# 实机控制：使能左臂ID1–7，Ctrl+C退出并尝试失能
python -m lerobot_robot_openapplearm.gravity_compensation --side left

# 双臂同时补偿：左臂can0、右臂can1
python -m lerobot_robot_openapplearm.gravity_compensation --side both
```

默认Kp=0、Kd=0.2、全量前馈g(q)、请求100Hz、不缓升；左右臂使用相同默认参数。`--side right/both`选择右臂/双臂，`--duration 10`运行10秒，`--kp 5`叠加启动姿态保持。夹爪ID8不读取、不动作，模型夹爪角默认为0。

[gravity_settings.json](lerobot_openapplearm/lerobot_robot_openapplearm/lerobot_robot_openapplearm/gravity_settings.json)默认为空。`--joint-settings`可覆盖每关节增益、方向、偏置和限位；`--calibration`读取本插件SI标定文件。默认URDF保留OpenArm V2的质量、质心和惯量；其他参数见 `--help`。

程序保留角度软限位：J4默认约0–140°，边界内5°逐渐削弱向外前馈，越界超过0.5°退出。预测速度超限退出已取消。软限位受循环时延影响，不是机械止挡；前馈上限不包括电机内部PD项或实测总力矩。

读取通过公开 `read_state(timeout=.35, fresh=True)`，每关节一次请求取得同一帧的位置、速度、反馈力矩、MOS温度及转子温度。每轮仍用主动读取的姿态计算重力；随后 `sync_write_mit(..., return_feedback=True)` 返回MIT命令期间收到的反馈，无需为每个字段再发送请求。

终端默认按关节分行显示表格，每0.5秒输出一次。`q_urdf`（原表头`q_model`，JSON中仍为`q_deg`）是指令前读取的反馈角度换算到URDF坐标，表示模型输入，不是预测角或目标角；`g_joint`是模型输出的重力矩。`q_motor/dq_motor/tau_fb`是电机坐标中的反馈角度/速度/力矩，`ff_motor`是发送的前馈命令。`src=mit`表示MIT期间收到的新回包；缺包时使用本轮主动读取的完整反馈并标为`read`，不沿用上一轮缓存。`MOS/rot`为两路温度，`limit/cap`为前馈边界削弱/限幅状态，异常时`above/below`表示最后读取的角度已超出上下界。启动时另外打印增益、方向、偏置和范围；异常退出前打印最后一份完整反馈及最后计划的命令。

`--log-period 0.1`提高打印频率，`--output-format json`保留结构化日志。`tau_fb`仍按驱动型号的名义量程解码，不是独立力矩传感器；前馈请求、反馈遥测和电机侧执行确认含义不同。fresh和MIT回包过滤均只排除主机已排队/较早的帧，不提供电机侧采样时间或协议序号确认。

## 插件与标定

[插件说明](lerobot_openapplearm/README.md)包含API、标定、相机及CLI入口。插件对外使用rad、rad/s、N·m，原生电机API使用度、度/秒、N·m。

主程序默认读取官方OpenArm标定目录：从臂ID `my_openarm_follower`，主臂ID `my_openarm_leader`，各读取 `<id>_left.json`、`<id>_right.json`。目录、分侧ID和标定命令见[插件说明](lerobot_openapplearm/README.md#标定与cli)。

不需要每次启动程序都重新标零。普通连接复用已有标定记录，不发送设零命令；前提是电机实际零点仍与URDF对应。JSON不是硬件零点备份，加载它不会恢复丢失的电机零点。电机重新上电后可在已知姿态只读核对反馈；若零点不再对应、换电机或重新装配，再显式标定。

官方标定只记录硬件设零，默认±90°字段不是实测软限位。主程序继续使用配置中的SI方向、偏置和限位；旧自定义标定可显式选择 `calibration_format: si`。运动所需的坐标映射和范围须与实际装配匹配。

本机补丁使原生OpenArm主/从臂的普通 `connect()` 不再自动标定或设零；缺少标定时提示先运行 `lerobot-calibrate`。显式标定入口保留设零，单臂和双臂均适用。普通连接仍沿用原生使能/配置流程，不是只读入口。

主程序按LeRobot自定义硬件规范提供 `Robot`/`Teleoperator` 插件，数据采集、训练、部署分别使用原生 `lerobot-record`、`lerobot-train`、`lerobot-rollout`。运行命令与检查点要求见[插件工作流说明](lerobot_openapplearm/README.md#数据采集训练与部署)。

## 当前调试状态

- 用户确认两臂通信与官方标定已完成；右臂重力补偿正常，左J4在校正TMAX后也恢复正常。未为左臂增加单独倍率或修改URDF方向。
- Linux DMTool 2.2.2.2在本机遗漏gsusb转换器；修复USB权限后，官方2.1.9.4已验证可发现设备。本机入口为 `/home/likexuan/.local/bin/dmtool-gsusb`。
- 离线回归、虚拟CAN、模拟采集/视频回读及原生策略流程已验证；测试模型只用于接通流程，不代表任务效果或实机策略部署验收。
- 2026-12-05已验证假主臂保持启动姿态的双臂实机数采：两只手腕RGB各320×240、15 FPS，10秒150帧，实测循环14.97 Hz，16维动作/状态及两路视频回读通过。D435i使用USB2线，单独低画质取流仍超时，本次经用户选择排除；数据为测试目标，不是人工示教。记录保存在`OpenAppleArm_Dataset/fake_leader_wrists_20261205_01/`。
- 同日用户确认上述样本左右图像标签反了；当时已改为左`/dev/video4`、右`/dev/video6`，两腕请求1280×720、30 FPS、MJPEG。新一段实机数采10秒300帧、16维动作/状态及视频回读通过，保存在`OpenAppleArm_Dataset/fake_leader_wrists_720p30_20261205_01/`。独立取流左约30 FPS、右约25 FPS；数据集30 Hz采样时间线不代表每路每秒都有30张新曝光画面。D435i仍未加入该次录制。
- 2026-12-06 D435i重新连接为USB3（5000 Mbps）后恢复出图，三路RGB均为1280×720、请求30 FPS。右J4初始约−0.40°触发既有连接限位，用户手动调整后完成三路实机数采及回读，记录保存在`OpenAppleArm_Dataset/fake_leader_three_cameras_720p30_20261206_02/`。重新插拔后手腕视频编号变化，现按昨日确认的物理端口固定`by-path`：左4.3、右4.2；独立取流双腕各约20 FPS、D435i约30 FPS，深度未开启。

## 验证

```bash
python -m unittest discover -s lerobot_openapplearm/tests -v
python lerobot_openapplearm/tests/check_hardware.py --mock-flow
python -m pip check
```

模拟入口显式注册测试设备，不回退替代实机。TorchCodec需要系统FFmpeg共享库；模拟视频回读使用PyAV。

未接主臂时，可使用[测试目录中的假主臂数采入口](lerobot_openapplearm/tests/README.md)，复用当前从臂插件和官方录制器。默认只打印计划；`--run`会实际使能并发送固定位置目标，`--mock --run`用于离线验证。

本机独立电机工具位于 `/home/likexuan/Documents/damiao_motor_tests/`，不随本仓库分发：`motor_test.py --mode read --side both`只读两侧ID1–8，`run_both_arms_wiggle.sh`先完成预检，再先左后右逐关节摆动。独立工具中的 `gravity_compensation.py` 是上述模块的启动入口。
