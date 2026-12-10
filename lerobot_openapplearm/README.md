# OpenAppleArm LeRobot 插件

机器人类型为 `openapplearm`，主臂类型为 `openapplearm_leader`。电机使用LeRobot公开API及本项目的[MIT接口扩展](../patches/README.md)；重力补偿和环境安装见[根目录说明](../README.md)。

## 接口与配置

- 插件使用关节rad、rad/s、N·m，原生达妙API使用电机度、度/秒、N·m，方向和偏置由 `motor_bus.py` 转换。
- `MotorBus.write_positions(..., velocities=..., torques=...)` 和 `robot.send_action(..., velocities=..., torques=...)`支持位置控制叠加前馈。
- `MotorBus.write_mit({joint: (kp, kd, q, dq, tau)})`发送完整MIT命令。额外前馈不会自动成为录制数据的动作特征。
- 默认从臂ID1/2为dm8009、3/4为dm4340、5–8为dm4310，主臂为dmh3510；反馈ID=0x10+ID。

主程序默认 `gravity_compensation: true`。完成运动连接后，独立线程在同一组总线上请求100Hz读取姿态、计算全量g(q)并发送MIT前馈；所有从臂读写共用锁。首个有效动作前，手臂Kp=0、`gravity_kd: 0.2`；`send_action()`收到位置目标后使用配置Kp/Kd并叠加重力，显式 `torques` 作为额外关节前馈。没有新调用或收到 `{}` 时，保持最后有效位置目标、增益及可选速度/额外前馈，重力项仍按新反馈计算，不自动退回纯重力模式或改变使能。夹爪保持最后位置。后台读取也应用原有反馈检查和软限位，故障会停止并尝试失能；显式断开会先结束线程。

`openapplearm_leader`默认 `allow_missing_signals: true`，主臂缺失时返回空动作、保留会话，以 `retry_interval_s: 1.0` 只读重连；`signal_available`表示当前是否有有效样本。缺少主臂标定同样不生成动作，不会自动设零；恢复后仍核对标定。设置 `allow_missing_signals: false` 可要求主臂必须在线。缺信号不停止从臂补偿，真正的从臂通信或限位故障仍走退出清理。

主臂默认映射中，左侧 J2–J5 和右侧 J2、J4 反向。其余手臂关节按主臂读数方向映射。J8 的主臂零位对应从臂全开，默认左 `+0.7854 rad`、右 `−0.7854 rad`。左主臂负角度、右主臂正角度以 1:1 的角度变化闭合，到从臂夹爪端点后截断目标。该映射在 `openapplearm_leader` 中生成位置动作，官方 `openarm_leader` 配置用于主臂电机型号和零点标定。

`configs/hardware.example.yaml`为硬件配置示例，默认 `allow_motion: false`。运动配置需填写实际接口、坐标和相机设备，并显式允许运动。

只读连接使用 `connect(handshake=False)`，退出使用 `disconnect(disable_torque=False)`。原生批量读取丢包时可能返回缓存，不能据此判断全部电机通信通过；公开API没有硬件使能位或电机采样时间。

插件完整状态读取使用公开`read_state(..., fresh=True)`，每关节一帧取得位置、速度、力矩和两路温度，避免逐字段重复请求。MIT的PMAX/VMAX/TMAX必须与电机端对应，映射预设及左J4的TMAX十倍配置错误案例见[根目录说明](../README.md#mit-映射参数)。

## 标定与CLI

主程序默认 `calibration_format: lerobot`，从官方目录读取每侧8电机的零点记录：

| 设备 | 主程序ID | 默认目录 | 文件名 |
|---|---|---|---|
| 从臂 | `my_openarm_follower` | `~/.cache/huggingface/lerobot/calibration/robots/openarm_follower/` | `my_openarm_follower_left.json`、`my_openarm_follower_right.json` |
| 主臂 | `my_openarm_leader` | `~/.cache/huggingface/lerobot/calibration/teleoperators/openarm_leader/` | `my_openarm_leader_left.json`、`my_openarm_leader_right.json` |

目录随LeRobot的 `HF_LEROBOT_CALIBRATION` 设置变化，也可用 `calibration_dir` 显式覆盖。单侧运行同样读取 `<id>_<side>.json`，只要求所选侧文件存在。双臂官方标定的ID填表中的基础名；分侧调用官方单臂标定时，ID分别加 `_left`、`_right`。

官方JSON不测方向或真实限位，主程序只读取零点记录及核对电机ID，继续使用配置中的SI方向、偏置和URDF/配置限位；不会套用JSON的默认±90°范围。普通连接不设零，旧的未分侧文件不会自动充当双臂记录。

已有有效标定且电机零点未变化时，不需要每次运行重新标零。原生 `write_calibration()`只缓存标定数据，不会根据JSON恢复硬件零点；`is_calibrated`也不能证明当前机械姿态与URDF一致。重新上电后在已知姿态核对反馈即可；若零点不对应、换电机、重装或误设零，再用显式标定入口重新建立对应关系。

```bash
lerobot-calibrate --robot.type=bi_openarm_follower --robot.id=my_openarm_follower \
    --robot.left_arm_config.port=can0 --robot.left_arm_config.side=left \
    --robot.right_arm_config.port=can1 --robot.right_arm_config.side=right
lerobot-teleoperate --config_path=实际遥操配置.yaml
lerobot-record --config_path=实际录制配置.yaml
```

主臂使用 `bi_openarm_leader`、`--teleop.id=my_openarm_leader`，接口按主臂实际接线填写。官方标定会实际设零，须按提示摆好零姿态。

旧SI流程仍可通过 `calibration_format: si` 使用：本插件交互采集零位、方向和端点，保存 `<id>.json`；`.pending`表示未完成。`configs/calibrate_left.yaml`保留此模式。官方格式模式不通过本插件写文件，以免覆盖官方记录。

`configs/teleoperate.yaml`、`configs/record.yaml`是显式SI模式的模拟配置，只通过下面的测试入口注册模拟电机和相机：

```bash
python lerobot_openapplearm/tests/check_hardware.py --mock-flow
```

## 相机与数据

使用LeRobot相机工厂，支持OpenCV RGB和RealSense RGB/深度。硬件配置填写实际设备号或RealSense序列号；模拟流程验证三路RGB录制和PyAV回读。

## 数据采集、训练与部署

本项目通过可安装的 `lerobot_robot_openapplearm` 和 `lerobot_teleoperator_openapplearm` 包接入官方工厂。机器人继承 `Robot`，主臂继承 `Teleoperator`；实现连接、特征、观测和动作接口。硬件通信留在插件中，采集和部署使用LeRobot原生CLI及处理器，不另写数据格式或策略控制循环。

双臂默认状态和位置动作均为16维（含两只夹爪），关节单位为rad；相机通过特征接口加入观测。`send_action()` 返回传给驱动的裁剪后位置目标，便于官方部署保留正确的目标；这不代表实测位置或电机ACK。

官方遥操、录制和部署都通过同一Robot后台循环保持重力补偿。录制器的安装补丁仅对声明支持重力补偿的机器人处理空主臂动作：保持最后目标并跳过该帧，不把保持目标当作新的示教动作。数据仍为官方格式；缺信号时段不计为有效示教样本。

在仓库根目录按官方流程执行，配置中的接口、相机和数据集名使用实际值：

```bash
lerobot-record --config_path=实际录制配置.yaml
lerobot-train --dataset.repo_id=YOUR_USER/YOUR_DATASET --policy.type=act \
    --policy.push_to_hub=false --job_name=openapplearm_act \
    --output_dir=outputs/train/openapplearm_act
lerobot-rollout --config_path=lerobot_openapplearm/policies/act.yaml
```

`policies/act.yaml`、`diffusion.yaml`、`smolvla.yaml`为官方部署入口的示例，使用上述官方标定路径和各自训练输出目录。部署时保留完整 `pretrained_model` 目录及其预/后处理器；关节集合、动作顺序、单位、相机名称和任务描述须与训练数据对应。示例默认不允许运动，使用前填写与训练一致的 `robot.cameras` 和实机配置。

离线检查覆盖驱动与标定回归、主臂信号中断/恢复、持续重力补偿和官方遥操/录制循环。此前也已验证原生采集（三路RGB、2段18帧）、小型ACT单步训练、检查点/处理器保存和原生rollout。该模型仅用于验证流程，未验证任务效果或实机部署。

当前重力补偿默认全量g(q)、Kp0/Kd0.2、不缓升，保留角度软限位，已取消预测速度超限退出。2026-12-05用户确认左J4的TMAX映射参数高了10倍，校正后补偿恢复正常；软件没有通过翻转方向或削弱重力矩来规避该问题。
