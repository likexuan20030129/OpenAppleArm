# LeRobot 达妙接口与主臂配置

`lerobot-0.7.0-damiao-mit.patch`增量扩展LeRobot 0.7.0的 `damiao.py`，继续使用原MIT编码、型号量程和SocketCAN收发。`setup_environment.sh`自动应用补丁，原源码备份为 `damiao.py.before_openapplearm_mit`。

手动重装LeRobot后，在仓库根目录重新应用：

```bash
python scripts/apply_lerobot_mit_patch.py
```

脚本检查版本，已应用时不重复修改，源码不匹配时报告错误供合并。

`lerobot-0.7.0-damiao-feedback.patch`接续MIT补丁，增加完整反馈的公开入口。安装脚本支持从原生版本或已应用旧MIT补丁的版本升级，追加修改前备份为`damiao.py.before_openapplearm_feedback`；原始备份继续保留。

## 官方主臂配置

`lerobot-0.7.0-openarm-leader-dmh3510.patch` 将原生 `OpenArmLeaderConfigBase` 的ID1–8（含夹爪）默认型号全部改为 `dmh3510`，保留发送ID1–8和反馈ID0x11–0x18。单臂 `openarm_leader` 和双臂 `bi_openarm_leader` 均使用此配置，从臂配置不变。

上述脚本同时应用此补丁，备份为 `config_openarm_leader.py.before_openapplearm_dmh3510`。标定仍是设零及保存默认字段，不测方向或实际限位。主臂CAN接口须填写实际接线，不能直接使用本机从臂的can0/can1。

## 连接与显式标定

`lerobot-0.7.0-openarm-leader-connect.patch` 去掉主臂连接后的自动设零；它与 `lerobot-0.7.0-openarm-follower-connect.patch` 同时去掉连接时的自动标定。各单臂默认在自身总线连接前检查标定，缺少时提示运行 `lerobot-calibrate`；已有标定时普通连接保留硬件零点。双臂逐臂应用相同逻辑。

标定CLI使用 `connect(calibrate=False)` 后显式调用 `calibrate()`，仍可确认姿态后设零、保存文件；复用旧文件不会重新设零。连接的使能/配置流程仍沿用原生实现，不等于只读连接。

安装脚本自动应用这两个补丁，原文件分别备份为 `openarm_leader.py.before_openapplearm_connect` 和 `openarm_follower.py.before_openapplearm_connect`。

## 无主臂信号的录制

`lerobot-0.7.0-record-no-leader.patch`让官方录制器对声明 `supports_gravity_compensation` 的Robot处理空主臂动作：调用 `send_action({})`保持最后有效目标及重力补偿，并复用原有跳帧/计时分支，不记录缺失动作。其余机器人和有效动作的处理流程不变。安装脚本自动应用并备份为 `lerobot_record.py.before_openapplearm_no_leader`。遥操默认处理器保留空字典，无需修改官方遥操脚本。

## DMH3510 主臂标定与反馈

主臂插件默认使用经典 CAN 1 Mbps，并在连接时只读校验电机端 MIT 量程。DMH3510 的位置、速度、力矩编解码满量程为 ±359°、±280 rad/s、±0.454 N·m。批量读取只提交本周期得到完整反馈的动作。

用官方标定给每侧设零并存入 Flash 时，设置对应的 `save_to_flash=true`。确认零位后，LeRobot 先在失能状态下对齐并回读 P_MAX、T_MAX，校验 V_MAX，再设零、读回关节角度、逐台等待 Flash 回包。Flash 命令会保存电机当前的全部参数。

```bash
.venv/bin/lerobot-calibrate \
  --teleop.type=bi_openarm_leader --teleop.id=my_openarm_leader \
  --teleop.calibration_dir="$HOME/.cache/huggingface/lerobot/calibration/teleoperators/openarm_leader" \
  --teleop.left_arm_config.port=can0 --teleop.left_arm_config.use_can_fd=false \
  --teleop.right_arm_config.port=can1 --teleop.right_arm_config.use_can_fd=false \
  --teleop.left_arm_config.save_to_flash=true --teleop.right_arm_config.save_to_flash=true
```

遥操配置中，主臂总线的 `allow_motion: false` 使用被动批读。现场明确允许使能时，可将该主臂总线设为 `allow_motion: true`，在确认电机处于 MIT 模式后用零增益使能，约每 100 ms 发送一次 MIT 保持帧。主动模式发生故障时退出并尝试失能。

## 控制API

```python
bus.write("Goal_Position", "joint_1", 30.0, velocity=0.0, torque=1.2)
bus.sync_write("Goal_Position", {"joint_1": 30.0}, torques={"joint_1": 1.2})

bus.write_mit("joint_1", kp=0.0, kd=0.2,
              position_degrees=30.0, velocity_deg_per_sec=0.0, torque=1.2)
bus.sync_write_mit({"joint_1": (0.0, 0.2, 30.0, 0.0, 1.2)})

# 可选：返回本次MIT收发期间收到的完整反馈，不另发刷新请求。
state = bus.write_mit("joint_1", 0.0, 0.2, 30.0, torque=1.2, return_feedback=True)
states = bus.sync_write_mit({"joint_1": (0.0, 0.2, 30.0, 0.0, 1.2)}, return_feedback=True)
```

MIT五元组顺序为Kp、Kd、位置度、速度度/秒、前馈N·m；增益单位为N·m/rad和N·m·s/rad。旧位置调用保持兼容，未传入的速度/前馈每次默认为0。完整MIT命令的增益不改写 `write("Kp"/"Kd")` 保存的设置。

接口不自动使能、设零或写固件参数。编码仍按型号量程截断；批量返回不代表每台电机已回复。

默认仍返回None。开启`return_feedback`后，单电机返回完整状态或None，批量返回以电机名称为键的状态字典；缺失或损坏回包不填缓存。发送前清除已排队帧，并过滤主机时间早于本轮发送的帧；反馈不包含电机采样时间、序号或执行ACK。原有单/批量接收等待时间保持不变。

## 读取API

```python
position = bus.read("Present_Position", "joint_1", timeout=0.35, fresh=True)
state = bus.read_state("joint_1", timeout=0.35, fresh=True)
# 同一帧：position(度), velocity(度/秒), torque(N·m), temp_mos/temp_rotor(°C)
```

`timeout`单位秒，默认仍为1ms；每次发送一个请求并等待。`fresh`默认False，开启时先清空socket中已排队帧，并忽略主机接收时间早于请求的帧。它用于同步单控制器，不提供电机侧采样时间或协议序号确认。

`read_state()`一次取得五个字段，缺失/无效回包报错，不回退缓存。原生`sync_read_all_states()`也提供完整状态，但丢包时可能沿用缓存。力矩反馈依赖软件配置与实际电机的型号/量程一致，不能当作独立负载测量。

插件上层接口使用关节rad、rad/s、N·m，详见[插件说明](../lerobot_openapplearm/README.md)。
