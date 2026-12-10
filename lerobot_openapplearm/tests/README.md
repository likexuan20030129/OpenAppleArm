# 假主臂数采测试

`record_with_fake_leader.py` 使用现有 `OpenAppleArmRobot` 从臂插件、官方工厂和 `lerobot_record.record()`，只将主臂换成测试目录中的软件 `ConstantLeader`。不需要连接主臂，也不改变生产插件或电机驱动。

默认从臂为 `my_openarm_follower`，读取官方 `<id>_left/right.json`；左 `can0`、右 `can1`，CAN-FD 1M/5M。ID1–2 为 dm8009、3–4 为 dm4340、5–8 为 dm4310，反馈 ID 为 0x10+ID。16 维位置动作包含两只夹爪，单位 rad。方向、偏置、限位、Kp/Kd 和目标跳变检查直接使用当前生产配置默认值。测试不自动标定或设零。

如果实际数采配置覆盖了方向、偏置、限位、增益、总线或相机，使用 `--robot-config=/绝对路径/实际配置.yaml` 直接复用其 `robot` 段。其余录制与主臂字段被忽略。测试仅将运行副本中的 `allow_motion` 改为 true，不改原配置文件。

## 运行

在仓库根目录使用 `.venv/bin/python`。默认仅打印计划，不连接硬件：

```bash
.venv/bin/python lerobot_openapplearm/tests/record_with_fake_leader.py
```

先做全模拟验证，明确替换电机传输和相机，关节配置与实机一致：

```bash
.venv/bin/python lerobot_openapplearm/tests/record_with_fake_leader.py --mock --run --target zero --duration 2
```

实机：保持启动时读取的从臂姿态，录制一段 10 秒、请求 30 Hz 的数据：

```bash
.venv/bin/python lerobot_openapplearm/tests/record_with_fake_leader.py --run --target current --duration 10
```

实机：发送全零位置目标并录制：

```bash
.venv/bin/python lerobot_openapplearm/tests/record_with_fake_leader.py --run --target zero --duration 10
```

仅录制两只手腕相机，仍控制和记录原有 16 个关节：

```bash
.venv/bin/python lerobot_openapplearm/tests/record_with_fake_leader.py --run --target current --duration 10 --cameras left_wrist right_wrist
```

`--cameras` 明确选择相机，不会自动排除发生错误的设备；未指定时仍使用配置中的全部三路相机。

`--run` 会使能配置中的所有从臂电机，包括 ID8 夹爪，并发送位置控制指令。测试先只读检查标定和当前姿态；若到零位的跳变量超过现有 `max_target_step_rad=0.25`，在使能前报错，不自动移动到零位或放宽限制。默认 `current` 将启动姿态锁存为固定假目标，仍然是有 Kp 的姿态保持，不是自由拖动模式。正式连接后生产插件仍会再次检查位置和目标跳变。

缺少某侧标定文件时，测试在打开 CAN 前报出该侧缺失路径。旧的 `<id>.json` 没有左右身份，不能自动代替 `<id>_left/right.json`；应先核实旧记录所属侧并恢复正确文件，或显式执行官方标定。重新标定会设置硬件零点，测试本身不会执行该操作。

只读姿态预检同时采用生产连接/使能的一个位置量化步长容差，比运行中观测的0.5°容差严格。例如J4约−0.40°时会在使能前报出具体读数，需支撑机械臂并将姿态调整到限位内；不绕过检查或自动设零。

默认使用主程序的持续重力补偿：有假主臂动作时Kp=5、Kd=0.2、目标速度0，并叠加全量g(q)。假主臂持续发送固定目标，因此仍是姿态保持；真实主臂静止或缺少新数据时也保持最后有效目标、原增益和重力补偿，不自动切换模式或使能状态。不应同时运行独立重力控制程序来写同一批电机。异常和退出沿用从臂插件的失能及清理路径。

`test_persistent_gravity.py`包含阻塞反馈读的并发回归：观测应能读取上一份完整且未过期的快照；反馈读取期间正常断开不应触发控制故障；同时发生的真实反馈错误仍须报告。所有这些回归使用显式mock，并阻止打开物理CAN。

用户于2026-12-05确认原左右图像标签反了，已交换映射。2026-12-10重接后再次与先前确认的视频画面对照，当前以`/dev/v4l/by-path/`固定物理端口：左手腕为`pci-0000:00:14.0-usb-0:8.2:1.0-video-index0`，右手腕为`pci-0000:00:14.0-usb-0:8.3:1.0-video-index0`；D435i固定SDK序列号`134722070149`。物理插口更换后仍需核对左右图像。

三个相机 RGB 默认统一为640×480、请求30 FPS（2026-12-10按用户要求调整）。两个手腕使用相机端MJPEG压缩降低USB带宽；数据集默认请求30 Hz，H.264保存使用CRF23。OpenCV像素处理默认1线程，减少多路相机处理时的线程争用，可用`--opencv-threads`显式调整。相机协商的FPS不等于实测新帧频率，需结合独立取流结果与录制循环统计判断。

D435i于2026-12-06重新连接为USB3（5000 Mbps）后曾恢复取流；当前默认640×480、30 FPS、RGB开启、深度关闭，重新接线后须再次检查连接速度和取流。全三路录制可用`--cameras left_wrist right_wrist front`，不传`--cameras`也会使用全部配置相机。机械臂参数不因画质变化而改变；相机失败会报错，不回退模拟。

`check_camera_capture.py` 可独立检查相机，不创建机器人或打开 CAN。默认只检查 D435i；添加 `--camera left_wrist right_wrist --opencv-threads 1`检查两只手腕，`--camera all`检查三路。每路独立读取，报告协商格式与主机收到新帧的频率。该入口只尝试连接一次，不执行 RealSense 自动硬件重置。若 D435i 即使单独以低画质运行也没有首帧，应先断开其 USB 供电后重新插好，再验证相机，避免反复启动带电机的录制流程。

## 输出与验收

默认输出到仓库内 `OpenAppleArm_Dataset/fake_leader_<时间>/`，可用 `--output-root=/绝对路径/新的目录` 指定，不覆盖已有目录：

- `dataset/`：原生 LeRobot 元数据、Parquet、MP4；不会上传 Hub。
- `record_config.yaml`：展开的机器人配置、假目标和官方录制配置。
- `test_report.json`：启动姿态、假目标、运行结果和数据集回读结果。

录制后用 `LeRobotDataset` 回读动作、实测位置及三路 RGB 首尾帧，检查形状、关节顺序、有限值和固定假目标。`--fps` 是请求采样率，实际循环耗时由官方录制器输出；数据集时间戳不等于相机硬件同步。`action` 为软件假主臂生成的位置目标，`observation.state` 为从臂读取的位置，二者都不是指令 ACK。驱动会对极限边界目标保留原有微小内缩处理，因此全零动作中的 J4/夹爪目标不保证以精确 0 rad 提交到驱动。该数据集用于验证数采链路，不是人工遥操示教。
