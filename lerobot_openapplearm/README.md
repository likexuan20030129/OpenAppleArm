# OpenAppleArm LeRobot 插件

机器人类型为 `openapplearm`，主臂类型为 `openapplearm_leader`。电机使用LeRobot公开API及本项目的[MIT接口扩展](../patches/README.md)；重力补偿和环境安装见[根目录说明](../README.md)。

## 接口与配置

- 插件使用关节rad、rad/s、N·m，原生达妙API使用电机度、度/秒、N·m，方向和偏置由 `motor_bus.py` 转换。
- `MotorBus.write_positions(..., velocities=..., torques=...)` 和 `robot.send_action(..., velocities=..., torques=...)`支持位置控制叠加前馈。
- `MotorBus.write_mit({joint: (kp, kd, q, dq, tau)})`发送完整MIT命令。额外前馈不会自动成为录制数据的动作特征。
- 默认从臂ID1/2为dm8009、3/4为dm4340、5–8为dm4310，主臂为dmh3510；反馈ID=0x10+ID。

`configs/hardware.example.yaml`为硬件配置示例，默认 `allow_motion: false`。运动配置需填写实际接口、坐标和相机设备，并显式允许运动。

只读连接使用 `connect(handshake=False)`，退出使用 `disconnect(disable_torque=False)`。原生批量读取丢包时可能返回缓存，不能据此判断全部电机通信通过；公开API没有硬件使能位或电机采样时间。

## 标定与CLI

本插件的交互标定逐关节执行硬件设零、方向确认和端点采集，完成后保存SI标定；`.pending`表示未完成。此前实机流程未完整结束，不能把未保存的数据当成有效标定。

```bash
lerobot-calibrate --robot.type=openapplearm --robot.id=follower_left --robot.buses='{"left":{"channel":"can0","allow_motion":true}}'
lerobot-teleoperate --config_path=实际遥操配置.yaml
lerobot-record --config_path=实际录制配置.yaml
```

官方 `openarm_follower` 标定与本插件的SI标定格式不同：它设零后保存固定方向/范围字段，不会自动测得真实方向和软件限位。普通连接、只读和重力补偿不设零。

`configs/teleoperate.yaml`、`configs/record.yaml`是模拟配置，只通过下面的测试入口注册模拟电机和相机：

```bash
python lerobot_openapplearm/tests/check_hardware.py --mock-flow
```

## 相机与数据

使用LeRobot相机工厂，支持OpenCV RGB和RealSense RGB/深度。硬件配置填写实际设备号或RealSense序列号；模拟流程验证三路RGB录制和PyAV回读。

当前重力补偿默认全量g(q)、Kp0/Kd0.2、不缓升，保留角度软限位，已取消预测速度超限退出。用户实测右臂正常，左J4自行弯曲的问题仍待确认；没有完成当前版本的实机运动验收。
