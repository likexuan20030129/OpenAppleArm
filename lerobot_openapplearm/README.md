# OpenAppleArm LeRobot 插件

电机使用[LeRobot 达妙文档](https://huggingface.co/docs/lerobot/zh/damiao)中的 `Motor`、`DamiaoMotorsBus`、`read`、`write/sync_write`、`enable_torque/disable_torque`。不派生或修改原生总线，不访问私有方法、缓存或 CAN 句柄。LeRobot 负责 SocketCAN 连接和 MIT 编解码；应用层只保留关节名称、标定、度/弧度转换、限位及动作检查。

电机在上位机中已配置为 MIT 模式。原生 `Goal_Position` 写入就是 MIT 位置控制，Kp/Kd 由公开 API 设置，目标速度和前馈力矩均为 0；不再提供旧自定义重力补偿和力矩前馈路径。实时动作现在由 `send_action()` 同步发送，不再有自定义后台 MIT 线程。

## 环境

```bash
cd /home/likexuan/Documents/02-OpenAppleArm_Code
source .venv/bin/activate
# 仅在接口需要重新配置时运行：
lerobot-setup-can --mode=setup --interfaces=can0,can1
```

Python 3.12、LeRobot 0.7.0。默认左臂 `can0`、右臂 `can1`，1M/5M CAN-FD。`configs/hardware.example.yaml` 包含单臂硬件及三路相机配置，默认 `allow_motion: false`。硬件控制须显式允许运动并完成真实标定。不能拿模拟标定驱动实机。

从臂默认 ID1/2=`dm8009`、ID3/4=`dm4340`、ID5–8=`dm4310`，反馈 ID=`0x10+ID`；主臂为 `dmh3510`。型号和关节方向以实际硬件与标定为准。新增模块后重新核对接口映射。

## 只读与运动

机器人和主臂连接均调用 `connect(handshake=False)`，避免原生默认握手使能所有电机。普通退出只对本程序发起过使能的电机调用 `disable_torque()`，然后 `disconnect(disable_torque=False)`。纯只读退出不写电机。

`read("Present_Position", name)` 用于通信通过/失败判断，本机实现无回复时会抛异常；原生批量读取丢包可能返回缓存，因此不以它作为只读测试成功的依据。公开 API 不提供硬件使能位、故障位、协议参数寄存器或采样时间戳。本项目不会补写原始报文获得这些字段，也不会将主机读取结束时间说成电机采样时间。

独立只读及摆动入口见[根目录说明](../README.md)。插件只读检查：

```bash
python lerobot_openapplearm/tests/check_hardware.py --backend socketcan --side left
```

读取所选侧全部 ID1–8；单电机检查使用独立 `motor_test.py`。

## 标定与原生 CLI

配置中的 `channel` 为 Linux 接口名。实际运动配置需将选中总线 `allow_motion` 改为 `true`，填写实际相机设备，分别保存主臂和从臂配置。标定是显式操作：支撑机械臂，按提示逐个执行硬件设零、方向确认和手动端点采集。普通连接、只读及摆动测试不设零。

```bash
lerobot-calibrate --robot.type=openapplearm --robot.id=follower_left --robot.buses='{"left":{"channel":"can0","allow_motion":true}}'
```

配置文件采用 LeRobot 原生结构：

```bash
lerobot-teleoperate --config_path=/绝对路径/实际遥操配置.yaml
lerobot-record --config_path=/绝对路径/实际录制配置.yaml
```

`configs/teleoperate.yaml` 与 `configs/record.yaml` 是**模拟配置**。仅以下测试入口会注册模拟电机 API 和相机；实机路径不安装任何替代传输，也不回退模拟：

```bash
python lerobot_openapplearm/tests/check_hardware.py --mock-flow
```

机器人特征和标定位置使用 rad，速度使用 rad/s，力矩使用 N·m；LeRobot 电机 API 的位置/速度使用度，转换仅发生在 `motor_bus.py`。`send_action()` 检查全部关节的范围和单步变化，反馈或发送出错后停止继续控制并尝试失能本程序控制的电机。

## 相机与数据

OpenCV RGB 和 RealSense RGB/深度继续使用 LeRobot 相机工厂，默认录制三路 RGB。RealSense 使用 `intelrealsense` 和实际 `serial_number_or_name`，不涉及电机通信。深度输出仅在启用深度的相机上提供。

测试视频回读使用 PyAV；TorchCodec 还需要系统 FFmpeg 共享库。依赖安装统一用根目录 `setup_environment.sh` 和 `requirements.txt`。
