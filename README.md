# OpenAppleArm / LeRobot

基于 LeRobot 达妙驱动和 Linux SocketCAN 的机械臂插件，支持位置/MIT控制、Pinocchio重力补偿、相机、遥操和录制。

## 安装与接口

在仓库根目录执行：

```bash
./setup_environment.sh
source .venv/bin/activate
```

环境固定为Python 3.12、LeRobot 0.7.0、python-can 4.6.1、Pinocchio 4.0.0。安装脚本会应用[达妙MIT接口补丁](patches/README.md)，保留并备份原驱动源码。

当前Dual模块由用户确认使用1004固件，can0接左臂、can1接右臂。接口需要配置时，在系统终端执行：

```bash
lerobot-setup-can --mode=setup --interfaces=can0,can1
```

使用CAN-FD仲裁1M/数据5M；电机已在上位机配置MIT模式，程序不改电机通信参数。

## 重力补偿

```bash
# 离线计算，不打开CAN
python -m lerobot_robot_openapplearm.gravity_compensation --offline --side left

# 只读实际姿态和计划力矩，不使能
python -m lerobot_robot_openapplearm.gravity_compensation --inspect --side left

# 实机控制：使能左臂ID1–7，Ctrl+C退出并尝试失能
python -m lerobot_robot_openapplearm.gravity_compensation --side left
```

默认Kp=0、Kd=0.2、全量前馈g(q)、请求100Hz、不缓升；左右臂使用相同默认参数。`--side right/both`选择右臂/双臂，`--duration 10`运行10秒，`--kp 5`叠加启动姿态保持。夹爪ID8不读取、不动作，模型夹爪角默认为0。

[gravity_settings.json](lerobot_openapplearm/lerobot_robot_openapplearm/lerobot_robot_openapplearm/gravity_settings.json)默认为空。`--joint-settings`可覆盖每关节增益、方向、偏置和限位；`--calibration`读取本插件SI标定文件。默认URDF保留OpenArm V2的质量、质心和惯量；其他参数见 `--help`。

程序保留角度软限位：J4默认约0–140°，边界内5°逐渐削弱向外前馈，越界超过0.5°退出。预测速度超限退出已取消。软限位受循环时延影响，不是机械止挡；前馈上限不包括电机内部PD项或实测总力矩。

读取通过公开 `read(timeout=.35, fresh=True)` 请求反馈；日志显示最终坐标映射、模型力矩、请求力矩和限位状态。请求力矩不等于实测输出，fresh也不提供电机侧采样时间或协议序号确认。

## 插件与标定

[插件说明](lerobot_openapplearm/README.md)包含API、标定、相机及CLI入口。插件对外使用rad、rad/s、N·m，原生电机API使用度、度/秒、N·m。

官方OpenArm标定完成硬件设零，但不会测量每个关节的方向和实际端点；默认±90°字段不是实测软限位，也不能直接作为本插件的SI标定文件。运动所需的坐标映射和范围须与实际装配匹配。

## 当前调试状态

- 用户报告两臂通信通过、官方双臂标定完成，右臂重力补偿正常。
- 左J4仍有自行正向弯曲问题，根因待查。手动按URDF正向弯曲时反馈为+24.2066°，程序保持direction=+1。
- 当前代码使用全量补偿、无左臂特殊倍率、无预测速度退出；该版本尚未完成实机运动验收。
- 离线回归、虚拟CAN、只读预览及模拟录制回读已验证；这些结果不代表左J4问题已经解决。

## 验证

```bash
python -m unittest discover -s lerobot_openapplearm/tests -v
python lerobot_openapplearm/tests/check_hardware.py --mock-flow
python -m pip check
```

模拟入口显式注册测试设备，不回退替代实机。TorchCodec需要系统FFmpeg共享库；模拟视频回读使用PyAV。

本机独立电机工具位于 `/home/likexuan/Documents/damiao_motor_tests/`，不随本仓库分发：`motor_test.py --mode read --side both`只读两侧ID1–8，`run_both_arms_wiggle.sh`先完成预检，再先左后右逐关节摆动。独立工具中的 `gravity_compensation.py` 是上述模块的启动入口。
