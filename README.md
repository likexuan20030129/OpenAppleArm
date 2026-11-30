# OpenAppleArm / LeRobot 达妙控制

所有电机操作直接调用 LeRobot 0.7.0 的 `DamiaoMotorsBus` 公开 API，参考[达妙官方使用文档](https://huggingface.co/docs/lerobot/zh/damiao)。机器人插件、只读测试和摆动测试都使用这一条控制路径。电机已由用户在上位机配置为 MIT 模式；`write/sync_write("Goal_Position", ...)` 使用 LeRobot 原生 MIT 位置控制，Kp/Kd 通过其公开写接口设置，不改电机模式、超时或通信参数。

已删除项目自定义 SocketCAN 包装、报文编解码、寄存器探测、SDK 适配及安装脚本、旧模块回环程序。厂商原始资料和历史日志保留。相机、标定、遥操和录制仍通过 LeRobot 插件使用；旧自定义重力/力矩前馈控制已删除，当前公开位置接口发送速度 0、前馈力矩 0。

## 环境和接口

```bash
cd /home/likexuan/Documents/02-OpenAppleArm_Code
source .venv/bin/activate
```

新环境用 `./setup_environment.sh` 安装。Python 3.12，依赖固定在 `requirements.txt`。当前 Dual 1004 固件及接线保持不变：`can0` 左臂、`can1` 右臂，CAN-FD 1M/5M。需要重新配置接口时，在系统终端运行文档给出的命令：

```bash
lerobot-setup-can --mode=setup --interfaces=can0,can1
```

不再使用原 `setup_socketcan.sh`，不强制自定义采样点、BRS 或内核驱动补丁。用户已确认所有电机通过 LeRobot 自带测试；旧无回复记录仅是历史。

## 启动测试

两臂只读，默认各读取 ID1–8 三轮：

```bash
python /home/likexuan/Documents/damiao_motor_tests/motor_test.py --mode read --side both
```

单电机只读，例如右臂 ID6：

```bash
python /home/likexuan/Documents/damiao_motor_tests/motor_test.py --mode read --side right --id 6
```

双臂摆动，启动器固定使用本项目 `.venv` 并记录日志：

```bash
/home/likexuan/Documents/damiao_motor_tests/run_both_arms_wiggle.sh
```

摆动前支撑好两臂。程序先完成两侧 ID1–7 只读预检，再按左臂→右臂、ID1→7 逐关节使能、摆动、发送回起点目标、失能；ID8 不动作。测试增益、幅度、周期保存在 `arm_wiggle_config.json`；J4 仅朝原始反馈角增加的方向运动。单臂测试用 `motor_test.py --mode wiggle --side left` 或 `--side right`。Ctrl+C 会尝试失能当前关节；清理失败会明确报错。

2026-11-30按用户要求，测试 Kp/Kd 统一提高20%，删除回起点误差超过0.5°和实际摆幅不足25%的验收检查。程序按时间完成轨迹，打印实际偏差/摆幅供人工观察后继续。温度、速度、异常位移和J4正向边界检查保留。此次调整的14项离线检查通过；新增益尚未运行实机运动验证。

只读使用 `connect(handshake=False)`、`read(...)`、`disconnect(disable_torque=False)`，不发送使能、目标或设零命令。LeRobot 默认 `connect()` 握手及官方 CLI 的 `--mode=test` 会发送使能，不能将它们当作纯只读入口。公开 API 不提供硬件使能位或参数寄存器读回；本项目只报告收到遥测、已调用失能命令，不声称验证了硬件失能状态。

## 插件与验证

[插件说明](lerobot_openapplearm/README.md)包含标定、相机和 CLI 示例。独立测试使用原始电机角度（度）；插件对外维持标定后的弧度和 N·m，在 API 边界转换单位。

```bash
python -m unittest discover -s lerobot_openapplearm/tests -v
python -m unittest discover -s /home/likexuan/Documents/damiao_motor_tests -v
python lerobot_openapplearm/tests/check_hardware.py --mock-flow
python -m pip check
```

模拟设备仅在测试入口显式注册，实机错误不会回退模拟。模拟通过不代表实机运动或负载验证。

本轮验证（2026-11-30）：31项离线检查、pip check及原生CLI模拟标定/遥操/三路RGB录制回读通过（2个episode、18帧）。新只读程序真实读取 can0/can1 各 ID1–8 全部成功，共16台；未执行实机运动、设零、参数写入或接口/驱动修改。
