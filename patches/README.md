# LeRobot 达妙接口扩展

`lerobot-0.7.0-damiao-mit.patch`增量扩展LeRobot 0.7.0的 `damiao.py`，继续使用原MIT编码、型号量程和SocketCAN收发。`setup_environment.sh`自动应用补丁，原源码备份为 `damiao.py.before_openapplearm_mit`。

手动重装LeRobot后，在仓库根目录重新应用：

```bash
python scripts/apply_lerobot_mit_patch.py
```

脚本检查版本，已应用时不重复修改，源码不匹配时报告错误供合并。

## 控制API

```python
bus.write("Goal_Position", "joint_1", 30.0, velocity=0.0, torque=1.2)
bus.sync_write("Goal_Position", {"joint_1": 30.0}, torques={"joint_1": 1.2})

bus.write_mit("joint_1", kp=0.0, kd=0.2,
              position_degrees=30.0, velocity_deg_per_sec=0.0, torque=1.2)
bus.sync_write_mit({"joint_1": (0.0, 0.2, 30.0, 0.0, 1.2)})
```

MIT五元组顺序为Kp、Kd、位置度、速度度/秒、前馈N·m；增益单位为N·m/rad和N·m·s/rad。旧位置调用保持兼容，未传入的速度/前馈每次默认为0。完整MIT命令的增益不改写 `write("Kp"/"Kd")` 保存的设置。

接口不自动使能、设零或写固件参数。编码仍按型号量程截断；批量返回不代表每台电机已回复。

## 读取API

```python
position = bus.read("Present_Position", "joint_1", timeout=0.35, fresh=True)
```

`timeout`单位秒，默认仍为1ms；每次发送一个请求并等待。`fresh`默认False，开启时先清空socket中已排队帧，并忽略主机接收时间早于请求的帧。它用于同步单控制器，不提供电机侧采样时间或协议序号确认。

插件上层接口使用关节rad、rad/s、N·m，详见[插件说明](../lerobot_openapplearm/README.md)。
