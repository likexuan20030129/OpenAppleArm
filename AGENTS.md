# 电机控制约定

## 当前要求（2026-11-30，覆盖所有旧实现和历史约定）

- 用户已确认全部电机通过 LeRobot 自带测试，并明确要求所有电机控制、只读和摆动程序严格使用 https://huggingface.co/docs/lerobot/zh/damiao 的公开 API。电机已在上位机配置 MIT 模式，继续使用 MIT，不写模式、超时、通信参数或自动设零。
- 本项目调用原生 `Motor`、`DamiaoMotorsBus`、`read`、`write/sync_write`、`enable_torque/disable_torque`。`Goal_Position` 是本机 LeRobot 原生 MIT 位置控制；Kp/Kd 通过公开 API 设置，速度目标与前馈力矩为0。不得调用私有 MIT/编解码方法、访问内部缓存、替换 CAN 句柄、继承驱动或自行发送报文。
- 已删除自定义 `_socketcan.py`、`_damiao_codec.py`、旧原始寄存器探测/回环程序、SDK 适配/安装脚本，以及依赖私有 MIT 方法的重力/力矩前馈路径。厂商原始资料、固件、DMTool 和历史日志保留。不要恢复已删除的代码以满足历史测试。
- 环境 Python3.12、LeRobot0.7.0、python-can4.6.1，统一入口 `requirements.txt` 和 `setup_environment.sh`。实机只使用 SocketCAN；mock 必须由测试入口显式注册，不因实机失败而回退。
- 当前模块为用户确认已刷入 Dual 专用1004固件的双路模块。硬件不变，can0=物理CAN1左臂，can1=物理CAN2右臂。新增模块或接口名变化须核对映射。
- 接口按官方命令 `lerobot-setup-can --mode=setup --interfaces=can0,can1` 配置1M/5M CAN-FD。不再使用原 `setup_socketcan.sh`，不附加自定义采样点/BRS/socket 选项，不修改已安装的 LeRobot 或内核驱动。
- 用户所有官方测试已通过；本轮新只读程序也通过真实 can0/can1 各 ID1–8 的5字段遥测，共16台。旧10:17无回复及端点不匹配记录只代表当时状态，不应当作当前故障。当前控制链路不依赖项目临时驱动补丁。

## 入口与单位

- 独立测试 `/home/likexuan/Documents/damiao_motor_tests/motor_test.py`，默认 `--mode read --side both`，每侧 ID1–8；单电机用 `--side right --id 6` 等。原 `verify_dual_canfd.py` 和旧参数已删除。
- 双臂摆动启动器 `/home/likexuan/Documents/damiao_motor_tests/run_both_arms_wiggle.sh` 固定项目 `.venv`，保留日志和失败码。先完成两侧 ID1–7 只读预检，然后先左后右、按 ID1→7 逐关节使能/运动/失能，ID8不动作。没有自动执行实机运动。
- 独立测试保持原始电机角度（度），两臂方向相同，不自动镜像。J4 始终只朝原始反馈角增加方向运动，末尾发送起点目标。用户最新要求删除“25%最低摆幅”和“回起点误差0.5°”两项验收；按时间完成轨迹，打印实际偏差和摆幅供用户观察后继续，不恢复这两项停止条件。异常位移/温度/速度和J4正向边界检查保留。
- 用户要求增大测试控制增益，2026-11-30将原测试Kp/Kd统一提高20%。`arm_wiggle_config.json` 当前 Kp=[84,84,84,108,12,12,12]、Kd=[3.3,3,2.4,3,.84,.72,.6]，幅度=[2,2,5,5,5,5,5]度、周期=[4,4,8,8,8,8,8]秒、默认2轮、零前馈。这是本机调整，不说成官方默认；新增益尚未做实机运动验证。
- 从臂默认型号 ID1/2 dm8009、3/4 dm4340、5–8 dm4310，主臂 dmh3510；反馈ID=0x10+ID。型号以真实电机为准，不把扫描通过当成型号验证。
- 插件对外保持 rad、rad/s、N·m 和原标定/关节限制；`motor_bus.py` 仅转换单位和执行应用权限/范围检查。相机及录制使用 LeRobot 工厂和 CLI。

## 公开接口的边界

- LeRobot 默认 `connect()` 握手会使能电机，官方 CLI 的 test/speed 也会使能。纯只读必须 `connect(handshake=False)`，读取后 `disconnect(disable_torque=False)`，不得在退出时对只读总线发送失能或其他写入。
- 使用 `read()` 的返回/异常判断单电机通信；本机 `sync_read/sync_read_all_states` 丢包可能复用缓存，不以批量缓存值当成功依据。不得为解决这个限制自行访问或改写私有字段。
- 公开接口不提供使能位、故障位、CTRL_MODE/CAN_BR/量程寄存器或硬件采样时间戳。零增益目标预置后的普通读回不能说成预置ACK或失能状态确认；调用失能加位置读回只能说明失能命令已发且通信有回复。所有说明必须保持这个边界。
- 控制异常时尝试通过公开 `disable_torque()` 清理本程序发起使能的关节；清理失败明确报错。不自动重复使能、加力、扩大幅度、写参数或忽略限位。标定设零只在用户明确启动交互标定时调用公开 `set_zero_position()`。
- 运动需要支撑两臂。离线与模拟通过不代表实机负载/运动验证。

## 本轮验证

- 31项公开 API/应用行为离线检查通过（插件18、独立13），pip check通过。
- 随后本次增益/验收条件调整的14项独立离线检查通过，覆盖未运动和回起点误差1°仍继续、顺序执行和失能清理。未自动执行实机动作。
- 原生 CLI 全模拟标定、遥操、三路RGB录制及PyAV回读通过：2个episode、18帧。模拟电机是测试专用公开API替身，不实现原始CAN协议，不替换实机后端。
- 实机只读16台均通过，未使能、运动、设零、写电机参数或更改接口/驱动。真实摆动尚未执行。
- 历史详细记录备份在 `/tmp/openapplearm-public-api-20261130/original-AGENTS.md`；不再将其中旧SDK/自定义协议要求应用于当前工程。

## 资料

- 优先参考本地 `/home/likexuan/Documents/达妙电机资料/` 与 LeRobot 官方文档；自行编写的测试位于 `/home/likexuan/Documents/damiao_motor_tests/`。旧 Windows 数字前缀路径不是当前查找入口。
- 区分文档规定、本机库行为、用户确认、历史实测与待验证推断；不盲目刷固件或重载驱动。不要改动厂商原始 SDK/固件资料。
