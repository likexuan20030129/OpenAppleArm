# OpenAppleArm 开发约定

## 当前实现

- 环境：Python 3.12、LeRobot 0.7.0、python-can 4.6.1、Pinocchio 4.0.0。安装入口为 `setup_environment.sh` 和 `requirements.txt`。
- 实机通过 LeRobot `DamiaoMotorsBus` 公开 API 使用 SocketCAN。Dual 固件1004由用户确认，can0接左臂、can1接右臂，CAN-FD 1M/5M；更换设备后核对映射。
- `patches/lerobot-0.7.0-damiao-mit.patch`及后续`lerobot-0.7.0-damiao-feedback.patch`增量扩展位置写入、MIT五字段接口及完整反馈，安装时自动应用并分别备份原源码。应用层不调用私有方法、不替换CAN句柄、不自行编解码，不使用厂商SDK控制。
- 默认从臂ID1/2为dm8009、3/4为dm4340、5–8为dm4310，主臂为dmh3510；反馈ID为0x10+ID。型号、方向和偏置以实际硬件配置为准。
- 本机原生 `openarm_leader` 默认ID1–8全部改为dmh3510，`bi_openarm_leader`共享此默认配置；安装脚本应用本机补丁并备份原源码。
- 插件对外使用rad、rad/s、N·m；原生电机API使用度、度/秒、N·m。相机、标定、遥操和录制使用LeRobot插件接口。
- 主程序保持官方自定义硬件架构：安装式Robot/Teleoperator插件及官方工厂发现；采集、训练、部署使用lerobot-record/train/rollout和原生数据集/处理器。`send_action()` 返回裁剪后实际提交给驱动的位置目标，保持16维双臂位置动作（含夹爪）；不将其称为实测位置或ACK。
- 主程序默认 `calibration_format=lerobot`，从臂ID为my_openarm_follower、主臂ID为my_openarm_leader，读取官方robots/openarm_follower及teleoperators/openarm_leader目录中的 `<id>_left/right.json`。只采用零点记录、核对电机ID，保留配置中的SI方向/偏置/限位；旧SI模式须显式选择，模拟配置也显式使用SI。

## 控制约定

- 只读使用 `connect(handshake=False)` 和 `disconnect(disable_torque=False)`，不发送使能、MIT目标、失能或设零命令。原生默认握手及官方CAN测试会使能电机。
- 原生OpenArm主/从臂的普通 `connect()` 不自动标定或设零；各单臂缺少标定时默认在自身总线连接前报错，提示显式运行 `lerobot-calibrate`。`connect(calibrate=False)` 允许标定CLI先连接，设零仍由显式 `calibrate()` 执行；双臂逐臂应用该逻辑。
- 独立重力测试默认控制所选侧ID1–7：Kp=0、Kd=0.2、全量g(q)、请求100Hz、不缓升，左右臂没有单独缩放。`gravity_settings.json` 默认为空。
- 主程序默认启用持续重力线程，共用原有总线及锁、模型和前馈限位函数；首个有效动作前Kp0/Kd0.2，有位置动作后用配置Kp/Kd叠加g(q)。没有新动作或空动作保持最后目标、增益及可选速度/额外前馈，不自动切回纯重力模式或改变使能；主臂静止仍持续返回相同角度的有效动作。夹爪保持最后位置。显式断开和从臂故障仍停止并尝试失能，只读连接不启动线程。
- 主臂插件允许缺信号，返回空动作并每1秒只读重试，不生成假位置。官方record空动作补丁跳过缺失示教样本，由安装脚本应用并备份原源码；遥操、采集、部署仍走官方插件和CLI。不要同时运行独立重力测试和主程序控制同一总线。
- 保留角度软限位：边界内5°削弱向外前馈，越界超过0.5°退出并尝试失能；J4默认约0–140°。这不是机械止挡，前馈上限不等于总力矩上限。
- 预测速度超限退出及 `--max-speed` 已取消，不要恢复。非零缓升或单关节参数覆盖只在用户显式选择时使用。
- 独立测试的 `--inspect` 只读实际姿态和计划力矩，`--offline` 不连接CAN。独立测试不读取或控制ID8，模型夹爪角默认为0。
- 重力程序用`read_state(timeout=.35, fresh=True)`每关节一次请求读取同一帧的角度、速度、力矩及两路温度；`write_mit`/`sync_write_mit`可选`return_feedback=True`返回本次收到的有效帧，缺失项不填缓存，默认返回值仍为None。MIT反馈不另发刷新请求；程序仍用主动读取的姿态计算重力，表格优先显示MIT回包，缺失则标`read`并显示本轮读取。异常打印最后完整快照。`--output-format json`保留结构化输出。
- fresh及MIT回包过滤仅排除主机已排队/早于请求或发送的帧。原生批量读取仍可能沿用缓存；公开API不提供硬件使能位、寄存器读回或电机采样时间，不能将发送返回/遥测读回当成指令ACK或硬件失能确认。反馈力矩按名义型号量程解码。
- 异常退出尝试失能本程序发起使能的关节；清理失败明确报错。不自动重新使能、加力、写电机参数、设零、刷固件或修改内核驱动。模拟设备须显式注册，实机错误不回退模拟。
- 用户有外部硬件保护，调试代码保持简洁，不增加复杂保护状态机。实机使能、运动和设零须有对应用户指令。

## 当前调试状态

- 2026-12-05用户确认左J4自行正向弯曲的根因：TMAX映射参数高了10倍，校正后重力补偿恢复正常。此为用户实机反馈，本轮未重新操作实机；保持direction=+1、全量g(q)及原有URDF。
- PMAX/VMAX/TMAX是MIT命令及反馈的映射幅值，须逐台核对软件与电机端。TMAX不匹配会按比例改变电机还原的前馈；它不同于应用层前馈限幅。此前从稀疏反馈推测VMAX约100没有寄存器确认，不作为修改参数的依据。
- 官方OpenArm标定设置硬件零点，方向/范围字段是默认值，不代表实测方向或实际限位；普通连接不设零。保留显式SI标定模式，禁止把官方默认范围套成SI机械限位。
- Linux gsusb转换器为1d50:606f、manufacturer=DM-Tech；71-openapplearm-dm-gsusb.rules已修复USB权限。DMTool 2.2.2.2的SDK枚举遗漏该设备，官方2.1.9.4已由用户确认可发现；入口`/home/likexuan/.local/bin/dmtool-gsusb`，独立配置、保留原版。只验证了发现设备，未替用户刷固件或解绑驱动。
- 离线回归、原生CLI模拟采集/三路RGB回读、ACT单步训练与原生rollout已验证；测试模型仅验证流程，不代表策略效果或实机部署验收。历史现场日志保存在被Git忽略的`lerobot_openapplearm/calibration/logs/`。
- 2026-12-09按用户要求取消动作超时/空动作自动切回纯重力，改为保持最后有效目标与增益；该版本通过100项离线回归及原生CLI模拟采集（两段共18帧、三路RGB回读），本轮未操作实机。
- 2026-12-10修复正常断开期间的重力线程取消竞态；观测改用独立短锁读取完整且未过期的反馈快照，CAN读写仍共用原锁，超周期后台循环短暂让出执行时间。103项离线回归及两段模拟采集共60帧通过。三路640×480、30 FPS请求的实机10秒复测得到299帧、实测29.81 Hz，三路完整视频及16维动作/状态回读通过，退出无异常；8/298次循环工作耗时超过33.3 ms，最慢50.2 ms，仍有少量抖动。退出后1秒CAN无收发。日志位于`lerobot_openapplearm/calibration/logs/gravity_lock_fix_20261210_01/`，数据为假主臂姿态保持测试。

## 本机资料

- 厂商资料：`/home/likexuan/Documents/达妙电机资料/`，优先查对应型号文档，保留原始SDK/固件。
- 独立只读/摆动测试：`/home/likexuan/Documents/damiao_motor_tests/`，不属于本仓库。摆动按先左后右、每次一个关节执行，ID8不动作，J4只朝原始角增加方向后回起点；保留其原有速度等检查。
