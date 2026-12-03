# 真机迁移与验收

当前交付的是 ArduPilot SITL 的 2 m/s 档。这套版本的六边形密柱地图两趟均为 8/8 航点、零接触，仿真旋翼净空最小值分别为 3.12 cm 和 2.21 cm。100 m 密柱直道最近两次验收在角点修复前完成，两次仍有接触，最深分别为 5.34 cm 和 2.22 cm。尚无本版真机飞行记录。完整链路和仿真验收见 [架构](ARCHITECTURE.md) 与 [验证](VALIDATION.md)。

## 迁移边界

| 可移植的接口 | 必须按真机重新提供或核对 |
| --- | --- |
| Super-LIO 接收雷达和 IMU、输出机体里程计和去畸变点云 | 雷达驱动、消息格式及点时间、安装外参、传感器频率、噪声和高度基准 |
| ROG-Map → A* → CIRI 走廊 → MINCO → 过点、重规划与 PVA/Yaw 输出 | 真机最坏算时、真实遮挡、可见距离、机体包络、净空与制动空间 |
| MAVLink ExternalNav 与 Guided PVA 协议 | 板卡固件、端口和链路容量、实际 EKF 数据源、RC 接管、失效处置 |
| 航点和日志分析 | 实地航点坐标、合法试飞区域、独立参考位置和实测障碍几何 |

`make fly` 是仿真入口。它启动模拟 LiDAR/IMU 并使用 SITL 的模型时钟、`tap` 和 DataFlash `SIM2` 真值。仿真监督器内置仿真场景的地理原点，会自动解锁、起飞和落地，围栏也可读取仿真真值。真机需要独立启动与授权流程，采用飞控围栏、实际定位和飞手接管。按板卡使用受支持的 ArduCopter 固件验证 MAVLink 接口，SITL 真值补丁和 `HAL_BOARD_SITL` 内的 60 ms 横向倾角前馈属于仿真构建。保留板卡的解锁检查，逐项解决未通过的校准和状态检查。[仿真监督器](../bridge_nodes/supervisor/supervisor.py) · [SITL 前馈补丁](../sim/patches/ardupilot-guided-tilt-lead.patch) · [ArduPilot 解锁检查](https://ardupilot.org/copter/docs/common-prearm-safety-checks.html)

## 传感器、坐标与高度

仿真部署只构建 Livox 消息接口。真机需安装或构建与目标 Ubuntu、ROS 发行版和设备兼容的完整 Livox 驱动，并验证网络接口、雷达数据及独立定位健康信号。[仿真工作区](../setup/build.sh) · [Livox ROS Driver 2](https://github.com/Livox-SDK/livox_ros_driver2)

- 仿真 Livox 配置读入带秒级点时间 `time` 的 `PointCloud2`。真机按实际驱动选解析器和输入频率。如果使用 Livox 的 `CustomMsg`，本仓库的 Livox 分支把 `offset_time` 从纳秒转换为秒。先用录包确认点时序单调、扫描末端得到后续 IMU 覆盖并能正常去畸变。确认静止重力、IMU 噪声及时钟域，保留传感器采样时刻，避免用接收时刻替代。[仿真 Livox 配置](../slam/config/livox_360.yaml) · [Super-LIO ROS 接口](../slam/super_lio/src/ros/ROSWrapper.cpp) · [Livox 驱动](https://github.com/Livox-SDK/livox_ros_driver2)
- 测量雷达到 IMU 的变换和里程计参考系到机体的变换。仿真把实物拟定的 45° 下视安装放在 `odom_robo`。如果真机也这么装，按实际符号及杆臂重新测量，整条链路只应用一次。新建现场 `R_WL,t_WL` 校准，使位置按 `p_W = R_WL p_L + t_WL` 转换，速度与加速度只旋转。台架上沿三个轴平移并沿已知方向旋转，逐项比对 LIO、机体朝向、MAVLink 报文和飞控本地位置。分别核查 FLU↔FRD、ENU↔NED、向下正号、四元数顺序和航向角正方向。[坐标转换](../bridge_nodes/common/frames.py) · [MAVLink 编码](../bridge_nodes/mavlink/mavlink_impl.py)
- 仿真启用了已知水平起飞地面校平和地板跟踪。真机在未验证地形前关闭 `level_with_launch_floor` 和 `track_level_floor`，保留重力对齐，重建本地起飞高度基准。斜坡、台阶、高架面和上下层会使固定平面观测失效。用测距或外部测量对照 LIO 和 FCU 高度，核对静止漂移、初始偏置、慢速升降和带水平运动的高度误差。部署前固定飞控高度源及出错时的接管行为，避免飞行中人工重置里程计原点或用固定偏移掩盖随路程变化的漂移。[LIO 地平面处理](../slam/super_lio/src/lio/super_lio.cpp) · [ArduPilot ExternalNav](https://ardupilot.org/dev/docs/mavlink-nongps-position-estimation.html)

## 飞控、延迟与裕量

1. 按目标固件核对 `ODOMETRY` 的父子坐标系、时钟、新鲜度、重置计数和质量语义，以及 `SET_POSITION_TARGET_LOCAL_NED` 的 PVA 和 yaw 字段使能位。当前桥接器给 ExternalNav 打 LIO 样本时间，姿态和速度按 `LOCAL_FRD`/`BODY_FRD` 编码，Guided 控制用本地 NED。质量 100 和零协方差是当前仿真发送值，真机需要真实的质量或相应的独立健康门控。把掉帧、估计器重定位和普通链路暂停分别验证。无 GNSS 时在自主控制前确认 EKF 原点有效，并区分 EKF 原点、Home 与航点局部原点。[桥接发送](../bridge_nodes/mavlink/bridge_node.py) · [ArduPilot ExternalNav](https://ardupilot.org/dev/docs/mavlink-nongps-position-estimation.html) · [Guided 控制协议](https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html)
2. 仿真在本机 TCP 上请求导航和 PVA 各 100 Hz。真机用串口或其他实际链路复测带宽、丢包、时延及最坏间隔，核对两路权责可用的端口或路由方案。用 FCU DataFlash 对齐 LIO、发送和接收时刻，再确定 `VISO_DELAY_MS`、测量噪声和 EKF 源组合。检查 `odom` 的过期拒绝、规划断流、命令断流、估计器重启和伴随计算机掉电。独立验证 RC、GCS、EKF、电池和位置失效下的模式切换与人工接管。GCS 失联保护监测心跳，伴随计算机仍能发心跳时也要单独检测 PVA 停更。无可靠定位时，返航和定点保持须先验证能否执行。[GCS 失联保护](https://ardupilot.org/copter/docs/gcs-failsafe.html) · [EKF 失效保护](https://ardupilot.org/copter/docs/common-ekf-inav-failsafe.html)
3. 按真机质量、轴距、桨径、载荷、推重比和抗风能力重新确定跟踪与制动包络。`guided_limits_pva_2ms_pos22.parm` 的 `SERIAL0_BAUD`、`EK3_TAU_OUTPUT`、`PSC_*`、`ATC_*`、`MOT_*` 与 `WP_*` 反映仿真链路和 1.63 kg 模型。`apm_lio_only.parm` 的解锁跳检设置也属于仿真。真机用独立位置参考量化定位误差、跟踪误差、地图边界误差和端到端延迟。横向净空以实测旋翼包络和误差预算确定，前向观测距离需覆盖响应延迟内的位移和实测制动距离。仿真的 0.225 m 评分半径、0.25 m 规划包络和 0.10 m 地图膨胀仅用于对照。厘米级仿真余量不足以给真机放行。[SITL 飞控配置](../fcu_interface/params/guided_limits_pva_2ms_pos22.parm)

## 分阶段验收

1. **拆桨台架与传感器回放**。检查方向、标定、点和 IMU 时间、里程计漂移、消息帧、时延、地图方向和急停模式。分别断开雷达、断开伴随计算机链路和停止 setpoint，验证飞控实际响应。确保安全保护不依赖同一条会失效的定位或通信链路。
2. **开阔区域的人工起降与低速验证**。由飞手负责解锁和接管，先验证悬停高度、定位质量和切换模式。再验证短航段 PVA 跟踪、限位、制动和停止发送后的动作。避免人员靠近航线。
3. **宽间距软障碍与连续航点**。从低速、无遮挡观察开始，逐步验证单障碍绕行、角点过点和减速/中止。在实测误差和制动空间留足后，才逐步接近 2 m/s 或更复杂地图。每次对齐 rosbag、实际下发 PVA、飞控 DataFlash 和独立真值，检查净空、过点、回退、速度和高度。出现定位跳变、重规划超时、估计失效、接触或接管失败时，退回上一个已通过的阶段。
