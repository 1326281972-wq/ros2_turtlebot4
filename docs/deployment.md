# 部署、参数与故障排查

## 目录和两端环境

上位机与机载机使用 Ubuntu、ROS 2 Humble 和 CycloneDDS。桌面建图定位需要 turtlebot4_navigation、turtlebot4_viz、 slam_toolbox、Nav2、tf2、TurtleBot 4 描述与可视化包。机器人需已完成官方底盘和 OAK-D Bringup，提供 /etc/turtlebot4/setup.bash、RPLIDAR、depthai_ros_driver、depthai_examples、irobot_create_msgs、vision_msgs、cv_bridge、Nav2、tf2_ros、Python OpenCV、NumPy 和 YAML。启动脚本还使用 systemd、flock、fuser、SSH 和 tar。

- 在机器人上从仓库根目录执行 `./tb4 check`。新设备运行 `bash scripts/stage-robot.sh` 准备 ~/tb4_lab_patrol。已有目录会拒绝写入。可指定一个全新目录作为候选版本，核对差异后在停机维护期切换。仓库目录与正在运行的部署相互独立。
- 上位机先确认 SSH 主机指纹与密钥登录。机载执行器需要现有的 sudo 非交互权限以创建任务服务、暂停与恢复共驻服务和处理雷达重连。安装脚本不会更改权限策略。
- 按设备配置核对 robot/system/oakd_pro.yaml 的模型路径。综合版使用 /home/ubuntu/tb4_lab_patrol/config/mobilenet.json，其他账号需调整。确认 depthai_examples 中有对应 blob。启动脚本不会覆盖 /opt/ros 或 /etc 下的文件。
- ROS_DOMAIN_ID 默认 0。network/cyclonedds/cyclonedds-tb4.xml 和 robot/dds-adapters/tail.xml 中的 192.0.2.10、192.0.2.20 为示例地址，分别替换为桌面和机器人地址，并检查网卡名。env.sh 优先读取 private/cyclonedds-tb4.xml。机载 DDS 配置依赖 usb0 和本地回环。网关模板依赖 topic_tools 和外部 zenoh-bridge-ros2dds。按现场架构选用，避免重复发布速度。
- 可选 VLM 的 camera_stream.py 和 start_camera.sh 对应机载 ~/tb4_vlm_camera，RGB 探测使用 ~/tb4_delivery_vision。桌面 models/ 和 runtime/ 放在 experiments/tb4_local_vlm/。具体版本见该目录 README。

## 参数位置

下表相对 experiments/tb4_lab_patrol。参数值随代码一并版本控制。机载运行读取的是部署目录内的副本。

| 文件 | 关键项 |
|---|---|
| ../tb4_slam/mapper_params_online_async.yaml | 早期异步建图参数。窗口通过 mapping.launch.py 调用 turtlebot4_navigation 的同步 SLAM 默认参数 |
| config/localization.yaml | AMCL 和坐标变换 |
| config/nav2.yaml、patrol_nav.xml | 控制频率 10 Hz，前进上限 0.15 m/s，规划和恢复行为 |
| config/collision.yaml、velocity_gate.py | 底盘坐标系前 0.53 m、后 0.33 m、左右 0.28 m 保护区，雷达和里程计超时 0.65 s |
| person_detector.py、config/mobilenet.json | person_stop_metres 0.20，camera_to_front_metres 0.26，前向通道半宽 0.22 m，网络置信度 0.4 |
| door_geometry.py、patrol_engine.py | 门线投影、深度覆盖、帧一致性与备用观察位 |
| robot_patrol.py | 自检、导航等待、相机恢复和现场检查 |
| run_robot.sh | 独占锁、相机后端、雷达恢复、共驻服务清理 |
| ../../robot/system/99-tb4-patrol-rmem.conf | 接收缓冲上限 8388608 字节 |
| ../../config/example.yaml | schema 1，坐标单位米，航向单位弧度，门线长度 0.4–3.0 m |

## 排查顺序

1. 建图与定位不要并行启动。窗口保存地图后点击停止建图，等待按钮复位。检查时间同步、地图 SHA-256、初始位姿和 map → odom → base_link → rplidar_link。
2. 雷达异常时运行 `./tb4 probe`。退出码 0 表示扫描和变换均可用，1 表示收到标准扫描但缺少变换，2 表示无扫描，3 表示帧名异常。SSH 和环境故障另查标准错误。
3. 启动时发现旧串口已删除且当前设备空闲，脚本会尝试停止失效进程并单独重开雷达。失败时可能重启 turtlebot4.service。检查 `journalctl -k` 和 `journalctl -u tb4-lidar-recovery`。反复出现 USB 过流事件应停机排查，不要依赖反复重启。
4. camera_or_detector_stale 时检查 /oakd/nn/detections、/oakd/stereo/image_raw 和对齐相机内参。laser_zone_blocked 和 base_hazard 独立于人员检测。检查实物、观察位和通道，保留保护逻辑。
5. 断开 SSH 或关闭窗口后机载任务可能继续运行。先在机载机执行 `systemctl list-units "tb4-lab-patrol-*"`，按任务号核对 ~/tb4_lab_patrol/tasks/ 下的 console.log 和 exit.status。需要中止时使用 `sudo systemctl stop tb4-lab-patrol-任务号.service`，并确认底盘已停。不要删除 motion.lock。移动后重新确认位置，避免用旧起点重复下发。
6. 离线检查不会验证实机定位准确度、障碍物、人员制动距离或门状态。实测应逐项记录检测、实际停车、清空、恢复、两扇门的证据和返程结果。
