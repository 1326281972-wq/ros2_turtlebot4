# TurtleBot 4 实验室自主巡检

从实验室建图到巡检报告的 ROS 2 Humble 项目。桌面端在同一个窗口显示地图、机器人位姿、巡检路线和相机画面。标定后，树莓派在本地执行 Nav2 导航、人员避让和两扇门的检查。

**项目状态**　实机已跑过巡航点和两扇门的观察点。曾出现门状态无法确认、返程受阻、USB 断连。完整闭环及近距离人员停车后恢复仍需现场验收。示例地图由代码生成，仅供离线查看。

## 快速开始

在 Ubuntu 桌面安装基本依赖。以下检查不启动 ROS 节点，不控制机器人。

```bash
git clone --branch feature/tb4-integrated https://github.com/1326281972-wq/ros2_turtlebot4.git
cd ros2_turtlebot4
sudo apt install python3-yaml python3-numpy python3-opencv python3-pyqt5 openssh-client
./tb4 check
./tb4 gui config/example.yaml
```

窗口会尝试订阅实时位姿。没有 ROS 时可查看地图和标点。公开版只带模拟平面图，桌面启动器拒绝下发原始示例图。不要把示例路线用于实地导航。

## 实机操作

1. 按[部署与排查](docs/deployment.md)准备两端环境。复制 `config/site.env.example` 到 `site.env`，填写 SSH 目标 TB4_HOST。现场配置只保留在本地。
2. 运行 `./tb4 gui`。选择“开始建图”，低速覆盖通道和两个门口，回到已扫描区域检查闭环。保存 SLAM 地图，点击“停止建图”，等建图结束再启动定位。
3. 打开刚保存的地图并启动定位。核对车头方向，标注离桩起点、普通巡航点、D1/D2 门框两端和观察位。箭头表示到达时的朝向。可指定备用点和终点，省略终点时返回起点。
4. 将任务另存到 `private/tasks/`，地图放入 `private/maps/`。运行 `./tb4 check private/tasks/active.yaml` 检查地图指纹、坐标及传输包。地图变更后需复核标点。检查通过只表示文件一致。
5. 确认现场可通行，机器人实际位姿与标定起点一致，无其他任务占用底盘。点击“保存并启动真机巡检”，或执行下方 run 命令。首次运行应现场监护。点击“相机画面”可查看实时预览。
6. 结束后查看 `experiments/tb4_lab_patrol/reports/<任务号>/reports/<时间>/summary.txt`、同目录 JSON 和证据图。以实际到达 FINISH 和报告结论为准。

| 命令 | 功能 |
|---|---|
| `./tb4 check` | 校验脚本、配置、模型摘要、示例与本地任务的打包回读 |
| `./tb4 gui [任务.yaml]` | 打开任务窗口，默认读取 site.env 中的 TB4_TASK |
| `./tb4 probe` | SSH 检查雷达帧与底盘坐标变换 |
| `./tb4 map start` | 独立启动 SLAM，建议日常使用窗口管理建图 |
| `./tb4 map save /绝对路径/地图名` | 另一个终端保存 YAML 和 PGM |
| `./tb4 run private/tasks/active.yaml` | **真机运动**，上传任务并启动机载服务 |
| `./tb4 vlm` | 可选的桌面 Qwen3-VL 单帧识别，需要额外模型和运行时 |

## 系统组成

```mermaid
flowchart LR
  A[SLAM 建图] --> B[桌面标点与定位]
  B -->|SSH 传输地图和任务| C[机载巡检程序]
  C --> D[AMCL 和 Nav2]
  D --> E[速度保护与碰撞监测]
  F[OAK-D 人员检测和深度] --> E
  G[激光雷达和里程计] --> E
  E --> H[Create 3 底盘]
  C --> I[门线投影和深度分析]
  I --> J[报告和证据图]
```

| 目录 | 内容 |
|---|---|
| [tb4_lab_patrol](experiments/tb4_lab_patrol/) | 主程序、PyQt5、实时位姿、相机预览、Nav2 行为树、速度保护、报告 |
| [tb4_slam](experiments/tb4_slam/) 和 [tb4_nav2_lab](experiments/tb4_nav2_lab/) | 建图参数、ROS 环境、RViz 和早期导航实验 |
| [robot](robot/) 和 [network](network/) | OAK-D、雷达、DDS、网关、服务模板和缓冲区参数 |
| [tb4_delivery_vision](experiments/tb4_delivery_vision/) | 独立 YOLOX-Nano 配送物品识别实验 |
| [tb4_local_vlm](experiments/tb4_local_vlm/) | 独立桌面视觉语言模型、相机桥接和模型来源 |
| [src](src/) 和 [原工作空间说明](docs/ros2-workspace.md) | 原有 ROS 2 节点、学习记录和安全停车实验 |

**人员感知**　OAK-D VPU 运行 MobileNet-SSD，树莓派结合对齐深度估算车头净距。检测到人、位于前向通道且净距不超过 0.20 m 时触发人员停车。其后须持续收到有效且无人画面 2 秒才允许恢复。激光、底盘危险事件和数据超时独立生效。20 cm 是算法触发阈值，实际停车距离会受速度和延迟影响。

**门状态**　以标定门线和机器人位姿为基准，投影到 RGB-D 画面，按门板深度覆盖、门后回波和连续帧一致性区分打开、关闭、半开和无法确认。主流程不需要云 API、JEV 或 YOLOv8 权重。

## 数据和依赖

公开分支不含现场地图、任务、内网地址、密钥、运行日志或巡检照片。现场副本的 private/、site.env 受 Git 忽略规则保护，备份时需单独保留。可选 Qwen 权重和 x86-64 运行时留在桌面，文件摘要见 [optional-vlm.sha256](config/optional-vlm.sha256)。机载识别使用 depthai_examples 提供的网络。CPU 模型及 YOLOX 实验的许可文件随各自目录保留。参见[参数表和运行维护](docs/deployment.md)。
