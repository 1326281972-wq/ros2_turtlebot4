# TB4 配送视觉试部署

YOLOX-Nano 在 Raspberry Pi 4 的 CPU 上用系统自带的 OpenCV DNN 推理。ROS 2 节点默认订阅 `/oakd/rgb/image_raw`，以 `vision_msgs/msg/Detection2DArray` 在 `/delivery_vision/detections` 发布结果。每条消息保留来源图像的时间戳和坐标系。`class_id` 为 COCO 类别名，检测框坐标使用源图像的像素单位。

## 真机运行

已安装至机载主控的 `~/tb4_delivery_vision`。相机原有 RGB 话题正在发布时，在主控上运行：

```bash
source /etc/turtlebot4/setup.bash
cd ~/tb4_delivery_vision
nice -n 5 python3 delivery_vision.py
```

节点默认每秒最多处理两帧。可用 `--camera` 指定其他 `sensor_msgs/msg/Image` 话题，用 `--confidence` 调整置信度阈值。模型与类别表保存在该目录，运行时无需联网。

接桩时可用下面的命令做限时测试。脚本优先使用运行中的 OAK-D 节点。相机节点缺席时，脚本在仅使用本机回环的独立 ROS 域里临时运行 OAK-D RGB 驱动。检查处理 10 帧并收到一条检测消息后结束。

```bash
cd ~/tb4_delivery_vision
bash probe_camera.sh
```

## 模型文件

重新部署时，下载官方发行版的 `yolox_nano.onnx` 到 `delivery_vision.py` 同目录。模型输入为 `416 × 416`，SHA-256 为 `c789161ed43c8269fcd4e67c67eeeb4e80c622da2eb296a20bc6007bd18a0b7d`。类别顺序来自 YOLOX 的官方 COCO 类别表。[官方 ONNX 发布页](https://github.com/Megvii-BaseDetection/YOLOX/tree/main/demo/ONNXRuntime)

COCO 预训练版可用于验证目标检测流程。配送场景还需用实际纸箱、快递袋和面单验证识别能力。纸箱和快递袋属于项目后续可标注训练的目标，运单身份适合从实际使用的条码或二维码读取。
