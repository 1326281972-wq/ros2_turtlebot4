# TB4 本地视觉决策

桌面窗口用 **Qwen3-VL-2B-Instruct** 分析 TB4 的 OAK-D 彩色画面。Raspberry Pi 只取流和压缩预览，上位机 CPU 通过 llama.cpp 完成推理。权重保存在本地，画面通过 Tailscale 上的 SSH 传输，推理服务只绑定上位机的 `127.0.0.1`。

## 打开窗口

```bash
cd experiments/tb4_local_vlm
python3 vision_window.py --camera
```

1. 等待窗口右上角显示「Qwen3-VL 2B · 本机运行」和左侧出现相机画面。
2. 在右侧选择「门状态」或「通用物品」，点击「识别这帧」。结果对应面板标出的取帧时刻。
3. 「打开图片」可用一张本地照片检查模型。切换画面来源会清除旧结果。

「门状态」判断开启、关闭或半开，再用通用物品识别复核画面中是否存在房门。证据不足时显示「无法确认」。「通用物品」会给出物品名称、可见线索，以及需要确认的项目。CPU 单帧推理通常需要数秒到数十秒。遮挡、反光、分辨率和场景差异仍会影响准确率。玻璃门、门缝和陌生物品应在实际配送路线中单独验证。窗口提供视觉判断，Nav2 控制是独立流程。

## 相机和模型

默认 SSH 目标为 `ubuntu@tb4.local`，可用 `--host` 指定另一台已配置 SSH 的机器人。相机桥接程序位于 TB4 用户目录 `~/tb4_vlm_camera`。机载 OAK-D 节点运行时，桥接程序复用 `/oakd/rgb/image_raw`；接桩时若没有运行的 OAK-D 节点，桥接程序复用已部署的 RGB-only 配置，在独立的本机 ROS 域中临时启动相机，断开后退出。

使用官方 GGUF 权重与视觉投影文件，分别为 `Qwen3VL-2B-Instruct-Q4_K_M.gguf` 和 `mmproj-Qwen3VL-2B-Instruct-Q8_0.gguf`。运行程序为 llama.cpp `b13070` 的 Linux x86-64 CPU 发行版。窗口使用 Ubuntu 系统 Python 3 和 PyQt5。[Qwen 官方模型](https://huggingface.co/Qwen/Qwen3-VL-2B-Instruct-GGUF) · [llama.cpp 发行版](https://github.com/ggml-org/llama.cpp/releases/tag/b13070)
