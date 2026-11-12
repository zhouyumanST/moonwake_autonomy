# Moonwake 传统浮漂检测工程

面向 Ubuntu 22.04、ROS 2 Humble、OpenCV 4.5.4。保留原有绿色 HSV → 开闭运算 → 轮廓面积/长宽比筛选逻辑，离线和在线节点共用同一算法库。

## 安装与构建

先备份原包。解压更新包到工作区的 `src`，会更新同名源码，未打包的 `test_data` 保留。

```bash
cd ~/moonwake_autonomy
source /opt/ros/humble/setup.bash
rosdep install --from-paths src/moonwake_buoy_detector --ignore-src -r -y
colcon build --packages-select moonwake_buoy_detector --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

如果还没有初始化 rosdep，先处理本机 rosdep 配置。工程使用自定义消息，因此新增 `rosidl_default_generators` 与运行时依赖。发行版对应依赖由 rosdep 安装。

## 最少操作的一键联调

```bash
cd ~/moonwake_autonomy
source install/setup.bash
ros2 launch moonwake_buoy_detector buoy_pipeline.launch.py \
  config:=/home/st/moonwake_autonomy/src/moonwake_buoy_detector/config/detector.yaml \
  video_path:=/home/st/moonwake_autonomy/src/moonwake_buoy_detector/test_data/MEBCvideo.mp4
```

视频文件名沿用上传代码中的 `MEBCvideo.mp4`。若实际文件是 `MEBCvideo6.mp4`，只改最后一项。Launch 同时启动发布和检测节点。默认关闭窗口和调试图发布，减少虚拟机显示/大图传输的开销，原图保持原始分辨率。

在另一终端查看结果，**不要用完整 Image 的 `topic echo` 打印百万个像素**。

```bash
cd ~/moonwake_autonomy
source install/setup.bash
ros2 topic echo /buoy/detections
```

停止视频发布或视频读完，检测端会在 `max_age_ms` 后发布 `INPUT_STALE`，`candidates` 是空数组。图像恢复后自动继续检测。Ctrl+C 停止 Launch，检测节点打印摘要，并关闭视频和 CSV。正常 EOF 的源状态为 `END_OF_VIDEO`，异常读取停止为 `INPUT_ERROR`，可在 `/buoy/source_status` 查询。

若不使用 Launch，分别运行下面两条命令，各占一个终端。

```bash
ros2 run moonwake_buoy_detector video_image_publisher --ros-args --params-file /home/st/moonwake_autonomy/src/moonwake_buoy_detector/config/detector.yaml
ros2 run moonwake_buoy_detector buoy_image_listener --ros-args --params-file /home/st/moonwake_autonomy/src/moonwake_buoy_detector/config/detector.yaml
```

节点名为 `video_image_publisher`、`buoy_image_listener`，YAML 中各有同名参数块。`video_path` 属于发布端。阈值属于检测端。运行期间的参数修改被明确拒绝，编辑 YAML 后重启即可。

## 离线运行与重复性验证

原来的命令仍可使用，默认最多读到视频结束。`max_frames` 可以限制检查长度。

```bash
ros2 run moonwake_buoy_detector buoy_detector --ros-args \
  --params-file /home/st/moonwake_autonomy/src/moonwake_buoy_detector/config/detector.yaml \
  -p max_frames:=300 -p show_window:=false
```

原图像素框、中心、面积应在同一输入/配置下保持一致。运行耗时会波动。原来的 `DETECTED` 和 `NO_DETECTION` CSV 表头前十三列保持原顺序，后面扩展了 frame_id、类别、质量、数据年龄、事件类型、错误说明、标定版本。一帧多目标有多行，无目标/错误帧也有一行。空的方位角字段表示不可用。

每次创建独立运行目录，例如 `results/offline/run_20261111_.../`、`results/live/run_.../`。节点会打印实际路径，不覆盖上次证据。目录包含：

- `detections.csv`，像素框和每帧状态。
- `marked.avi`，MJPG 带框视频，包含正常有目标及无目标帧。无有效帧时不会生成视频。
- `summary.txt`，总帧数、有目标帧、无目标帧、错误帧、watchdog 事件、平均和 nearest-rank P95 检测耗时。

在线视频按收到的帧顺序写入，使用配置的 `output_fps`；丢帧后不会凭空插帧补回原时间线。离线导出使用输入视频 FPS。平均/P95 只统计成功处理的 DETECTED/NO_DETECTION 帧，错误帧另计。

## 时间与坐标约定

- 离线 CSV `timestamp_ms` 为 OpenCV 报告的视频内时间位置。
- ROS `header.stamp` 为回放发布时刻，原视频真实拍摄时钟未知。每条结果保留对应输入图像的 `stamp` 与 `frame_id`。CSV 中同名时间列在在线模式为此 ROS 时间的毫秒值。
- 在线 `age_ms` 为开始发布检测结果前的 ROS 当前时间减源图像 stamp。发布/订阅端需要同步时钟，当前默认同一虚拟机。
- `processing_ms` 为检测与可选方位计算耗时，不含显示、文件写入和调试图发送。离线没有可验证采集年龄，`age_ms` 留空。
- 像素坐标原点在左上，x 向右、y 向下。所有框和中心均对应当前原图分辨率。
- `quality` 是轮廓面积/外接框面积，只表示几何填充率，不能当成模型概率或已验证的识别可信度。
- `event=watchdog` 是输入停止后的状态事件，沿用最后源消息头（从未收图时为零），不会增加图像帧总数，也不复用候选目标。

## 标定入口与严格模式

**当前包没有你的真实标定数据。** 默认 `require_calibration: false` 是连通性模式，结果 `bearing_valid=false`，CSV 方位角留空。它不满足文档的完整标定验收，不能据此报告真实距离或已验证方位。

两种接入方式：

1. 给 `buoy_image_listener` 的参数填入 `camera_width`、`camera_height`、九个 `double` 的 `camera_matrix`、`distortion`、`calibration_frame_id`、实际 `calibration_version`。保持零宽高和空版本表示没有提供标定。若给发布端同样填好，它会发布 `/buoy/camera_info`。
2. 订阅外部 `/buoy/camera_info`，使用标准 `CameraInfo` 的原始图像 K、D、width/height/frame_id。当前支持 `plumb_bob` 或 `rational_polynomial`，不支持鱼眼 `equidistant`。

将 `require_calibration` 设为 `true` 进行正式检查。没有标定或标定与图像尺寸/坐标系不匹配时输出 `CONFIG_ERROR` 和空数组。不要拿示例 K 代替真实数据。使用有畸变的原始图像时，先用 `undistortPoints` 还原归一化射线，再计算 `atan2(x, 1)`，方位角右侧为正。整幅画面缩放或裁剪需要同步改变内参，工程不会自动猜测。

相机棋盘格采集、实际重投影误差验证、赛事视频源相机内参，仍需要真实材料。公开赛事镜头经剪辑/变焦时，未核实来源的单一标定不可跨镜头使用。

## 集中检查

```bash
cd ~/moonwake_autonomy
colcon test --packages-select moonwake_buoy_detector --event-handlers console_direct+
colcon test-result --verbose
source install/setup.bash
ros2 run moonwake_buoy_detector check_ros_pipeline.py
```

C++ 测试验证共享算法、阈值校验、像素框、可重复性、合成标定方位、CSV/摘要及带框视频回放。Python ROS 检查会启动实际 C++ 订阅节点，依次发送合成目标、空场景、过期图像、非法编码和非法配置，检查结果以及输入停止后的空数组。它们是连通性/回归测试，不代表比赛准确率。

测试环境和已执行/未执行的范围见 `VERIFICATION.md`。本工程在交付前所在环境没有 ROS 2 Humble，所以需要在你的虚拟机完成最终 colcon 与 ROS 端到端检查。

## 真实困难样本

在虚拟机桌面的终端运行下面的手动取证工具，先比较同一配置下的检测视频和原视频，再保存实际观察到的错误。

```bash
python3 src/moonwake_buoy_detector/tools/review_failures.py \
  --video /home/st/moonwake_autonomy/src/moonwake_buoy_detector/test_data/MEBCvideo.mp4 \
  --output ~/moonwake_autonomy/failure_samples
```

空格暂停，N 单步，1 保存反光误检，2 保存小目标漏检，3 保存强光/遮挡漏检，Esc 退出。写入的 review.csv 需要补观察到的错误、发生环节、配置和原视频片段信息。存在真实反例后再填结果，不要把自动测试图片充作真实水面失败样本。

完整验收还需要至少三类真实失败证据，近/中/远、逆光/反光/浪花和真实无目标片段的记录。模板在 `failure_samples/README.md`。

## 阅读路线

`buoy_detection.hpp/.cpp` → `video_image_publisher.cpp` → `buoy_image_listener.cpp` → `msg/` → `run_output.hpp` → `node_config.hpp` → `launch/`。完成工程实测后再结合代码系统复习，问题清单在 `STUDY_NOTES.md`。
