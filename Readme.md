# RM_sensors

初始化仓库

未clone

```bash
git clone --recursive git@github.com:PnX-HKUSTGZ/RMSensors.git
```

已经完成clone

```bash
git submodule update --init --recursive
```

## Orbbec RGB-D

以下示例使用 ROS 2 Jazzy 和 Gemini 330 系列。其他型号请使用对应的 launch 文件。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to orbbec_camera --symlink-install
source install/setup.bash
ros2 launch orbbec_camera gemini_330_series.launch.py \
  enable_rgbd:=true enable_color:=true enable_depth:=true \
  enable_frame_sync:=true depth_registration:=true align_target_stream:=COLOR
```

`enable_rgbd` 默认关闭。开启时需保留帧聚合，Gemini 330 系列沿用默认的 `frame_aggregate_mode:=ANY` 即可。

只需订阅 `/<camera_name>/rgbd`（默认 `/camera/rgbd`），驱动就会发布 `orbbec_camera_msgs/msg/RGBD` 消息，话题沿用彩色图的 QoS。
每条消息包含同一帧组的彩色图（`rgb8`）和对齐到彩色图的深度图（`16UC1`，毫米）。两幅图像和两份内参共用彩色帧的时间戳和光学坐标系。独立深度话题的伪彩设置不影响 RGB-D 的毫米深度值。

另开终端检查默认相机的话题和帧率。

```bash
source install/setup.bash
ros2 topic info /camera/rgbd
ros2 topic echo /camera/rgbd --once --no-arr
ros2 topic hz /camera/rgbd
```
