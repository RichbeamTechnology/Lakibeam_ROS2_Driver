# LakiBeam1H / 1H Pro ROS 2 使用说明

本仓库保留原有 `lakibeam1_scan_node` 和全部旧 launch，新增独立的
`lakibeam1h_node`。包名仍是 `lakibeam1`。1H 与 1H Pro 使用相同的正常
1206-byte UDP 格式，通过块角度自动识别 0.04/0.08/0.12/0.16°，不要求更改型号参数。
支持协议不代表每个型号都支持所有扫描频率；频率以设备能力为准。

新节点只接收 UDP，不发 HTTP、不改频率、滤波、网络、激光或任何持久配置。
原驱动的配置/遥测函数在上游默认入口中已注释；本次保持原样，不能把旧入口用于 1H。

## 编译与运行

已验证 Ubuntu 22.04 + ROS 2 Humble 和 Ubuntu 24.04 + ROS 2 Jazzy。测试结果见 [变更记录](changes/2026-11-06.md)。

Jazzy 使用相同步骤，将下方 `/opt/ros/humble` 替换为 `/opt/ros/jazzy`。

将本目录放进 `~/ros2_ws/src/Lakibeam_ROS2_Driver` 后：

```sh
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
rosdep install --from-paths src/Lakibeam_ROS2_Driver --ignore-src -r -y
colcon build --packages-select lakibeam1 --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch lakibeam1 lakibeam1h.launch.py
```

默认同时发布 `/scan`（LaserScan）和 `/pcd`（PointCloud2），共享一个 UDP socket。
也可只启动一种输出（以下两条择一，不能同时争用相同监听端口）：

```sh
ros2 launch lakibeam1 lakibeam1h_scan.launch.py
ros2 launch lakibeam1 lakibeam1h_pcd.launch.py
```

只编译 1H 路径、不构建旧驱动：

```sh
colcon build --packages-select lakibeam1 --cmake-args -DBUILD_LEGACY_DRIVER=OFF
```

旧型号继续使用 `ros2 launch lakibeam1 lakibeam1_scan.launch.py`。
默认 `BUILD_LEGACY_DRIVER=ON`，旧节点和旧 launch 的源码保持不变。
去掉了原包未实际使用的 PCL 及 ROS1 专属依赖，补全 ROS2 launch、消息和 curl 依赖。
新节点无需 PCL、curl；默认旧节点仍链接 curl。

## 网络与参数

网线默认：电脑 `192.168.198.1/24`，雷达 `192.168.198.2`，UDP 2368。
必须确认雷达实际点云目标是当前电脑地址；能打开 Web 不代表 UDP 目标正确。
USB 通常是电脑 `192.168.8.1`、雷达 `192.168.8.2`，但点云目标也必须匹配 USB 网段。
驱动不会自动切换设备网络。

```sh
# 仅当设备已经把点云发到 USB 主机时使用
ros2 launch lakibeam1 lakibeam1h.launch.py sensorip:=192.168.8.2
ros2 topic hz /scan
ros2 topic hz /pcd
ros2 topic info /scan --verbose
```

| 参数 | 默认 | 含义 |
| --- | --- | --- |
| hostip | 0.0.0.0 | 本机监听 IPv4 地址 |
| sensorip | 192.168.198.2 | 严格匹配 UDP 源 IP；转发测试需设为转发源地址 |
| port | 2368 | 整数 UDP 端口 |
| output_type | both | scan / pcd / both |
| scan_topic / pcd_topic | scan / pcd | 相对话题，可配合 namespace/remapping |
| frame_id | laser | 消息坐标系 |
| inverted | false | 反转扫描方向 |
| angle_offset | 0.0 | 旋转角，度，浮点数 |
| range_min / range_max | 0.0 / 100.0 | 米；只筛选输出，不修改雷达，最大协议值 131.07 |
| qos_reliability | reliable | reliable / best_effort；深度 5，volatile |

参数启动后只读，需要重启节点应用。Launch 显式设置参数类型，IP 和话题为字符串，
端口为整数，角度/距离为浮点数，不沿用旧 launch 的嵌套引号写法。
默认 reliable 能连接 reliable 和 best_effort 订阅端；选择 best_effort 时，订阅端也要
使用 best_effort。参见 [ROS2 QoS 契约](https://github.com/ros2/ros2_documentation/blob/humble/source/Concepts/Intermediate/About-Quality-of-Service-Settings.rst)。
RViz2 的 Fixed Frame 设置为 `laser`，添加 `/scan` 的 LaserScan 或 `/pcd` 的 PointCloud2。

## 数据契约与修复原因

- 正常输出：12 blocks × 16 channels，每通道两个 3-byte return，packet 总长 1206。
  小端，block flag `0xEEFF`，末尾 factory `37 40`。只接收 return2 为空的普通单回波。
- 距离 `code × 0.002` 米。旧入口的 `/1000` 会把 1H 距离缩小一半。
- 按包起始角度回退或重复且时间推进来分帧，启动时丢弃首个不完整帧。
  不要求出现精确 0°，解决默认约 30°–330°扇区无输出及持续积累的问题。
- 扫描保留原始角度网格，缺测扇区/无效距离为 `+inf`，不把扇区拉伸为 360°。
  `angle_max = angle_min + (N-1) × angle_increment`。
- 角度坐标为 `theta = azimuth - 180° + angle_offset`；inverted 先反转
  `azimuth - 180°`。雷达 180°对应 ROS +X，+Y 为逆时针。安装方向需实物确认。
- PointCloud2 包含 FLOAT32 的 `x/y/z/intensity/time`，z=0，仅输出有效点。
  `time` 是包内按匀速插值的帧内相对秒数；不是逐点硬件绝对时间。
- Header 使用首包的主机 ROS 接收时间。设备时间仅有“小时内微秒”，没有日期和同步标志，
  因此不冒充 UTC/PTP 采样时间。LaserScan `time_increment=0`，不声明可用于运动去畸变的
  均匀射线时间序列。`scan_time` 是设备时间推导的相邻帧间隔。
- 限制缓存最多 10000 点，拒绝长度、flag、factory、分辨率和诊断双回波异常包；
  处理重复包、时间回绕、乱序/时间跳变重同步。无数据时每 5 秒提示，Ctrl-C 可退出。
- 独占绑定端口，避免两个进程分走同一雷达的数据；需要多输出时用 `both`。

解码器与纯 C++ 测试由本工作区先前验证过的 ROS1 1H 实现复制进入本仓，遵循同一 MIT
许可；所有构建源码都在本仓，不需要相邻 ROS1/XLidar/PL 仓库。
Producer 契约核对源为 XLidar `src/main.c::lidar_socket_func`，PL
`docs/PACKET_FORMAT.md` / `docs/PS_INTERFACE.md`。未修改设备或 UDP 协议。

## 验证

```sh
# macOS/Linux，无 ROS 也可运行，包含 ASan/UBSan
sh tests/run_lakibeam1h_tests.sh
# 可选：平铺的 1206-byte 实机包文件
sh tests/run_lakibeam1h_tests.sh /path/to/capture.bin

# 在编译后的 ROS2 工作空间运行
colcon test --packages-select lakibeam1 --event-handlers console_direct+
colcon test-result --verbose
# 实机包回放：step 单位为 0.01 度，按抓包实际分辨率填写
python3 src/Lakibeam_ROS2_Driver/tests/test_ros2.py \
  --node install/lakibeam1/lib/lakibeam1/lakibeam1h_node \
  --capture /path/to/capture.bin --step 8
```

测试脚本使用独立 ROS_DOMAIN_ID、本机 loopback 和随机 UDP 端口。
自动测试覆盖四种分辨率、米制距离、消息字段、角度、反转、偏移、空点云、异常包恢复、
QoS、端口冲突、源 IP 过滤、错误参数和断流退出。

实机型号覆盖、丢包/非默认角度窗口、时间精度等限制见 [风险记录](risks/2026-11-06-1h-validation.md)。
