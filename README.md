# onboard_detector_ros2

ROS2 Humble 动态障碍物检测器，用于机载平台（如无人机）的实时动态障碍物检测与跟踪，支持 YOLO 融合。

## 功能特性

- ✅ **多传感器融合**：结合深度图像、点云聚类和 YOLO 2D 检测
- ✅ **UV 检测器**：从深度图像中提取垂直结构
- ✅ **DBSCAN 聚类**：基于点云的障碍物聚类
- ✅ **YOLO 融合**：支持接收 YOLO 2D 检测结果并转换为 3D 边界框
- ✅ **卡尔曼滤波跟踪**：实时跟踪障碍物并预测运动
- ✅ **动态性分类**：自动区分静态与动态障碍物

---

## 系统要求

- Ubuntu 22.04
- ROS2 Humble
- OpenCV
- PCL (Point Cloud Library)
- Eigen3
- Boost

---

## 快速开始

### 1. 编译

```bash
cd ~/onboard_detector_ros2
colcon build
source install/setup.bash
```

### 2. 配置参数

#### 方式 A：使用配置文件（推荐）

```bash
# 复制配置模板
cp src/onboard_detector/config/my_config_template.yaml my_config.yaml

# 编辑配置文件
nano my_config.yaml
```

**必须修改的参数**：

1. **话题名称**
```yaml
onboard_detector/depth_image_topic: "/camera/depth/image_raw"
onboard_detector/aligned_depth_image_topic: "/camera/aligned_depth_to_color/image_raw"
onboard_detector/pose_topic: "/your/pose/topic"  # 或 odom_topic
```

2. **相机内参** （重要！）
```yaml
# 深度相机内参 [fx, fy, cx, cy]
onboard_detector/depth_intrinsics: [386.0, 386.0, 322.0, 244.0]

# 彩色相机内参（如果使用 YOLO）
onboard_detector/color_intrinsics: [615.0, 615.0, 320.0, 240.0]
```

**如何获取**：`ros2 topic echo /camera/depth/camera_info`

3. **变换矩阵** （重要！）
```yaml
# 机体到深度相机的变换矩阵（4x4，按行展开）
onboard_detector/body_to_camera: [
  1.0, 0.0, 0.0, 0.0,  # 如果相机与机体坐标系重合
  0.0, 1.0, 0.0, 0.0,  # 使用单位矩阵
  0.0, 0.0, 1.0, 0.0,
  0.0, 0.0, 0.0, 1.0
]
```

**示例 - 相机朝前下倾 30 度，位于机体前方 0.1m 上方 0.05m**：
```yaml
onboard_detector/body_to_camera: [
  0.866, 0.0, 0.5, 0.10,
  0.0, 1.0, 0.0, 0.0,
  -0.5, 0.0, 0.866, 0.05,
  0.0, 0.0, 0.0, 1.0
]
```

4. **图像尺寸**
```yaml
onboard_detector/image_cols: 640
onboard_detector/image_rows: 480
```

### 3. 运行

#### 仅运行 onboard_detector

```bash
# 使用配置文件
ros2 launch onboard_detector detector_with_config.launch.py params_file:=$PWD/my_config.yaml

# 或直接运行节点
ros2 run onboard_detector dynamic_detector_node --ros-args --params-file my_config.yaml
```

#### 同时运行 YOLO + onboard_detector

```bash
# 1. 修改 YOLO 配置
cp src/yolo_detector/config/yolo_params.yaml yolo_config.yaml
nano yolo_config.yaml  # 修改 image_topic

# 2. 使用联合启动文件
ros2 launch onboard_detector detector_with_yolo.launch.py \
  detector_params_file:=$PWD/my_config.yaml \
  yolo_params_file:=$PWD/yolo_config.yaml
```

---

## YOLO 集成说明

### YOLO 配置

**yolo_config.yaml**：
```yaml
/**:
  ros__parameters:
    # 必须与相机彩色图像话题匹配
    image_topic: "/camera/color/image_raw"
    
    weight_path: "weights/yolo11n.pt"
    conf_thres: 0.25
    target_classes: ["person"]  # 只检测人
    device: "cuda"  # 或 "cpu"
```

### YOLO 发布的话题

- `yolo_detector/detected_bounding_boxes` (vision_msgs/Detection2DArray)
- `yolo_detector/detected_image` (sensor_msgs/Image)
- `yolo_detector/inference_time` (std_msgs/Float64)

### YOLO 融合流程

1. YOLO 检测 2D 边界框 → 发布到 `yolo_detector/detected_bounding_boxes`
2. onboard_detector 订阅 YOLO 检测结果
3. 从对齐的深度图提取深度信息（使用 MAD 算法）
4. 使用彩色相机内参投影到 3D 空间
5. 与 UV/DBSCAN 检测结果融合（基于 IOU）
6. 标记为动态障碍物

### 融合策略

```yaml
onboard_detector/yolo_overwrite_distance: 3.5  # 米
```

- 距离 < 3.5m：优先使用深度检测（更准确）
- 距离 ≥ 3.5m：优先使用 YOLO 检测（深度不可靠）

---

## ROS2 接口

### 订阅的话题

| 话题 | 类型 | 说明 |
|-----|------|-----|
| `/camera/depth/image_raw` | sensor_msgs/Image | 深度图像 |
| `/camera/aligned_depth_to_color/image_raw` | sensor_msgs/Image | 对齐的深度图像 |
| `/CERLAB/quadcopter/pose` | geometry_msgs/PoseStamped | 位姿 |
| `yolo_detector/detected_bounding_boxes` | vision_msgs/Detection2DArray | YOLO 检测结果 |

### 发布的话题

| 话题 | 类型 | 说明 |
|-----|------|-----|
| `onboard_detector/dynamic_bboxes` | visualization_msgs/MarkerArray | 动态障碍物（蓝色）|
| `onboard_detector/tracked_bboxes` | visualization_msgs/MarkerArray | 跟踪的边界框（黄色）|
| `onboard_detector/yolo_3d_bboxes` | visualization_msgs/MarkerArray | YOLO 3D 边界框（紫色）|
| `onboard_detector/dbscan_bboxes` | visualization_msgs/MarkerArray | DBSCAN 聚类（红色）|
| `onboard_detector/dynamic_point_cloud` | sensor_msgs/PointCloud2 | 动态点云 |
| `onboard_detector/bird_view` | sensor_msgs/Image | 鸟瞰图 |

---

## 可视化

### 使用 RViz2

```bash
rviz2
```

**配置**：
1. Fixed Frame: `map`
2. 添加 MarkerArray:
   - `onboard_detector/dynamic_bboxes` - 动态障碍物（蓝色）
   - `onboard_detector/tracked_bboxes` - 跟踪的边界框（黄色）
   - `onboard_detector/yolo_3d_bboxes` - YOLO 3D 边界框（紫色）
3. 添加 PointCloud2:
   - `onboard_detector/dynamic_point_cloud` - 动态点云
4. 添加 Image:
   - `onboard_detector/bird_view` - 鸟瞰图

---

## 重要参数说明

### 检测参数

```yaml
# DBSCAN 聚类
onboard_detector/dbscan_min_points_cluster: 18  # 增加可减少误检
onboard_detector/dbscan_search_range_epsilon: 0.3  # 搜索半径（米）

# 边界框过滤
onboard_detector/filtering_BBox_IOU_threshold: 0.5  # IOU 阈值

# 深度范围
onboard_detector/depth_min_value: 0.2  # 最小深度（米）
onboard_detector/depth_max_value: 5.0  # 最大深度（米）
```

### 跟踪参数

```yaml
onboard_detector/history_size: 5  # 历史记录帧数
onboard_detector/similarity_threshold: 0.9  # 数据关联阈值
```

### 动态分类参数

```yaml
onboard_detector/dynamic_velocity_threshold: 0.35  # 速度阈值（m/s）
onboard_detector/dynamic_voting_threshold: 0.8  # 投票阈值
```

---

## 故障排除

### 1. 节点启动但没有输出

**检查输入话题**：
```bash
ros2 topic list | grep depth
ros2 topic hz /camera/depth/image_raw
```

**检查参数加载**：
```bash
ros2 param get /dynamic_detector_node onboard_detector/depth_intrinsics
```

### 2. 检测到的障碍物位置不对

**原因**：变换矩阵配置错误

**解决**：
1. 确认相机安装位置和姿态
2. 重新计算变换矩阵
3. 在 RViz2 中可视化调整

### 3. YOLO 检测未融合

**检查 YOLO 节点**：
```bash
# YOLO 是否运行
ros2 node list | grep yolo

# YOLO 是否发布检测结果
ros2 topic echo yolo_detector/detected_bounding_boxes
```

**检查话题配置**：
- YOLO 的 `image_topic` 应该是彩色相机话题
- onboard_detector 的 `aligned_depth_image_topic` 应该是对齐到彩色相机的深度图

### 4. 编译错误

```bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select onboard_detector yolo_detector
```

---

## 检测流程

```
深度图像 + 位姿/里程计
    ↓
[消息同步]
    ↓
[UV检测器] → 垂直结构检测
    ↓
[深度图投影] → 3D点云
    ↓
[DBSCAN聚类] → 点云聚类
    ↓
[YOLO融合] → 2D检测结果融合
    ↓
[边界框过滤] → IOU过滤
    ↓
[数据关联] → 多帧关联
    ↓
[卡尔曼滤波] → 跟踪与速度估计
    ↓
[动态分类] → 判断动态性
    ↓
发布检测结果和可视化
```

---

## 配置示例

### 示例 1：Intel RealSense D435（室内，不使用 YOLO）

```yaml
/**:
  ros__parameters:
    onboard_detector/localization_mode: 1
    onboard_detector/depth_image_topic: "/camera/depth/image_raw"
    onboard_detector/odom_topic: "/odom"
    
    onboard_detector/depth_intrinsics: [386.0, 386.0, 322.0, 244.0]
    onboard_detector/body_to_camera: [
      1.0, 0.0, 0.0, 0.0,
      0.0, 1.0, 0.0, 0.0,
      0.0, 0.0, 1.0, 0.0,
      0.0, 0.0, 0.0, 1.0
    ]
    
    onboard_detector/image_cols: 640
    onboard_detector/image_rows: 480
    onboard_detector/depth_max_value: 3.0
```

### 示例 2：室外无人机 + YOLO

```yaml
/**:
  ros__parameters:
    onboard_detector/localization_mode: 0
    onboard_detector/depth_image_topic: "/d435/depth/image_raw"
    onboard_detector/aligned_depth_image_topic: "/d435/aligned_depth_to_color/image_raw"
    onboard_detector/pose_topic: "/mavros/local_position/pose"
    
    onboard_detector/depth_intrinsics: [386.0, 386.0, 322.0, 244.0]
    onboard_detector/color_intrinsics: [615.0, 615.0, 320.0, 240.0]
    
    onboard_detector/body_to_camera: [
      0.866, 0.0, 0.5, 0.10,
      0.0, 1.0, 0.0, 0.0,
      -0.5, 0.0, 0.866, 0.05,
      0.0, 0.0, 0.0, 1.0
    ]
    
    onboard_detector/image_cols: 640
    onboard_detector/image_rows: 480
    onboard_detector/depth_max_value: 8.0
    onboard_detector/yolo_overwrite_distance: 5.0
```

---

## 项目结构

```
onboard_detector_ros2/
├── src/
│   ├── onboard_detector/         # 主检测包
│   │   ├── dynamicDetector.cpp   # 核心检测器
│   │   ├── uvDetector.cpp        # UV 检测器
│   │   ├── dbscan.cpp            # DBSCAN 聚类
│   │   ├── kalmanFilter.cpp      # 卡尔曼滤波
│   │   ├── launch/               # 启动文件
│   │   └── config/               # 配置文件
│   └── yolo_detector/            # YOLO 检测包
│       ├── yolo_detector/
│       │   └── yolov11_detector.py
│       ├── config/
│       │   └── yolo_params.yaml
│       └── weights/              # YOLO 权重文件
├── config/
│   └── full_system_config_template.yaml  # 完整系统配置模板
└── README.md
```

---

## 常用命令

### 查看话题

```bash
# 查看所有话题
ros2 topic list

# 检查话题频率
ros2 topic hz onboard_detector/dynamic_bboxes

# 查看消息内容
ros2 topic echo onboard_detector/dynamic_bboxes --once
```

### 查看参数

```bash
# 列出所有参数
ros2 param list

# 查看特定参数
ros2 param get /dynamic_detector_node onboard_detector/depth_intrinsics
```

### 查看节点

```bash
# 列出所有节点
ros2 node list

# 查看节点信息
ros2 node info /dynamic_detector_node
```

---

## 许可证

MIT

## 维护者

- Email: you@todo.todo

## 致谢

本项目使用了以下开源库：
- [PCL (Point Cloud Library)](https://pointclouds.org/)
- [OpenCV](https://opencv.org/)
- [Eigen](https://eigen.tuxfamily.org/)
- [nanoflann](https://github.com/jlblancoc/nanoflann)
- [Ultralytics YOLO](https://github.com/ultralytics/ultralytics)
