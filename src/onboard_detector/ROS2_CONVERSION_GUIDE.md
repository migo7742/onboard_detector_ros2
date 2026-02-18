# ROS2 Humble Conversion Guide for onboard_detector

This document outlines the conversion from ROS1 to ROS2 Humble for the onboard_detector package.

## Files Modified

### 1. package.xml
- Changed format from 2 to 3
- Replaced `catkin` with `ament_cmake`
- Replaced `roscpp` with `rclcpp`
- Added explicit dependencies: `pcl_conversions`, `message_filters`, `std_msgs`
- Added test dependencies for ament linting

### 2. CMakeLists.txt
**Major Changes:**
- Updated minimum CMake version to 3.8
- Set C++17 standard
- Replaced `find_package(catkin...)` with individual `find_package()` calls for each ROS2 package
- Replaced `catkin_package()` with `ament_package()`
- Updated include directories structure
- Used `ament_target_dependencies()` instead of linking catkin libraries
- Added proper `install()` targets for executables and headers
- Added testing support with ament_lint

### 3. dynamicDetector.h
**Key Changes:**
- `#include <ros/ros.h>` → `#include <rclcpp/rclcpp.hpp>`
- Message includes: `sensor_msgs/Image.h` → `sensor_msgs/msg/image.hpp`
- All message types updated to use `::msg::` namespace
- Class now inherits from `rclcpp::Node`
- Removed `ros::NodeHandle nh_` member
- Pointer types updated:
  - `ros::Subscriber` → `rclcpp::Subscription<MessageType>::SharedPtr`
  - `ros::Publisher` → `rclcpp::Publisher<MessageType>::SharedPtr`
  - `ros::Timer` → `rclcpp::TimerBase::SharedPtr`
  - `image_transport::Publisher` → `std::shared_ptr<image_transport::Publisher>`
- Callback signatures updated:
  - `const sensor_msgs::ImageConstPtr&` → `const sensor_msgs::msg::Image::ConstSharedPtr&`
  - Timer callbacks no longer take `ros::TimerEvent&` parameter
- Constructor simplified (no NodeHandle parameter needed)

### 4. dynamicDetector.cpp
**Major API Changes:**

#### Parameter Handling
```cpp
// ROS1
if (not this->nh_.getParam(this->ns_ + "/param_name", var)){
    // default value
}

// ROS2
this->declare_parameter(this->ns_ + "/param_name", default_value);
var = this->get_parameter(this->ns_ + "/param_name").as_type();
```

#### Logging
```cpp
// ROS1
ROS_INFO("message");
ROS_ERROR("message");
cout << "message" << endl;

// ROS2
RCLCPP_INFO(this->get_logger(), "message");
RCLCPP_ERROR(this->get_logger(), "message");
RCLCPP_INFO(this->get_logger(), "message"); // replace cout
```

#### Publishers
```cpp
// ROS1
this->pub_ = this->nh_.advertise<MessageType>(topic, queue_size);

// ROS2
this->pub_ = this->create_publisher<MessageType>(topic, queue_size);
```

#### Subscribers
```cpp
// ROS1
this->sub_ = this->nh_.subscribe(topic, queue_size, &Class::callback, this);

// ROS2
this->sub_ = this->create_subscription<MessageType>(
    topic, queue_size,
    std::bind(&Class::callback, this, std::placeholders::_1));
```

#### Timers
```cpp
// ROS1
this->timer_ = this->nh_.createTimer(ros::Duration(dt), &Class::callback, this);

// ROS2
auto dt_duration = std::chrono::duration<double>(dt);
this->timer_ = this->create_wall_timer(
    std::chrono::duration_cast<std::chrono::milliseconds>(dt_duration),
    std::bind(&Class::callback, this));
```

#### Message Filters
```cpp
// ROS1
this->sync_->registerCallback(boost::bind(&Class::callback, this, _1, _2));

// ROS2
this->sync_->registerCallback(
    std::bind(&Class::callback, this, std::placeholders::_1, std::placeholders::_2));
```

#### Image Transport
```cpp
// ROS1
image_transport::ImageTransport it(this->nh_);
this->pub_ = it.advertise(topic, queue_size);

// ROS2
auto img_transport = std::make_shared<image_transport::ImageTransport>(shared_from_this());
this->pub_ = std::make_shared<image_transport::Publisher>(
    img_transport->advertise(topic, queue_size));
```

### 5. dynamic_detector_node.cpp
**Changes:**
```cpp
// ROS1
ros::init(argc, argv, "node_name");
ros::NodeHandle nh;
Class detector(nh);
ros::spin();

// ROS2
rclcpp::init(argc, argv);
auto detector = std::make_shared<Class>();
rclcpp::spin(detector);
rclcpp::shutdown();
```

## Complete Conversion Checklist

### Core Changes Required
- [x] package.xml converted to format 3
- [x] CMakeLists.txt updated for ament_cmake
- [x] Header files updated with ROS2 includes
- [x] Main node file updated
- [ ] Complete dynamicDetector.cpp conversion (partial - needs full implementation)

### Remaining Work for dynamicDetector.cpp

Due to the file's size (1970 lines), the following functions need conversion:

1. **Detection Functions** - Minimal changes needed:
   - `uvDetect()`
   - `dbscanDetect()` 
   - `yoloDetectionTo3D()`
   - `filterBBoxes()`
   - `transformUVBBoxes()`
   - `projectDepthImage()`
   - `filterPoints()`
   - `clusterPointsAndBBoxes()`
   - `voxelFilter()`
   - `calcPcFeat()`

2. **Helper Functions** - Replace logging only:
   - `calBoxIOU()`
   - `getYolo3DBBox()` - Replace `ROS_ERROR` with `RCLCPP_ERROR`
   - `calculateMAD()`

3. **Tracking Functions** - Replace logging:
   - `boxAssociation()`
   - `boxAssociationHelper()`
   - `genFeat()`
   - `genFeatHelper()`
   - `linearProp()`
   - `findBestMatch()`
   - `kalmanFilterAndUpdateHist()`
   - `kalmanFilterMatrixVel()`
   - `kalmanFilterMatrixAcc()`
   - `getKalmanObservationVel()`
   - `getKalmanObservationAcc()`

4. **Visualization Functions** - Update message types:
   - `getDynamicPc()`
   - `publishUVImages()` - Already using cv_bridge (minimal changes)
   - `publishYoloImages()` - Already using cv_bridge (minimal changes)
   - `publishPoints()` - Update for ROS2 message types
   - `publish3dBox()` - Update for ROS2 message types
   - `publishHistoryTraj()` - Update for ROS2 message types
   - `publishVelVis()` - Update for ROS2 message types

5. **Utility Functions** - No changes needed:
   - `transformBBox()`
   - `isInFov()`
   - `getBestOverlapBBox()`
   - `updatePoseHist()`
   - `getDynamicObstacles()`
   - All inline helper functions

### Visualization Message Updates

```cpp
// ROS1
visualization_msgs::Marker marker;
marker.header.frame_id = "map";
ros::Time::now();

// ROS2  
visualization_msgs::msg::Marker marker;
marker.header.frame_id = "map";
this->now(); // or rclcpp::Clock().now()
```

### PCL Message Conversion

```cpp
// ROS1
sensor_msgs::PointCloud2 cloudMsg;
pcl::toROSMsg(cloud, cloudMsg);

// ROS2
sensor_msgs::msg::PointCloud2 cloudMsg;
pcl::toROSMsg(cloud, cloudMsg);
```

## Building the Package

### Setup ROS2 Workspace
```bash
# Navigate to your workspace
cd ~/ros2_ws/src

# Copy the converted package
cp -r /path/to/onboard_detector .

# Install dependencies
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y

# Build
colcon build --packages-select onboard_detector

# Source
source install/setup.bash
```

### Running the Node
```bash
ros2 run onboard_detector dynamic_detector_node

# With parameters
ros2 run onboard_detector dynamic_detector_node --ros-args -p onboard_detector/localization_mode:=0
```

## Additional Considerations

### 1. Launch Files
If you have ROS1 launch files (.launch), they need to be converted to Python launch files (.launch.py) for ROS2:

```python
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='onboard_detector',
            executable='dynamic_detector_node',
            name='dynamic_detector',
            parameters=[{
                'onboard_detector/localization_mode': 0,
                # ... other parameters
            }]
        )
    ])
```

### 2. tf2 vs tf
If using TF transforms, ensure you're using tf2 instead of tf:
- `#include <tf/transform_listener.h>` → `#include <tf2_ros/transform_listener.h>`

### 3. Image Encodings
The sensor_msgs image encodings remain the same in ROS2.

### 4. Time Handling
```cpp
// ROS1
ros::Time::now()
ros::Duration(1.0)

// ROS2
this->now()
rclcpp::Duration::from_seconds(1.0)
// or
std::chrono::seconds(1)
```

## Testing

1. Verify compilation: `colcon build --packages-select onboard_detector`
2. Check for warnings and resolve them
3. Test with simulated data or bag files
4. Verify all publishers and subscribers are working
5. Check parameter loading
6. Validate visualization outputs

## Known Issues / TODO

1. Complete implementation of all functions in dynamicDetector.cpp
2. Test message_filters synchronization with ROS2
3. Verify image_transport compatibility
4. Test YOLO integration (vision_msgs compatibility)
5. Create ROS2 launch files
6. Update documentation

## References

- [ROS2 Migration Guide](https://docs.ros.org/en/humble/The-ROS2-Project/Contributing/Migration-Guide.html)
- [rclcpp API Documentation](https://docs.ros.org/en/humble/p/rclcpp/)
- [ament_cmake User Documentation](https://docs.ros.org/en/humble/How-To-Guides/Ament-CMake-Documentation.html)
