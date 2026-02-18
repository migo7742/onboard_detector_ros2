from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import FindPackageShare
import os


def generate_launch_description():
    """
    启动文件：YOLO Detector
    单独启动 YOLO 检测器
    """
    
    # ==================== 获取包路径 ====================
    yolo_detector_share = FindPackageShare('yolo_detector').find('yolo_detector')
    
    # ==================== 默认配置文件路径 ====================
    # 注意：setup.py 中配置了 config 文件夹安装到 share/yolo_detector/config
    default_yolo_config = os.path.join(yolo_detector_share, 'config', 'yolo_params.yaml')
    
    # ==================== 声明启动参数 ====================
    yolo_params_file_arg = DeclareLaunchArgument(
        'yolo_params_file',
        default_value=default_yolo_config,
        description='YOLO detector 参数配置文件路径'
    )
    
    # ==================== YOLO 检测器节点 ====================
    yolo_node = Node(
        package='yolo_detector',
        executable='yolov11_detector_node',
        name='yolo_detector',
        output='screen',
        parameters=[LaunchConfiguration('yolo_params_file')],
        remappings=[
            # 如果需要重映射话题，在这里添加
        ]
    )
    
    return LaunchDescription([
        yolo_params_file_arg,
        yolo_node,
    ])
