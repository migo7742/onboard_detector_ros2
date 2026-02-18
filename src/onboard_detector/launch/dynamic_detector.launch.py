from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import FindPackageShare
import os


def generate_launch_description():
    """
    启动文件：onboard_detector
    单独启动动态障碍物检测器
    """
    
    # ==================== 获取包路径 ====================
    onboard_detector_share = FindPackageShare('onboard_detector').find('onboard_detector')
    
    # ==================== 默认配置文件路径 ====================
    default_detector_config = os.path.join(onboard_detector_share, 'detector_params.yaml')
    
    # ==================== 声明启动参数 ====================
    detector_params_file_arg = DeclareLaunchArgument(
        'detector_params_file',
        default_value=default_detector_config,
        description='onboard_detector 参数配置文件路径'
    )
    
    # ==================== 动态障碍物检测器节点 ====================
    detector_node = Node(
        package='onboard_detector',
        executable='dynamic_detector_node',
        name='dynamic_detector_node',
        output='screen',
        parameters=[LaunchConfiguration('detector_params_file')],
        remappings=[
            # 如果需要重映射话题，在这里添加
        ]
    )
    
    return LaunchDescription([
        detector_params_file_arg,
        detector_node,
    ])
