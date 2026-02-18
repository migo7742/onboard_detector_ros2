from setuptools import setup
import os
from glob import glob

package_name = 'yolo_detector'

setup(
    name=package_name,
    version='0.0.1',
    # 自动查找包含 __init__.py 的文件夹
    packages=[package_name], 
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        
        # --- 关键：安装权重文件和配置文件到 install 目录 ---
        # 这样在运行节点时，可以通过 share 目录找到它们
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'weights'), glob('weights/*')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='migo',
    maintainer_email='migo@todo.todo',
    description='YOLOv11 Detector for ROS 2',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # 格式: 可执行名 = 包名.文件名:函数名
            'yolov11_detector_node = yolo_detector.yolov11_detector:main',
        ],
    },
)
