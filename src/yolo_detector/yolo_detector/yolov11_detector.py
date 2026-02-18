#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

import cv2
import numpy as np
import torch
import os
import sys

from std_msgs.msg import Float64
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray, Detection2D, ObjectHypothesisWithPose
from cv_bridge import CvBridge

from ultralytics import YOLO

class YoloDetector(Node):
    def __init__(self):
        super().__init__('yolo_detector')
        self.get_logger().info("Initializing YOLOv11 Detector (ROS 2 Humble)...")

        # 1. 声明参数 (允许在 launch 文件中修改)
        self.declare_parameter('weight_path', 'weights/yolo11n.pt')
        self.declare_parameter('class_names_path', 'config/coco.names')
        self.declare_parameter('image_topic', '/camera/color/image_raw')
        self.declare_parameter('device', 'cuda' if torch.cuda.is_available() else 'cpu')
        self.declare_parameter('conf_thres', 0.25)
        self.declare_parameter('target_classes', ["person"])

        # 获取参数值
        weight_rel_path = self.get_parameter('weight_path').get_parameter_value().string_value
        class_names_rel_path = self.get_parameter('class_names_path').get_parameter_value().string_value
        self.img_topic = self.get_parameter('image_topic').get_parameter_value().string_value
        self.device = self.get_parameter('device').get_parameter_value().string_value
        self.conf_thres = self.get_parameter('conf_thres').get_parameter_value().double_value
        self.target_classes = self.get_parameter('target_classes').get_parameter_value().string_array_value

        # 处理路径 (兼容相对路径)
        # 假设脚本运行在包的根目录或通过 ros2 run 运行
        # 实际部署建议在 launch 文件中使用绝对路径
        curr_dir = os.path.dirname(os.path.abspath(__file__))
        weight_path = os.path.join(curr_dir, weight_rel_path)
        class_names_path = os.path.join(curr_dir, class_names_rel_path)

        # 2. 加载类别名称
        self.label_names = []
        if os.path.exists(class_names_path):
            with open(class_names_path, 'r') as f:
                self.label_names = [line.strip() for line in f.readlines()]
        else:
            self.get_logger().warn(f"Class names file not found at {class_names_path}. Using internal model classes.")

        # 3. 加载模型
        self.get_logger().info(f"Loading YOLO model from: {weight_path} on {self.device}")
        try:
            self.model = YOLO(weight_path)
            # 预热模型
            # self.model.predict(np.zeros((640, 640, 3), dtype=np.uint8), device=self.device, verbose=False)
        except Exception as e:
            self.get_logger().error(f"Failed to load model: {e}")
            sys.exit(1)

        # 4. 初始化 CV 工具
        self.br = CvBridge()
        self.img = None
        self.img_received = False

        # 5. 设置 QoS (这对接收摄像头数据很重要，通常摄像头是 Best Effort)
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # 6. 订阅与发布
        self.img_sub = self.create_subscription(
            Image,
            self.img_topic,
            self.image_callback,
            qos_profile
        )

        self.img_pub = self.create_publisher(Image, "yolo_detector/detected_image", 10)
        self.bbox_pub = self.create_publisher(Detection2DArray, "yolo_detector/detected_bounding_boxes", 10)
        self.time_pub = self.create_publisher(Float64, "yolo_detector/yolo_time", 1)

        # 7. 定时器 (30Hz) - 执行推理和发布
        # 在 ROS 2 中，建议将推理放在定时器中或直接在回调中（如果频率允许），
        # 这里保持原逻辑的解耦风格，但在一个循环中完成以保证数据同步。
        self.create_timer(0.033, self.process_loop)

    def image_callback(self, msg):
        try:
            self.img = self.br.imgmsg_to_cv2(msg, "bgr8")
            self.img_received = True
            self.current_header = msg.header # 保存 header 用于同步发布
        except Exception as e:
            self.get_logger().error(f"CV Bridge Error: {e}")

    def process_loop(self):
        if not self.img_received or self.img is None:
            return

        start_time = self.get_clock().now()

        # 1. 推理 (Inference)
        # Ultralytics 原生支持 numpy 数组，自动处理 resize 和 normalize
        results = self.model(self.img, device=self.device, conf=self.conf_thres, verbose=False, iou=0.45)
        
        # 2. 后处理 (Post-process)
        det_img = self.img.copy()
        bboxes_msg = Detection2DArray()
        bboxes_msg.header = self.current_header
        
        # YOLOv11 结果解析
        # results[0].boxes.data 包含 (x1, y1, x2, y2, conf, cls)
        
        result = results[0]
        boxes = result.boxes.cpu().numpy() # 转回 CPU 处理

        for box in boxes:
            x1, y1, x2, y2 = box.xyxy[0].astype(int)
            conf = box.conf[0]
            cls_id = int(box.cls[0])
            
            # 获取类别名称
            if self.label_names:
                category = self.label_names[cls_id] if cls_id < len(self.label_names) else str(cls_id)
            else:
                category = result.names[cls_id]

            # 过滤目标类别
            if category not in self.target_classes:
                continue

            # --- 可视化 (Drawing) ---
            cv2.rectangle(det_img, (x1, y1), (x2, y2), (255, 255, 0), 2)
            label = f"{category} {conf:.2f}"
            cv2.putText(det_img, label, (x1, y1 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

            # --- 构建 ROS 消息 (Vision Msgs) ---
            bbox_msg = Detection2D()
            bbox_msg.header = self.current_header
            
            # 构建假设 (Hypothesis)
            # 注意: Humble 版本 vision_msgs 结构
            hypothesis = ObjectHypothesisWithPose()
            hypothesis.hypothesis.class_id = category
            hypothesis.hypothesis.score = float(conf)
            bbox_msg.results.append(hypothesis)

            # 构建 BBox (Center, Size)
            # 原代码逻辑修正：vision_msgs 要求中心点，而非左上角
            w = x2 - x1
            h = y2 - y1
            cx = x1 + w / 2
            cy = y1 + h / 2

            bbox_msg.bbox.center.position.x = float(cx)
            bbox_msg.bbox.center.position.y = float(cy)
            bbox_msg.bbox.size_x = float(w)
            bbox_msg.bbox.size_y = float(h)

            bboxes_msg.detections.append(bbox_msg)

        # 3. 发布 (Publish)
        # 发布可视化图像
        self.img_pub.publish(self.br.cv2_to_imgmsg(det_img, "bgr8"))
        
        # 发布检测框数据
        self.bbox_pub.publish(bboxes_msg)

        # 发布耗时
        end_time = self.get_clock().now()
        duration = (end_time - start_time).nanoseconds / 1e9
        msg_time = Float64()
        msg_time.data = duration
        self.time_pub.publish(msg_time)

def main(args=None):
    rclpy.init(args=args)
    node = YoloDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
