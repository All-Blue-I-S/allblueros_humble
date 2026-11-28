#!/usr/bin/env python3

import os
import time
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy

from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray
from cv_bridge import CvBridge

from ultralytics import YOLO
from ultralytics.nn.modules import head, block


class YoloDetector(Node):

    def __init__(self):
        super().__init__('yolo_detector')

        self.bridge = CvBridge()

        # Configurações
        self.inference_hz = 5.0
        self.confidence = 0.30
        self.target_classes = [0]

        # Frame mais recente
        self.latest_frame = None
        self.latest_frame_id = 0
        self.frame_lock = threading.Lock()

        # Compatibilidade com modelo customizado
        head.Segment26 = head.Segment
        block.Proto26 = block.Proto

        # Carregamento YOLO
        script_dir = os.path.dirname(os.path.abspath(__file__))
        model_path = os.path.join(
            script_dir,
            "best.pt"
        )

        self.model = YOLO(model_path)

        self.get_logger().info("Modelo YOLO carregado")

        # QoS
        qos_img = QoSProfile(depth=1)
        qos_img.reliability = QoSReliabilityPolicy.BEST_EFFORT

        # Subscriber
        self.image_sub = self.create_subscription(
            Image,
            '/rov/camera/stereo/left/image_raw',
            self.image_callback,
            qos_img
        )

        # Publisher
        self.detection_pub = self.create_publisher(
            Float32MultiArray,
            '/yolo/detections',
            10
        )

        # Thread de inferência
        self.running = True

        self.inference_thread = threading.Thread(
            target=self.inference_loop,
            daemon=True
        )

        self.inference_thread.start()

        self.get_logger().info("YOLO Detector iniciado")

    # Recebe e armazena o frame mais recente
    def image_callback(self, msg):

        try:
            frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding="bgr8"
            )

            with self.frame_lock:
                self.latest_frame = frame
                self.latest_frame_id += 1

        except Exception as e:
            self.get_logger().error(
                f"Erro ao receber imagem: {e}"
            )

    # Loop independente de inferência
    def inference_loop(self):

        period = 1.0 / self.inference_hz
        last_frame_id = -1

        while self.running:

            start_time = time.monotonic()

            with self.frame_lock:

                if (
                    self.latest_frame is None
                    or self.latest_frame_id == last_frame_id
                ):
                    frame = None
                else:
                    frame = self.latest_frame.copy()
                    last_frame_id = self.latest_frame_id

            if frame is not None:
                self.run_inference(frame)

            elapsed = time.monotonic() - start_time
            time.sleep(max(0.0, period - elapsed))

    # Executa YOLO e publica as bounding boxes
    def run_inference(self, frame):

        msg = Float32MultiArray()

        try:
            results = self.model.predict(
                source=frame,
                conf=self.confidence,
                classes=self.target_classes,
                verbose=False
            )

            for result in results:
                for box in result.boxes:

                    x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()

                    confidence = float(box.conf[0])
                    class_id = int(box.cls[0])

                    # x1, y1, x2, y2, confidence, class_id
                    msg.data.extend([
                        float(x1),
                        float(y1),
                        float(x2),
                        float(y2),
                        confidence,
                        float(class_id)
                    ])

        except Exception as e:
            self.get_logger().error(
                f"Erro na inferência: {e}"
            )

        # Publica mesmo sem detecções
        self.detection_pub.publish(msg)

    def destroy_node(self):

        self.running = False

        if self.inference_thread.is_alive():
            self.inference_thread.join(timeout=2.0)

        super().destroy_node()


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
