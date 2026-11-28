#!/usr/bin/env python3

import cv2

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy

from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray
from cv_bridge import CvBridge


class ImageAnnotator(Node):

    def __init__(self):
        super().__init__('image_annotator')

        self.bridge = CvBridge()

        # Últimas bounding boxes recebidas
        self.last_boxes = []

        # QoS
        qos_img = QoSProfile(depth=1)
        qos_img.reliability = QoSReliabilityPolicy.RELIABLE

        # Subscriber de imagens
        self.image_sub = self.create_subscription(
            Image,
            '/rov/camera/stereo/left/image_raw',
            self.image_callback,
            qos_img
        )

        # Subscriber de detecções
        self.detection_sub = self.create_subscription(
            Float32MultiArray,
            '/yolo/detections',
            self.detection_callback,
            10
        )

        # Publisher de imagens anotadas
        self.image_pub = self.create_publisher(
            Image,
            '/detection/image',
            qos_img
        )

        self.get_logger().info("Image Annotator iniciado")

    # Atualiza as bounding boxes
    def detection_callback(self, msg):

        boxes = []

        data = msg.data

        # Cada detecção possui 6 valores
        for i in range(0, len(data), 6):

            if i + 5 >= len(data):
                break

            x1, y1, x2, y2, confidence, class_id = data[i:i+6]

            boxes.append((
                int(x1),
                int(y1),
                int(x2),
                int(y2),
                confidence,
                int(class_id)
            ))

        # Substitui as detecções anteriores.
        # Uma mensagem vazia limpa as caixas.
        self.last_boxes = boxes

    # Anota e publica todas as imagens recebidas
    def image_callback(self, msg):

        try:
            frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding="bgr8"
            )

            annotated_frame = frame.copy()

            for x1, y1, x2, y2, confidence, class_id in self.last_boxes:

                cv2.rectangle(
                    annotated_frame,
                    (x1, y1),
                    (x2, y2),
                    (0, 255, 0),
                    2
                )

                label = f"Class {class_id}: {confidence:.2f}"

                cv2.putText(
                    annotated_frame,
                    label,
                    (x1, max(y1 - 10, 0)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (0, 255, 0),
                    2
                )

            # Converte para ROS Image
            msg_out = self.bridge.cv2_to_imgmsg(
                annotated_frame,
                encoding="bgr8"
            )

            # Preserva o cabeçalho original
            msg_out.header = msg.header

            self.image_pub.publish(msg_out)

        except Exception as e:
            self.get_logger().error(
                f"Erro ao anotar imagem: {e}"
            )


def main(args=None):

    rclpy.init(args=args)

    node = ImageAnnotator()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
