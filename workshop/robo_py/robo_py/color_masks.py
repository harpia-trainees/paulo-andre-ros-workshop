"""Aula 4 — color_masks.

Lê a câmera (/camera/image_raw), separa cada cor com uma máscara HSV e publica
/vision/mask/<cor>: mono8, 255 onde a cor aparece e 0 no resto.
O que fazer com as máscaras (achar os cilindros) fica para a Aula 5.

Complete os TODO 1 a 6 (o 7 é extensão).
Rode com: ros2 run robo_py color_masks --ros-args -p use_sim_time:=true
"""
import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

# Limites HSV de cada cor, no formato [h_min, s_min, v_min, h_max, s_max, v_max].
# No OpenCV, H vai de 0 a 179 e S e V de 0 a 255.
# Se h_min > h_max, a faixa de matiz dá a volta no 180 (é o caso do vermelho).
CORES_PADRAO = {
    'vermelho': [170, 120, 70, 10, 255, 255],
    'verde': [40, 100, 50, 80, 255, 255],
    'azul': [100, 120, 50, 130, 255, 255],
    'amarelo': [20, 120, 80, 35, 255, 255],
}


class ColorMasks(Node):

    def __init__(self):
        super().__init__('color_masks')
        # Parâmetros prontos. Os limites são lidos a cada imagem, então dá para ajustá-los
        # com o nó rodando: ros2 param set /color_masks verde "[45, 100, 50, 85, 255, 255]"
        self.declare_parameter('kernel_size', 5)    # px: tamanho do elemento da morfologia
        for cor, limites in CORES_PADRAO.items():
            self.declare_parameter(cor, limites)
        self.bridge = CvBridge()

        self.mask_pubs = {
            cor: self.create_publisher(Image, f'/vision/mask/{cor}', 10) for cor in CORES_PADRAO
        }

        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)

    def mascara(self, hsv, limites):
        """Devolve a máscara (uint8, 0 ou 255) dos pixels de hsv dentro dos limites."""
        h_min, s_min, v_min, h_max, s_max, v_max = limites
        if h_min <= h_max:
            return cv2.inRange(hsv, (h_min, s_min, v_min), (h_max, s_max, v_max))
        else:
            return cv2.bitwise_or(
                cv2.inRange(hsv, (0, s_min, v_min), (h_max, s_max, v_max)),
                cv2.inRange(hsv, (h_min, s_min, v_min), (179, s_max, v_max))
            )

    def on_image(self, msg):
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)

        k = int(self.get_parameter('kernel_size').value)
        kernel = np.ones((k, k), np.uint8)
        pixels = []

        for cor in CORES_PADRAO:
            limites = self.get_parameter(cor).value
            if len(limites) != 6:
                self.get_logger().warn(f'{cor}: são 6 números', throttle_duration_sec=5.0)
                continue
            mask = self.mascara(hsv, limites)

            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

            mask_msg = self.bridge.cv2_to_imgmsg(mask, encoding='mono8')
            mask_msg.header = msg.header
            self.mask_pubs[cor].publish(mask_msg)

            n = cv2.countNonZero(mask)
            if n > 0:
                pixels.append(f'{cor}: {n} px')

        if pixels:
            self.get_logger().info('vejo ' + ', '.join(pixels), throttle_duration_sec=2.0)


def main(args=None):
    rclpy.init(args=args)
    node = ColorMasks()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
