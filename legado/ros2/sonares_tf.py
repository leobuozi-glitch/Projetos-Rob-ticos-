
import math

import rclpy
from rclpy.node import Node
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from geometry_msgs.msg import TransformStamped


def quaternion_from_euler(roll, pitch, yaw):
    """Converte ângulos de Euler para quaternion."""
    cr = math.cos(roll / 2.0)
    sr = math.sin(roll / 2.0)
    cp = math.cos(pitch / 2.0)
    sp = math.sin(pitch / 2.0)
    cy = math.cos(yaw / 2.0)
    sy = math.sin(yaw / 2.0)

    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy
    )


def quaternion_multiply(q1, q2):
    """Multiplica dois quaternions."""
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2

    return (
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
        w1*w2 - x1*x2 - y1*y2 - z1*z2
    )


class SonarTF(Node):

    def __init__(self):
        super().__init__('sonares_tf_broadcaster')

        self.broadcaster = StaticTransformBroadcaster(self)

        # Rotação para alinhar o eixo X do frame ROS
        # com o eixo Z local do sensor de proximidade.
        q_alinhamento = quaternion_from_euler(
            0.0,
            -math.pi / 2.0,
            0.0
        )

        # Posições e ângulos medidos no CoppeliaSim.
        # Os ângulos estão em graus.
        sensores = [
            {
                'nome': 'sonar_frente_centro',
                'pos': (0.172, 0.010, 0.056),
                'ang': (90.0, 0.0, 0.0)
            },
            {
                'nome': 'sonar_frente_esquerda',
                'pos': (0.114, 0.031, 0.056),
                'ang': (90.0, -40.0, 20.0)
            },
            {
                'nome': 'sonar_frente_direita',
                'pos': (0.236, 0.032, 0.055),
                'ang': (90.0, 29.499, 11.508)
            },
            {
                'nome': 'sonar_tras',
                'pos': (0.175, 0.200, 0.057),
                'ang': (-85.019, -0.435, -4.981)
            }
        ]

        transforms = []

        for sensor in sensores:
            transform = TransformStamped()

            transform.header.stamp = self.get_clock().now().to_msg()
            transform.header.frame_id = 'base_link'
            transform.child_frame_id = sensor['nome']

            transform.transform.translation.x = sensor['pos'][0]
            transform.transform.translation.y = sensor['pos'][1]
            transform.transform.translation.z = sensor['pos'][2]

            # Conversão dos ângulos de graus para radianos.
            alpha, beta, gamma = [
                math.radians(a) for a in sensor['ang']
            ]

            # Orientação original do CoppeliaSim.
            q_sensor = quaternion_from_euler(
                alpha, beta, gamma
            )

            # Orientação final do frame ROS do sonar.
            q_final = quaternion_multiply(
                q_sensor,
                q_alinhamento
            )

            transform.transform.rotation.x = q_final[0]
            transform.transform.rotation.y = q_final[1]
            transform.transform.rotation.z = q_final[2]
            transform.transform.rotation.w = q_final[3]

            transforms.append(transform)

        self.broadcaster.sendTransform(transforms)

        self.get_logger().info(
            'Transformacoes estaticas dos quatro sonares publicadas.'
        )


def main(args=None):
    rclpy.init(args=args)

    node = SonarTF()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
