
import math
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.time import Time

from sensor_msgs.msg import Range, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header

from tf2_ros import Buffer, TransformListener
from tf2_ros import TransformException


class SonarPoints(Node):

    def __init__(self):
        super().__init__('sonar_points')

        # Buffer e listener para consultar as transformacoes TF.
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer, self
        )

        # Publicadores das nuvens de pontos.
        self.pub_base = self.create_publisher(
            PointCloud2,
            '/sonar/points_base',
            10
        )

        self.pub_odom = self.create_publisher(
            PointCloud2,
            '/sonar/points_odom',
            10
        )

        # Frames dos quatro sensores.
        self.sensores = {
            '/sonar/us_frente_meio': 'sonar_frente_centro',
            '/sonar/us_frente_esquerda': 'sonar_frente_esquerda',
            '/sonar/us_frente_direita': 'sonar_frente_direita',
            '/sonar/us_atras': 'sonar_tras'
        }

        # Ultimo ponto valido de cada sensor em base_link.
        self.pontos_base = {}

        # Mapa acumulado em odom.
        self.mapa = deque()
        self.celulas_mapa = set()
        self.max_pontos = 10000

        # Resolucao para evitar acumular pontos repetidos.
        self.resolucao = 0.02

        # Inscricoes nos quatro topicos.
        self.subscricoes = []

        for topico, frame in self.sensores.items():
            sub = self.create_subscription(
                Range,
                topico,
                lambda msg, f=frame: self.callback_sonar(msg, f),
                10
            )
            self.subscricoes.append(sub)

        self.get_logger().info(
            'No de pontos dos sonares inicializado.'
        )

    def rotacionar(self, ponto, q):
        """Aplica a rotacao de um quaternion a um ponto."""

        x, y, z = ponto
        qx = q.x
        qy = q.y
        qz = q.z
        qw = q.w

        tx = 2.0 * (qy*z - qz*y)
        ty = 2.0 * (qz*x - qx*z)
        tz = 2.0 * (qx*y - qy*x)

        rx = x + qw*tx + (qy*tz - qz*ty)
        ry = y + qw*ty + (qz*tx - qx*tz)
        rz = z + qw*tz + (qx*ty - qy*tx)

        return (rx, ry, rz)

    def aplicar_transformacao(self, ponto, transform):
        """Transforma um ponto para outro referencial."""

        rotacionado = self.rotacionar(
            ponto,
            transform.transform.rotation
        )

        tx = transform.transform.translation.x
        ty = transform.transform.translation.y
        tz = transform.transform.translation.z

        return (
            rotacionado[0] + tx,
            rotacionado[1] + ty,
            rotacionado[2] + tz
        )

    def publicar_nuvem(self, publicador, frame, pontos):
        """Publica uma nuvem PointCloud2."""

        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = frame

        nuvem = point_cloud2.create_cloud_xyz32(
            header,
            list(pontos)
        )

        publicador.publish(nuvem)

    def adicionar_ao_mapa(self, ponto):
        """Adiciona um ponto novo ao mapa, evitando repeticoes."""

        chave = (
            round(ponto[0] / self.resolucao),
            round(ponto[1] / self.resolucao),
            round(ponto[2] / self.resolucao)
        )

        if chave in self.celulas_mapa:
            return

        # Remove o ponto mais antigo se atingir o limite.
        if len(self.mapa) >= self.max_pontos:
            ponto_antigo, chave_antiga = self.mapa.popleft()
            self.celulas_mapa.discard(chave_antiga)

        self.mapa.append((ponto, chave))
        self.celulas_mapa.add(chave)

    def callback_sonar(self, msg, frame_sensor):

        distancia = msg.range

        # Ignora leituras invalidas e ausencia de deteccao.
        if not math.isfinite(distancia):
            return

        if distancia < msg.min_range:
            return

        if distancia >= msg.max_range:
            return

        try:
            # Transformacao do frame do sonar para base_link.
            tf_base_sensor = self.tf_buffer.lookup_transform(
                'base_link',
                frame_sensor,
                Time()
            )

            # O eixo X local do sonar representa a direcao
            # de medicao.
            ponto_sensor = (distancia, 0.0, 0.0)

            ponto_base = self.aplicar_transformacao(
                ponto_sensor,
                tf_base_sensor
            )

            # Guarda a ultima leitura de cada sonar.
            self.pontos_base[frame_sensor] = ponto_base

            # Transformacao de base_link para odom.
            tf_odom_base = self.tf_buffer.lookup_transform(
                'odom',
                'base_link',
                Time()
            )

            ponto_odom = self.aplicar_transformacao(
                ponto_base,
                tf_odom_base
            )

            # Acumula o ponto no mapa.
            self.adicionar_ao_mapa(ponto_odom)

            # Publica os pontos atuais em base_link.
            self.publicar_nuvem(
                self.pub_base,
                'base_link',
                self.pontos_base.values()
            )

            # Publica o mapa acumulado em odom.
            pontos_mapa = [
                item[0] for item in self.mapa
            ]

            self.publicar_nuvem(
                self.pub_odom,
                'odom',
                pontos_mapa
            )

        except TransformException as erro:
            self.get_logger().warning(
                'Nao foi possivel transformar o ponto: '
                + str(erro)
            )


def main(args=None):

    rclpy.init(args=args)

    node = SonarPoints()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
