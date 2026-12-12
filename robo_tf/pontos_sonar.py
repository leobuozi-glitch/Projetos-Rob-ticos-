"""Converte as leituras dos sonares em pontos nos referenciais base_link e odom.

Entradas : /sonar/<nome> (sensor_msgs/Range), TFs base_link->sonar_* (estáticas)
           e odom->base_link (odometria, publicada pelo CoppeliaSim).
Saídas   : /sonar/pontos_base  (PointCloud2, frame base_link) - leituras atuais
           /sonar/pontos_odom  (PointCloud2, frame odom)      - pontos acumulados
           /sonar/cones        (MarkerArray) - setor (cone) e arco de incerteza de cada sonar
           /sonar/arcos_odom   (Marker)      - arcos de incerteza acumulados no frame odom

Modelo: a leitura r é atribuída ao eixo do sonar, p_s = [r, 0, 0, 1]^T;
p_b = T_bs p_s ; p_o = T_ob(odometria) p_b. O obstáculo real está em algum
ponto do arco de raio r e abertura igual ao field_of_view.
"""
import math

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point
from rclpy.duration import Duration as RclDuration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, Range
from sensor_msgs_py import point_cloud2
from std_msgs.msg import ColorRGBA, Header
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from robo_tf import config


def tf_para_matriz(tf):
    q = tf.transform.rotation
    t = tf.transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    R = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = (t.x, t.y, t.z)
    return T


def cor(r, g, b, a=1.0):
    return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))


class PontosSonar(Node):
    def __init__(self):
        super().__init__('pontos_sonar')
        self.declare_parameter('config_file', config.caminho_padrao())
        cfg = config.carregar(self.get_parameter('config_file').value)
        self.frame_odom = cfg['odometria'].get('frame_odom', 'odom')
        self.frame_base = cfg['odometria'].get('frame_base', 'base_link')
        self.nomes = list(cfg['sonares']['nomes'])
        self.max_pontos = int(cfg['pontos'].get('max_pontos', 20000))
        csv = cfg['pontos'].get('csv_pontos', '') or ''
        self.csv = open(csv, 'w', encoding='utf-8') if csv else None
        if self.csv:
            self.csv.write('t,sonar,r,xb,yb,xo,yo\n')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.atual = {}          # nome -> (msg Range, ponto base ou None)
        self.acumulados = []     # pontos (x, y, z) em odom
        self.arcos = []          # segmentos de arco em odom (Point, Point)

        for nome in self.nomes:
            self.create_subscription(Range, f'/sonar/{nome}',
                                     lambda m, n=nome: self.cb_range(n, m), 10)

        self.pub_base = self.create_publisher(PointCloud2, '/sonar/pontos_base', 10)
        self.pub_odom = self.create_publisher(PointCloud2, '/sonar/pontos_odom', 10)
        self.pub_cones = self.create_publisher(MarkerArray, '/sonar/cones', 10)
        self.pub_arcos = self.create_publisher(Marker, '/sonar/arcos_odom', 10)
        self.create_timer(0.1, self.publicar)
        self.get_logger().info(f'Sonares: {self.nomes}')

    # -----------------------------------------------------------------
    def valida(self, m):
        return math.isfinite(m.range) and m.min_range <= m.range <= m.max_range

    def cb_range(self, nome, m):
        p_base = None
        if self.valida(m):
            try:
                T_bs = tf_para_matriz(self.tf_buffer.lookup_transform(
                    self.frame_base, m.header.frame_id, Time()))
                T_ob = tf_para_matriz(self.tf_buffer.lookup_transform(
                    self.frame_odom, self.frame_base, Time.from_msg(m.header.stamp),
                    timeout=RclDuration(seconds=0.05)))
            except TransformException as e:
                self.get_logger().warn(f'TF indisponível ({e})', throttle_duration_sec=2.0)
                self.atual[nome] = (m, None)
                return
            p_s = np.array([m.range, 0.0, 0.0, 1.0])
            p_base = T_bs @ p_s
            p_odom = T_ob @ p_base
            self.acumulados.append(tuple(p_odom[:3]))
            if len(self.acumulados) > self.max_pontos:
                self.acumulados = self.acumulados[-self.max_pontos:]
            # arco de incerteza do cone no frame odom
            T_os = T_ob @ T_bs
            arco = self.pontos_arco(m.range, m.field_of_view, 7)
            arco_o = [T_os @ np.array([p.x, p.y, p.z, 1.0]) for p in arco]
            for a, b in zip(arco_o[:-1], arco_o[1:]):
                self.arcos.append((Point(x=a[0], y=a[1], z=a[2]), Point(x=b[0], y=b[1], z=b[2])))
            self.arcos = self.arcos[-3 * self.max_pontos:]
            if self.csv:
                t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
                self.csv.write(f'{t:.4f},{nome},{m.range:.4f},{p_base[0]:.4f},{p_base[1]:.4f},'
                               f'{p_odom[0]:.4f},{p_odom[1]:.4f}\n')
        self.atual[nome] = (m, p_base)

    @staticmethod
    def pontos_arco(r, fov, n):
        return [Point(x=r * math.cos(a), y=r * math.sin(a), z=0.0)
                for a in np.linspace(-fov / 2, fov / 2, n)]

    # -----------------------------------------------------------------
    def publicar(self):
        agora = self.get_clock().now().to_msg()

        pts_base = [tuple(p[:3]) for (_, p) in self.atual.values() if p is not None]
        self.pub_base.publish(point_cloud2.create_cloud_xyz32(
            Header(stamp=agora, frame_id=self.frame_base), pts_base))
        self.pub_odom.publish(point_cloud2.create_cloud_xyz32(
            Header(stamp=agora, frame_id=self.frame_odom), self.acumulados))

        ma = MarkerArray()
        for i, (nome, (m, p)) in enumerate(self.atual.items()):
            valido = p is not None
            r = m.range if valido else m.max_range
            # setor (cone) do campo de visão
            setor = Marker(header=Header(stamp=m.header.stamp, frame_id=m.header.frame_id),
                           ns='cone', id=i, type=Marker.TRIANGLE_LIST, action=Marker.ADD)
            setor.pose.orientation.w = 1.0
            setor.scale.x = setor.scale.y = setor.scale.z = 1.0
            setor.color = cor(0.1, 0.6, 1.0, 0.25) if valido else cor(0.5, 0.5, 0.5, 0.08)
            arco = self.pontos_arco(r, m.field_of_view, 16)
            for a, b in zip(arco[:-1], arco[1:]):
                setor.points += [Point(), a, b]
            setor.lifetime = Duration(sec=0, nanosec=300_000_000)
            ma.markers.append(setor)
            # arco na distância medida = lugar geométrico possível do obstáculo
            linha = Marker(header=setor.header, ns='arco', id=i, type=Marker.LINE_STRIP,
                           action=Marker.ADD if valido else Marker.DELETE)
            linha.pose.orientation.w = 1.0
            linha.scale.x = 0.01
            linha.color = cor(1.0, 0.2, 0.1, 1.0)
            linha.points = arco
            linha.lifetime = setor.lifetime
            ma.markers.append(linha)
        self.pub_cones.publish(ma)

        if self.arcos:
            mk = Marker(header=Header(stamp=agora, frame_id=self.frame_odom), ns='arcos_odom', id=0,
                        type=Marker.LINE_LIST, action=Marker.ADD)
            mk.pose.orientation.w = 1.0
            mk.scale.x = 0.004
            mk.color = cor(1.0, 0.5, 0.0, 0.35)
            for a, b in self.arcos:
                mk.points += [a, b]
            self.pub_arcos.publish(mk)

    def destroy_node(self):
        if self.csv:
            self.csv.close()
        super().destroy_node()


def main():
    rclpy.init()
    no = PontosSonar()
    try:
        rclpy.spin(no)
    except KeyboardInterrupt:
        pass
    finally:
        no.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
