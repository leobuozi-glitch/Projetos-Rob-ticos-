"""Publica as TFs estáticas base_link -> sonar_<nome> (extrínsecos do CAD).

Lê os extrínsecos do mesmo config/params.yaml usado pelo CoppeliaSim,
garantindo que o sensor simulado e a TF publicada coincidam.
"""
import os

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

from robo_tf import config


class TfSonares(Node):
    def __init__(self):
        super().__init__('tf_sonares')
        self.declare_parameter('config_file', config.caminho_padrao())
        self.caminho = self.get_parameter('config_file').value
        self.br = StaticTransformBroadcaster(self)
        self.mtime = None
        self.publicar()
        # o CoppeliaSim (re)gera extrinsecos_cena.yaml ao iniciar a simulação
        self.create_timer(1.0, self.verificar)

    def verificar(self):
        arq = config.arquivo_extrinsecos_cena(self.caminho)
        m = os.path.getmtime(arq) if os.path.exists(arq) else None
        if m != self.mtime:
            self.publicar()

    def publicar(self):
        arq = config.arquivo_extrinsecos_cena(self.caminho)
        self.mtime = os.path.getmtime(arq) if os.path.exists(arq) else None
        cfg = config.carregar(self.caminho)
        base = cfg['odometria'].get('frame_base', 'base_link')
        tfs = []
        for nome, (x, y, z, r, p, yw) in config.extrinsecos(cfg, self.caminho).items():
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = base
            t.child_frame_id = 'sonar_' + nome
            t.transform.translation.x = float(x)
            t.transform.translation.y = float(y)
            t.transform.translation.z = float(z)
            qx, qy, qz, qw = config.quat_rpy(r, p, yw)
            t.transform.rotation.x = qx
            t.transform.rotation.y = qy
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
            tfs.append(t)
            self.get_logger().info(
                f'{base} -> sonar_{nome}: xyz=({x:.3f}, {y:.3f}, {z:.3f}) yaw={yw * 57.2958:.1f} graus')
        self.br.sendTransform(tfs)


def main():
    rclpy.init()
    no = TfSonares()
    try:
        rclpy.spin(no)
    except KeyboardInterrupt:
        pass
    finally:
        no.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
