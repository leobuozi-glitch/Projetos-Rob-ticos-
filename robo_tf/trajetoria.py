"""Gera trajetórias de teste em malha aberta publicando /cmd_vel.

Parâmetros:
  tipo   : 'reta' | 'quadrado' | 'circulo'
  v      : velocidade linear (m/s)
  w      : velocidade angular nas curvas (rad/s)
  lado   : comprimento da reta / lado do quadrado (m)
  voltas : número de voltas (quadrado/círculo)
  espera : tempo inicial parado (s)

Usa o tempo da simulação (use_sim_time) para cronometrar cada trecho.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class Trajetoria(Node):
    def __init__(self):
        super().__init__('trajetoria')
        self.declare_parameter('tipo', 'quadrado')
        self.declare_parameter('v', 0.15)
        self.declare_parameter('w', 0.8)
        self.declare_parameter('lado', 1.0)
        self.declare_parameter('voltas', 1)
        self.declare_parameter('espera', 1.0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        tipo, v, w = g('tipo'), float(g('v')), float(g('w'))
        lado, voltas, espera = float(g('lado')), int(g('voltas')), float(g('espera'))

        # lista de trechos (duração, v, w)
        trechos = [(espera, 0.0, 0.0)]
        if tipo == 'reta':
            trechos.append((lado / v, v, 0.0))
        elif tipo == 'quadrado':
            for _ in range(4 * voltas):
                trechos.append((lado / v, v, 0.0))
                trechos.append(((math.pi / 2) / w, 0.0, w))
        elif tipo == 'circulo':
            trechos.append((2 * math.pi * voltas / w, v, w))
        else:
            raise ValueError(f'tipo desconhecido: {tipo}')
        self.trechos = trechos
        self.total = sum(t[0] for t in trechos)

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.t0 = None
        self.fim = False
        self.create_timer(0.02, self.passo)
        self.get_logger().info(f'Trajetória "{tipo}": {len(trechos) - 1} trechos, {self.total:.1f} s')

    def passo(self):
        agora = self.get_clock().now().nanoseconds * 1e-9
        if agora <= 0.0:          # aguardando /clock do CoppeliaSim
            return
        if self.t0 is None:
            self.t0 = agora
        t = agora - self.t0
        msg = Twist()
        acc = 0.0
        for dur, v, w in self.trechos:
            if t < acc + dur:
                msg.linear.x, msg.angular.z = v, w
                break
            acc += dur
        else:
            if not self.fim:
                self.get_logger().info('Trajetória concluída: robô parado.')
            self.fim = True
        self.pub.publish(msg)


def main():
    rclpy.init()
    no = Trajetoria()
    try:
        rclpy.spin(no)
    except KeyboardInterrupt:
        pass
    finally:
        no.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
