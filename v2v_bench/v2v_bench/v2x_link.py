"""Transport des messages ETSI encodés (UPER) entre deux machines, en UDP.

etsi_its_conversion ne fait pas de réseau : il publie/attend des udp_msgs/UdpPacket.
Ce nœud fait le lien avec un vrai socket UDP. C'est la SEULE brique à changer
pour passer à un OBU (changer dest / port, ou l'en-tête attendu par l'OBU).

  émetteur  : ros2 run v2x_link -p role:=send -p dest:=172.20.67.27
              /etsi_its_conversion/udp/out (UdpPacket) -> UDP dest:port
  récepteur : ros2 run v2x_link -p role:=recv
              UDP 0.0.0.0:port -> /etsi_its_conversion/udp/in (UdpPacket)
"""
import socket
import threading

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from udp_msgs.msg import UdpPacket


class V2xLink(Node):
    def __init__(self):
        super().__init__('v2x_link')
        p = self.declare_parameter
        self.role = p('role', 'send').value                  # send | recv
        self.dest = p('dest', '172.20.67.27').value
        self.port = p('port', 9102).value
        in_topic = p('ros_in', '/etsi_its_conversion/udp/out').value
        out_topic = p('ros_out', '/etsi_its_conversion/udp/in').value
        self.count = 0
        self.bytes = 0
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        if self.role == 'send':
            self.create_subscription(UdpPacket, in_topic, self.on_packet, 10)
            self.get_logger().info(f'v2x_link ENVOI : {in_topic} -> UDP {self.dest}:{self.port}')
        else:
            self.sock.bind(('0.0.0.0', self.port))
            self.pub = self.create_publisher(UdpPacket, out_topic, 10)
            threading.Thread(target=self.recv_loop, daemon=True).start()
            self.get_logger().info(f'v2x_link RÉCEPTION : UDP :{self.port} -> {out_topic}')

    def on_packet(self, msg):
        data = bytes(msg.data)
        self.sock.sendto(data, (self.dest, self.port))
        self.count += 1
        self.bytes += len(data)
        self.get_logger().info(f'{self.count} paquets envoyés, dernier : {len(data)} octets',
                               throttle_duration_sec=5.0)

    def recv_loop(self):
        while rclpy.ok():
            try:
                data, addr = self.sock.recvfrom(65535)
            except OSError:
                break
            msg = UdpPacket()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.address = addr[0]
            msg.src_port = addr[1]
            msg.data = list(data)
            self.pub.publish(msg)
            self.count += 1
            self.get_logger().info(f'{self.count} paquets reçus de {addr[0]}, dernier : {len(data)} octets',
                                   throttle_duration_sec=5.0)


def main():
    rclpy.init()
    node = V2xLink()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.sock.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
