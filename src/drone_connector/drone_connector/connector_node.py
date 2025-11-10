#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from std_msgs.msg import Empty, Bool, String  # String no se usa; solo por si quieres cambiar luego

class DroneConnector(Node):
    """
    Nodo 1 (connection):
      - Modo A (por defecto): source=/tello/connected (Bool)  -> re-publica /tello/connection_status (Bool).
      - Modo B (legacy):      source=/tello/state (Empty)     -> usa timeout para derivar Bool y publicar /tello/connection_status.
    """

    def __init__(self):
        super().__init__('drone_connector')

        ######### PARÁMETROS #########
        self.declare_parameter('source_topic', '/tello/connected')   # Bool por defecto
        self.declare_parameter('source_type', 'bool')                # 'bool' | 'empty'
        self.declare_parameter('status_topic', '/tello/connection_status')
        self.declare_parameter('timeout_sec', 3.0)                   # solo aplica en modo 'empty'
        self.declare_parameter('status_rate_hz', 1.0)                # solo aplica en modo 'empty'

        source_topic   = self.get_parameter('source_topic').get_parameter_value().string_value
        source_type    = self.get_parameter('source_type').get_parameter_value().string_value.lower().strip()
        status_topic   = self.get_parameter('status_topic').get_parameter_value().string_value
        self.timeout   = Duration(seconds=float(self.get_parameter('timeout_sec').value))
        status_period  = 1.0 / max(0.1, float(self.get_parameter('status_rate_hz').value))

        ######### QoS #########
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        status_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        ######### PUBLICADOR #########
        self.pub_status = self.create_publisher(Bool, status_topic, status_qos)

        ######### MODO A: fuente Bool (passthrough inmediato) #########
        self._last_life: Time = Time()   # usado solo en modo 'empty'
        self._timer = None

        if source_type == 'bool':
            self.create_subscription(Bool, source_topic, self._on_connected_bool, sensor_qos)
            self.get_logger().info(f"[connector] Modo BOOL: {source_topic} (Bool) -> {status_topic} (Bool)")
        else:
            ######### MODO B: fuente Empty (pulsos) con timeout #########
            self.create_subscription(Empty, source_topic, self._on_state_pulse, sensor_qos)
            self._timer = self.create_timer(status_period, self._tick_status_from_timeout)
            self.get_logger().info(
                f"[connector] Modo EMPTY: {source_topic} (Empty) -> {status_topic} (Bool) "
                f"con timeout={self.timeout.nanoseconds/1e9:.1f}s @ {1.0/status_period:.1f} Hz"
            )

    ######### CALLBACKS #########
    def _on_connected_bool(self, msg: Bool):
        # Re-publica tal cual
        self.pub_status.publish(msg)

    def _on_state_pulse(self, _msg: Empty):
        # Marca vida al recibir un pulso
        self._last_life = self.get_clock().now()

    ######### TIMER (solo modo 'empty') #########
    def _tick_status_from_timeout(self):
        if self._last_life.nanoseconds == 0:
            connected = False
        else:
            connected = (self.get_clock().now() - self._last_life) < self.timeout
        self.pub_status.publish(Bool(data=connected))

def main(args=None):
    rclpy.init(args=args)
    node = DroneConnector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

