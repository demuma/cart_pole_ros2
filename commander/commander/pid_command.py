#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState

class PidCommandNode(Node):
    def __init__(self):
        super().__init__('commander')
        
        # Initialisierung der Zustandswerte
        self.cart_pose_x = 0.0
        self.cart_velocity_x = 0.0
        self.pole_angle_y = 0.0
        self.pole_velocity_y = 0.0
        self.joint_state_received = False
        self.wait_cycles = 0

        # Regler-Sollwerte
        self.target_yaw_angle = 0.0
        self.target_cart_pose_x = 0.0
        
        # Integratoren und Fehlerspeicher
        self.integral_position_error = 0.0
        self.integral_yaw_error = 0.0
        self.last_error_yaw = 0.0
        self.last_error_pos = 0.0

        # PID Gains für das Pendel (Yaw / Pitch - je nach Achsendefinition)
        self.Kp_y = 8.0
        self.Ki_y = 0.0
        self.Kd_y = 1.5
        
        # PID Gains für den Wagen (Cart)
        self.Kp_p = 0.5
        self.Ki_p = 0
        self.Kd_p = 1.0
        
        self.time_interval = 0.005 # 200 Hz entspricht deinen 0.005s
        self.log_every_n_cycles = 200
        self.control_cycle = 0

        self.get_logger().info(
            f"\nCart position: Kp={self.Kp_p} Ki={self.Ki_p} Kd={self.Kd_p}\n"
            f"Pole yaw: Kp={self.Kp_y} Ki={self.Ki_y} Kd={self.Kd_y}\n"
        )

        # ROS 2 Publisher: Target-Topic für den JointGroupPositionController (erwartet MultiArray)
        self.pub_cart = self.create_publisher(Float64MultiArray, '/cart_controller/commands', 10)

        # ROS 2 Subscriber: Liest die echten Gelenkzustände direkt aus der Simulation
        self.sub_joint_states = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_states_callback,
            10
        )

        # ROS 2 Timer: Ersetzt die alte "while"-Schleife und triggert alle 5ms
        self.timer = self.create_timer(self.time_interval, self.control_cycle_callback)

    def joint_states_callback(self, msg):
        """Liest die Positionen und Geschwindigkeiten direkt aus den Gelenken aus."""
        try:
            cart_idx = msg.name.index('cart_joint')
            pole_idx = msg.name.index('pole_joint')

            self.cart_pose_x = msg.position[cart_idx]
            self.pole_angle_y = msg.position[pole_idx]

            # velocity may legally be empty in sensor_msgs/JointState.
            self.cart_velocity_x = (
                msg.velocity[cart_idx] if cart_idx < len(msg.velocity) else 0.0
            )
            self.pole_velocity_y = (
                msg.velocity[pole_idx] if pole_idx < len(msg.velocity) else 0.0
            )

            if not self.joint_state_received:
                self.get_logger().info(
                    f'Joint States empfangen: cart={self.cart_pose_x:.4f}, '
                    f'pole={self.pole_angle_y:.4f}'
                )
            self.joint_state_received = True
        except (ValueError, IndexError):
            self.get_logger().warning(
                f'Joint-State-Nachricht unvollstaendig; enthaltene Joints: {list(msg.name)}',
                throttle_duration_sec=5.0,
            )

    def control_cycle_callback(self):
        """Der eigentliche Regelkreis (wird mit 200Hz ausgeführt)."""
        if not self.joint_state_received:
            self.wait_cycles += 1
            if self.wait_cycles % self.log_every_n_cycles == 0:
                self.get_logger().warning(
                    'Warte auf /joint_states mit cart_joint und pole_joint; '
                    'es werden noch keine Befehle gesendet.'
                )
            return

        # 1. Berechnung für das Pendel (Yaw/Winkel-Korrektur)
        error_yaw = self.target_yaw_angle - self.pole_angle_y
        self.integral_yaw_error += (error_yaw + self.last_error_yaw) * self.time_interval / 2.0
        
        effort_yaw = -(self.Kp_y * error_yaw + 
                       self.Ki_y * self.integral_yaw_error +
                       self.Kd_y * (error_yaw - self.last_error_yaw) / self.time_interval)
        
        # 2. Berechnung für den Wagen (Positions-Korrektur)
        error_pos = self.target_cart_pose_x - self.cart_pose_x
        self.integral_position_error += (error_pos + self.last_error_pos) * self.time_interval / 2.0
        
        effort_pos = -(self.Kp_p * error_pos + 
                       self.Ki_p * self.integral_position_error +
                       self.Kd_p * (error_pos - self.last_error_pos) / self.time_interval)    
        
        # Gesamtkraft berechnen
        effort = effort_yaw + effort_pos
        
        # Fehler für den nächsten Schritt speichern
        self.last_error_yaw = error_yaw
        self.last_error_pos = error_pos
        
        # Den 200-Hz-Regelkreis nicht mit 200 Logzeilen pro Sekunde ausbremsen.
        self.control_cycle += 1
        if self.control_cycle % self.log_every_n_cycles == 0:
            self.get_logger().info(
                f'State: cart={self.cart_pose_x:3.4f} pole={self.pole_angle_y:3.4f} | '
                f'Effort: total={effort:3.4f} pos={effort_pos:3.4f} pole={effort_yaw:3.4f} | '
                f'Error: cart={error_pos:3.4f} pole={error_yaw:3.4f}'
            )
        
        # Befehl verpacken und senden (als Float64MultiArray)
        command_msg = Float64MultiArray()
        command_msg.data = [effort]
        self.pub_cart.publish(command_msg)


def main(args=None):
    rclpy.init(args=args)
    node = PidCommandNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
