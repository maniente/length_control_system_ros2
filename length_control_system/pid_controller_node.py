#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, Int32, Bool

class PidControllerNode(Node):
    def __init__(self):
        super().__init__('pid_controller_node')
        
        # Parametri PID
        self.declare_parameter('Kp', 1.0)
        self.declare_parameter('Ki', 0.0)
        self.declare_parameter('Kd', 0.0)
        self.declare_parameter('setpoint', 50.0)
        self.declare_parameter('output_min', 40)
        self.declare_parameter('output_max', 100)
        
        # Lettura iniziale
        self.Kp = self.get_parameter('Kp').value
        self.Ki = self.get_parameter('Ki').value
        self.Kd = self.get_parameter('Kd').value
        self.setpoint = self.get_parameter('setpoint').value
        self.out_min = self.get_parameter('output_min').value
        self.out_max = self.get_parameter('output_max').value
        
        # Variabili di stato PID
        self.integral = 0.0
        self.prev_error = 0.0
        self.last_msg_time = None
        self.is_enabled = True
        self.last_measurement = 0.0
        
        # Subscribers
        self.sub_measure = self.create_subscription(
            Float64, '/misura/lunghezza', self.measure_callback, 10)
        self.sub_enable = self.create_subscription(
            Bool, '/control/enable', self.enable_callback, 10)
            
        # Publisher
        self.pub_effort = self.create_publisher(Int32, '/control/pid_output', 10)
        
        # Loop di controllo a 15 Hz
        self.timer_period = 1.0 / 15.0
        self.timer = self.create_timer(self.timer_period, self.control_loop)
        
        self.get_logger().info("PID Controller inizializzato a 15 Hz (Standalone).")

    def measure_callback(self, msg):
        self.last_measurement = msg.data
        self.last_msg_time = self.get_clock().now()

    def enable_callback(self, msg):
        self.is_enabled = msg.data
        if not self.is_enabled:
            self.get_logger().warn("PID Controller DISABILITATO via topic.")
            self.integral = 0.0  # Reset accumulo
        else:
            self.get_logger().info("PID Controller ABILITATO.")

    def control_loop(self):
        # 1. Verifica se abilitato
        if not self.is_enabled:
            return  # Astenersi dal pubblicare per far innescare il watchdog UDP
            
        # 2. Verifica se le misurazioni sono aggiornate
        if self.last_msg_time is None:
            return
            
        time_since_last_msg = (self.get_clock().now() - self.last_msg_time).nanoseconds / 1e9
        if time_since_last_msg > 0.5:
            self.get_logger().warn("Timeout misure (>0.5s)! Interruzione pubblicazioni.")
            self.integral = 0.0
            return  # Astenersi dal pubblicare

        # Aggiornamento dinamico parametri (opzionale per tuning live)
        self.Kp = self.get_parameter('Kp').value
        self.Ki = self.get_parameter('Ki').value
        self.Kd = self.get_parameter('Kd').value
        self.setpoint = self.get_parameter('setpoint').value
        self.out_min = self.get_parameter('output_min').value
        self.out_max = self.get_parameter('output_max').value

        # 3. Calcolo PID
        error = self.setpoint - self.last_measurement
        
        p_term = self.Kp * error
        self.integral += error * self.timer_period
        i_term = self.Ki * self.integral
        
        derivative = (error - self.prev_error) / self.timer_period
        d_term = self.Kd * derivative
        
        output = p_term + i_term + d_term
        
        # 4. Clamping & Anti-Windup
        if output > self.out_max:
            output = self.out_max
            # Anti-windup: sottrai la parte in eccesso dall'integrale se lo stesso segno
            if error > 0:
                self.integral -= error * self.timer_period
        elif output < self.out_min:
            output = self.out_min
            if error < 0:
                self.integral -= error * self.timer_period
                
        self.prev_error = error
        
        # 5. Pubblicazione
        out_msg = Int32()
        out_msg.data = int(round(output))
        self.pub_effort.publish(out_msg)

def main(args=None):
    rclpy.init(args=args)
    node = PidControllerNode()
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
