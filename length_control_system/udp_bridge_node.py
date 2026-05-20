#!/usr/bin/env python3

import socket
import struct
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32

class UdpBridgeNode(Node):
    def __init__(self):
        super().__init__('udp_bridge_node')
        
        # Dichiarazione parametri
        self.declare_parameter('robot_ip', '127.0.0.1')
        self.declare_parameter('robot_port', 1025)
        self.declare_parameter('output_min', 40)
        self.declare_parameter('output_max', 100)
        self.declare_parameter('safe_stop_value', 0)
        
        # Lettura parametri
        self.robot_ip = self.get_parameter('robot_ip').value
        self.robot_port = self.get_parameter('robot_port').value
        self.output_min = self.get_parameter('output_min').value
        self.output_max = self.get_parameter('output_max').value
        self.safe_stop_value = self.get_parameter('safe_stop_value').value
        
        self.get_logger().info(f"UDP Bridge configurato su {self.robot_ip}:{self.robot_port}")
        self.get_logger().info(f"Limiti operativi: {self.output_min} - {self.output_max}")
        self.get_logger().info(f"Valore Safe Stop: {self.safe_stop_value}")
        
        # Inizializzazione Socket UDP
        try:
            self.udp_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        except Exception as e:
            self.get_logger().fatal(f"Errore nella creazione del socket UDP: {e}")
            raise e
            
        # Variabili di stato
        self.last_msg_time = self.get_clock().now()
        self.watchdog_triggered = False
        
        # Subscriber per l'effort del nostro PID standalone (Int32)
        self.subscription = self.create_subscription(
            Int32,
            '/control/pid_output',
            self.control_callback,
            10
        )
        
        # Timer Watchdog a 10 Hz (0.1 secondi)
        self.watchdog_timer = self.create_timer(0.1, self.watchdog_callback)

    def control_callback(self, msg):
        """ Riceve l'Int32 dal PID, valuta i limiti di sicurezza, e invia via UDP """
        self.last_msg_time = self.get_clock().now()
        
        # Se il watchdog era stato attivato, logghiamo il ripristino
        if self.watchdog_triggered:
            self.get_logger().info("Dati ricevuti dal PID. Ripristino del controllo.")
            self.watchdog_triggered = False

        raw_val = msg.data
        
        # La logica del ponte garantisce ulteriormente che si rispetti il range meccanico
        if raw_val < self.output_min:
            self.get_logger().warn(f"Valore {raw_val} sotto il minimo, forzato a {self.output_min}")
            final_val = self.output_min
        elif raw_val > self.output_max:
            self.get_logger().warn(f"Valore {raw_val} sopra il massimo, forzato a {self.output_max}")
            final_val = self.output_max
        else:
            final_val = raw_val

        self.send_udp(final_val)

    def watchdog_callback(self):
        """ Controlla se il PID ha smesso di inviare messaggi (timeout di 200ms) """
        time_since_last_msg = (self.get_clock().now() - self.last_msg_time).nanoseconds / 1e9
        
        if time_since_last_msg > 0.2:  # 200 ms timeout
            if not self.watchdog_triggered:
                self.get_logger().warn(f"TIMEOUT PID! Nessun messaggio da {time_since_last_msg:.2f}s. Attivazione SAFE STOP ({self.safe_stop_value})")
                self.watchdog_triggered = True
            
            # Invia il valore puro di sicurezza scavalcando i limiti operativi
            self.send_udp(self.safe_stop_value)

    def send_udp(self, value):
        """ Comprime in little-endian a 32bit e invia via UDP """
        try:
            raw_data = struct.pack('<i', value)
            self.udp_socket.sendto(raw_data, (self.robot_ip, self.robot_port))
        except Exception as e:
            # Non facciamo crashare il nodo, ma logghiamo l'anomalia di rete
            self.get_logger().error(f"Impossibile inviare pacchetto UDP: {e}")

    def destroy_node(self):
        self.get_logger().info("Chiusura socket UDP...")
        self.udp_socket.close()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = UdpBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Interruzione da tastiera...")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
