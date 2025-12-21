import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import socket
import struct
import threading
import time
import sys

class LidarDriverNode(Node):
    def __init__(self):
        super().__init__('lidar_driver_node')
        self.publisher_ = self.create_publisher(LaserScan, 'scan', 10)
        self.ip = "192.168.137.82"
        self.port = 2112
        self.sock = None
        self.running = True # スレッド終了フラグ
        
        self.start_hex = "A596ECF500000001000000006C0700000000000000000000000000000000000028000000E191ECF4"
        self.keep_alive_hex = "A596ECF500000001010000000A00000000000000000000000000000000000000280000008796ECF4"
        
        self.connect_and_start()

        # 受信用スレッド
        self.thread = threading.Thread(target=self.receive_loop, daemon=True)
        self.thread.start()

        # 維持パケット送信タイマー
        self.create_timer(1.0, self.send_keep_alive)

    def connect_and_start(self):
        if self.sock: 
            try: self.sock.close()
            except: pass
        
        while self.running and rclpy.ok():
            try:
                self.get_logger().info(f"Connecting to {self.ip}...")
                self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                self.sock.settimeout(1.0)
                self.sock.connect((self.ip, self.port))
                self.sock.sendall(bytes.fromhex(self.start_hex))
                self.get_logger().info("LiDAR Connected.")
                break
            except Exception as e:
                if not self.running: break
                time.sleep(2.0)

    def send_keep_alive(self):
        if not self.running: return
        try:
            if self.sock: self.sock.sendall(bytes.fromhex(self.keep_alive_hex))
        except:
            if self.running: self.connect_and_start()

    def receive_loop(self):
        while self.running:
            if not self.sock:
                time.sleep(0.1)
                continue
            try:
                header = self.recv_exact(40)
                if not header:
                    if self.running: self.connect_and_start()
                    continue
                
                if header[12:14] == b'\x85\x03':
                    total_len = struct.unpack('<I', header[32:36])[0]
                    payload = self.recv_exact(total_len - 40)
                    if payload: self.process_scan(payload)
                else:
                    total_len = struct.unpack('<I', header[32:36])[0]
                    skip = total_len - 40
                    if skip > 0: self.recv_exact(skip)
            except Exception:
                if self.running: time.sleep(0.01)

    def recv_exact(self, n):
        data = b''
        while len(data) < n and self.running:
            try:
                chunk = self.sock.recv(n - len(data))
                if not chunk: return None
                data += chunk
            except: return None
        return data

    def process_scan(self, payload):
        try:
            num_points = struct.unpack('<I', payload[20:24])[0]
            distances = struct.unpack(f'<{num_points}H', payload[24:24 + num_points*2])
            
            msg = LaserScan()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'laser_frame'
            msg.angle_min = -2.61666
            msg.angle_max = 2.61666
            msg.angle_increment = (msg.angle_max - msg.angle_min) / (num_points - 1)
            msg.range_min = 0.05
            msg.range_max = 30.0
            msg.ranges = [float(d) / 100.0 for d in distances]
            
            self.publisher_.publish(msg)
        except: pass

    def stop(self):
        """終了処理用のメソッド"""
        self.running = False
        if self.sock:
            try: self.sock.close()
            except: pass

def main(args=None):
    rclpy.init(args=args)
    node = LidarDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        # Ctrl+Cを受け取った際、まずノード側のループやソケットを止める
        node.get_logger().info("Keyboard Interrupt (SIGINT)")
    finally:
        # すでにシャットダウンされていないか確認して終了
        node.stop()
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()

if __name__ == '__main__':
    main()