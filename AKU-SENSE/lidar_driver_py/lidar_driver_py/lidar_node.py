import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import socket
import struct
import time

class LidarDriverNode(Node):
    def __init__(self):
        super().__init__('lidar_driver_node')
        self.publisher_ = self.create_publisher(LaserScan, 'scan', 10)
        self.ip = "192.168.137.82"
        self.port = 2112
        self.sock = None
        
        # 開始コマンド
        self.start_hex = "A596ECF500000001000000006C0700000000000000000000000000000000000028000000E191ECF4"
        # 維持パケット (あなたが解析してくれた Code 10)
        self.keep_alive_hex = "A596ECF500000001010000000A00000000000000000000000000000000000000280000008796ECF4"
        
        self.connect_and_start()
        
        # タイマー設定
        self.create_timer(0.001, self.receive_callback)
        self.create_timer(1.0, self.send_keep_alive)

    def connect_and_start(self):
        """接続が切れた際に再帰的に呼び出される再接続用関数"""
        if self.sock:
            try:
                self.sock.close()
            except:
                pass
        
        while rclpy.ok():
            try:
                self.get_logger().info(f"Connecting to {self.ip}...")
                self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                self.sock.settimeout(1.0)
                self.sock.connect((self.ip, self.port))
                
                # 開始コマンド送信
                self.sock.sendall(bytes.fromhex(self.start_hex))
                self.get_logger().info("LiDAR Connected and Started.")
                break # 接続成功したらループを抜ける
            except Exception as e:
                self.get_logger().error(f"Connect failed: {e}. Retrying in 2 seconds...")
                time.sleep(2.0)

    def send_keep_alive(self):
        """1秒おきに維持パケットを送信。失敗したら再接続へ"""
        try:
            if self.sock:
                self.sock.sendall(bytes.fromhex(self.keep_alive_hex))
        except Exception:
            self.get_logger().warn("Send failed. Reconnecting...")
            self.connect_and_start()

    def recv_exact(self, n):
        """TCPの分割パケット対策: 指定したバイト数を確実に受け取る"""
        data = b''
        while len(data) < n:
            try:
                chunk = self.sock.recv(n - len(data))
                if not chunk: return None
                data += chunk
            except:
                return None
        return data

    def receive_callback(self):
        if not self.sock: return
        
        try:
            # ヘッダー40バイト受信
            header = self.recv_exact(40)
            if not header:
                self.connect_and_start()
                return
            
            # 901番(距離データ)の場合
            if header[12:14] == b'\x85\x03':
                total_len = struct.unpack('<I', header[32:36])[0]
                payload = self.recv_exact(total_len - 40)
                if payload:
                    self.process_scan(payload)
            else:
                # 901以外は読み飛ばす
                total_len = struct.unpack('<I', header[32:36])[0]
                skip = total_len - 40
                if skip > 0: self.recv_exact(skip)
        except Exception:
            self.connect_and_start()

    def process_scan(self, payload):
        try:
            # 以前のコードの解析ロジック
            num_points = struct.unpack('<I', payload[20:24])[0]
            distances = struct.unpack(f'<{num_points}H', payload[24:24 + num_points*2])
            
            # --- 以前の動作設定を完全再現 ---
            msg = LaserScan()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'laser_frame'
            msg.angle_min = -2.61666 # -150 deg
            msg.angle_max = 2.61666  # 150 deg
            msg.angle_increment = (msg.angle_max - msg.angle_min) / (num_points - 1)
            msg.range_min = 0.05
            msg.range_max = 30.0
            msg.ranges = [float(d) / 100.0 for d in distances] # cm -> m
            
            self.publisher_.publish(msg)
        except:
            pass

def main():
    rclpy.init()
    node = LidarDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()

if __name__ == '__main__':
    main()