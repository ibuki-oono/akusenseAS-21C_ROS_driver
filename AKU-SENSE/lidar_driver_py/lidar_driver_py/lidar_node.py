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
        
        # ログから判明した「動く」開始コマンド
        self.start_hex = "A596ECF500000001000000006C0700000000000000000000000000000000000028000000E191ECF4"
        
        # 初回接続
        self.connect_to_lidar()
        
        # 高速受信タイマー
        self.create_timer(0.001, self.receive_callback)

    def connect_to_lidar(self):
        """切断時や起動時にLiDARと再接続する"""
        if self.sock:
            try:
                self.sock.close()
            except:
                pass
        
        while rclpy.ok():
            try:
                self.get_logger().info(f"Connecting to {self.ip}...")
                self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                # タイムアウト設定が重要（短すぎず長すぎず）
                self.sock.settimeout(1.0)
                self.sock.connect((self.ip, self.port))
                
                # 開始コマンドを送信
                self.sock.sendall(bytes.fromhex(self.start_hex))
                self.get_logger().info("Connected and Scan Started.")
                break
            except Exception as e:
                self.get_logger().error(f"Connect failed: {e}. Retrying in 2 seconds...")
                time.sleep(2.0)

    def recv_exact(self, n):
        """指定したバイト数を確実に受信する"""
        data = b''
        while len(data) < n:
            try:
                chunk = self.sock.recv(n - len(data))
                if not chunk:
                    return None # 相手が切断した
                data += chunk
            except socket.timeout:
                return None
            except Exception:
                return None
        return data

    def receive_callback(self):
        if not self.sock:
            return

        # 1. ヘッダー(40byte)を受信
        header_data = self.recv_exact(40)
        if not header_data:
            self.get_logger().warn("Connection lost. Reconnecting...")
            self.connect_to_lidar()
            return

        # ヘッダー解析 (コードと全長を取得)
        header = struct.unpack('<IIIIIIIIII', header_data)
        code = header[3]
        total_len = header[8]

        # 2. 距離データ(901)の処理
        if code == 901:
            payload_len = total_len - 40
            payload = self.recv_exact(payload_len)
            if not payload:
                return

            try:
                # 20byte目から点数、24byte目から距離(2byte * 点数)
                num_points = struct.unpack('<I', payload[20:24])[0]
                distances = struct.unpack(f'<{num_points}H', payload[24:24 + num_points*2])

                msg = LaserScan()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.header.frame_id = 'laser_frame'
                msg.angle_min = -2.61666 # -150 deg
                msg.angle_max = 2.61666  # 150 deg
                msg.angle_increment = (msg.angle_max - msg.angle_min) / (num_points - 1)
                msg.range_min = 0.05
                msg.range_max = 30.0
                msg.ranges = [float(d) / 100.0 for d in distances]
                
                self.publisher_.publish(msg)
            except Exception as e:
                self.get_logger().debug(f"Data parse error: {e}")
        
        else:
            # 901以外は読み飛ばす
            skip_len = total_len - 40
            if skip_len > 0:
                self.recv_exact(skip_len)

def main(args=None):
    rclpy.init(args=args)
    node = LidarDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.sock:
            node.sock.close()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()