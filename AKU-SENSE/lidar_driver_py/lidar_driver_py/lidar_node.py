import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import socket
import struct
import threading
import time

class LidarDriverNode(Node):
    def __init__(self):
        super().__init__('lidar_node')
        
        # --- パラメータの宣言と取得 ---
        self.declare_parameter('lidar_ip', '192.168.1.0')
        self.declare_parameter('lidar_port', 2112)
        # 制限する角度のデフォルト値（LiDARの最大範囲）
        self.declare_parameter('angle_min_limit', -2.61666) # -150 deg
        self.declare_parameter('angle_max_limit', 2.61666)  #  150 deg
        
        self.ip = self.get_parameter('lidar_ip').get_parameter_value().string_value
        self.port = self.get_parameter('lidar_port').get_parameter_value().integer_value
        self.limit_min = self.get_parameter('angle_min_limit').get_parameter_value().double_value
        self.limit_max = self.get_parameter('angle_max_limit').get_parameter_value().double_value
        
        self.get_logger().info(f"Target: {self.ip}:{self.port}, Output Range: {self.limit_min} to {self.limit_max}")

        self.publisher_ = self.create_publisher(LaserScan, 'scan', 10)
        self.sock = None
        self.running = True
        
        self.start_hex = "A596ECF500000001000000006C0700000000000000000000000000000000000028000000E191ECF4"
        self.keep_alive_hex = "A596ECF500000001010000000A00000000000000000000000000000000000000280000008796ECF4"
        
        self.connect_and_start()
        self.thread = threading.Thread(target=self.receive_loop, daemon=True)
        self.thread.start()
        self.create_timer(1.0, self.send_keep_alive)

    # ... (connect_and_start, send_keep_alive, receive_loop, recv_exact 等は変更なし)

    def process_scan(self, payload):
        try:
            num_points = struct.unpack('<I', payload[20:24])[0]
            distances_raw = struct.unpack(f'<{num_points}H', payload[24:24 + num_points*2])
            
            # 元のLiDARの仕様（-150〜150度、全300度）
            full_min = -2.61666
            full_max = 2.61666
            full_increment = (full_max - full_min) / (num_points - 1)
            
            # --- 角度フィルタリング（スライス処理） ---
            # 指定された制限角度が元の範囲内に収まるように補正
            target_min = max(full_min, self.limit_min)
            target_max = min(full_max, self.limit_max)
            
            # 指定角度に相当するインデックスを計算
            start_idx = int((target_min - full_min) / full_increment)
            end_idx = int((target_max - full_min) / full_increment)
            
            # 範囲外エラー防止
            start_idx = max(0, min(num_points - 1, start_idx))
            end_idx = max(0, min(num_points - 1, end_idx))
            
            # データの切り出し
            filtered_ranges = [float(d) / 100.0 for d in distances_raw[start_idx : end_idx + 1]]
            
            # メッセージ作成
            msg = LaserScan()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'laser_frame'
            
            # パブリッシュするデータの角度情報を更新
            msg.angle_min = full_min + (start_idx * full_increment)
            msg.angle_max = full_min + (end_idx * full_increment)
            msg.angle_increment = full_increment
            
            msg.range_min = 0.05
            msg.range_max = 30.0
            msg.ranges = filtered_ranges
            
            self.publisher_.publish(msg)
            
        except Exception as e:
            self.get_logger().debug(f"Filter error: {e}")

    # (以下、connect_and_start, recv_exact, stop, main等は前回のスレッド版を維持)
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
            except Exception:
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

    def stop(self):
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
        node.get_logger().info("Keyboard Interrupt (SIGINT)")
    finally:
        node.stop()
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()

if __name__ == '__main__':
    main()