import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from sensor_msgs.msg import LaserScan
import yaml
import os

class HsrBringMeController(Node):
    def __init__(self):
        super().__init__('hsr_bring_me_controller')
        
        # 1. 座標データの読み込み
        yaml_path = os.path.expanduser('~/colcon_ws/src/sobits_navigation_stack/sobits_slam/location/location_example.yaml')
        with open(yaml_path, 'r') as f:
            config = yaml.safe_load(f)
            self.poses = config['location_pose']

        # 2. Nav2 アクションクライアントの作成
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        
        # 3. LiDAR サブスクライバの作成
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        
        # ステートの定義
        self.STATE_NAV_TO_DOOR = "NAV_TO_DOOR"          # opendoorへ移動中
        self.STATE_WAIT_DOOR_OPEN = "WAIT_DOOR_OPEN"    # ドアオープン待機中
        self.STATE_NAV_TO_HUMAN = "NAV_TO_HUMAN"        # humandetectionへ移動中
        self.STATE_HUMAN_DETECT = "HUMAN_DETECT"        # 到着してYOLOで人を探す
        
        # 初期状態を設定
        self.current_state = self.STATE_NAV_TO_DOOR
        
        # フラグやカウンターの管理
        self.nav_success = False
        self.door_initially_closed = False
        self.open_counter = 0
        
        # 最初の行動：ノード起動と同時に opendoor への移動を開始
        self.get_logger().info("=== 競技開始: opendoor へ移動を開始します ===")
        # self.send_navigation_goal("opendoor")

        # 状態監視用のタイマー (0.5秒周期)
        self.timer = self.create_timer(0.5, self.control_loop)

    def control_loop(self):
        """ 各ステートの完了判定と遷移を管理するメインループ """
        
        # 【ステート1】opendoor への移動中
        if self.current_state == self.STATE_NAV_TO_DOOR:
            self.nav_success = True
            if self.nav_success:
                self.get_logger().info("opendoor 地点に到着しました。ドアの開放を待機します。")
                self.nav_success = False
                self.current_state = self.STATE_WAIT_DOOR_OPEN

        # 【ステート2】ドアオープン待機中 (判定自体は scan_callback で行われます)
        elif self.current_state == self.STATE_WAIT_DOOR_OPEN:
            # scan_callback 内でドアが空いたと判断されたら、ここをスキップして次のステートへ行く
            pass

        # 【ステート3】humandetection への移動中
        elif self.current_state == self.STATE_NAV_TO_HUMAN:
            if self.nav_success:
                self.get_logger().info("humandetection 地点に到着しました！次フェーズ（YOLO人の左右検知）へ移ります。")
                self.nav_success = False
                self.current_state = self.STATE_HUMAN_DETECT
                # ここでYOLOを起動する関数などを呼び出す

    def scan_callback(self, msg):
        """ LiDARのデータ処理。ステートが WAIT_DOOR_OPEN の時だけ動作する """
        if self.current_state != self.STATE_WAIT_DOOR_OPEN:
            return

        # 正面中央付近の距離を取得
        mid_idx = len(msg.ranges) // 2
        front_ranges = msg.ranges[mid_idx - 2 : mid_idx + 3]
        valid_ranges = [r for r in front_ranges if msg.range_min < r < msg.range_max]
        
        if not valid_ranges:
            return
            
        front_distance = sum(valid_ranges) / len(valid_ranges)

        # ドアが閉まっている状態のロック
        if not self.door_initially_closed:
            if front_distance <= 1.5:
                self.door_initially_closed = True
                self.get_logger().info(f"閉まったドアを確認 ({front_distance:.2f}m)。")
            return

        # 3.0m以上開いたらカウント
        if front_distance >= 0.5:
            self.open_counter += 1
            if self.open_counter >= 3:
                self.get_logger().info("★★★ ドアオープン検知！ humandetectionへ移動します ★★★")
                self.send_navigation_goal("humandetection")
                self.current_state = self.STATE_NAV_TO_HUMAN
        else:
            self.open_counter = 0

    def send_navigation_goal(self, pose_name):
        """ YAMLから座標を取得してNav2に送信する共通関数 """
        if pose_name not in self.poses:
            self.get_logger().error(f"座標 {pose_name} が見つかりません")
            return

        pose_data = self.poses[pose_name]
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = pose_data['frame_id']
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        
        goal_msg.pose.pose.position.x = pose_data['translation']['x']
        goal_msg.pose.pose.position.y = pose_data['translation']['y']
        goal_msg.pose.pose.orientation.z = pose_data['rotation']['z']
        goal_msg.pose.pose.orientation.w = pose_data['rotation']['w']

        self.nav_client.wait_for_server()
        future = self.nav_client.send_goal_async(goal_msg)
        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.get_nav_result_callback)

    def get_nav_result_callback(self, future):
        # 移動が無事完了したらフラグを立てる
        self.nav_success = True

def main(args=None):
    rclpy.init(args=args)
    node = HsrBringMeController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

