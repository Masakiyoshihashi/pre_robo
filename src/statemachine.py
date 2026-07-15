import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped
import yaml
import os

class BringMeController(Node):
    def __init__(self):
        super().__init__('bring_me_controller')
        
        # 1. 登録した座標ファイルの読み込み (パスは環境に合わせて調整してください)
        yaml_path = os.path.expanduser('~/colcon_ws/src/sobits_speech_recognition/config/location_pose.yaml')
        with open(yaml_path, 'r') as f:
            config = yaml.safe_load(f)
            self.poses = config['location_pose']

        # 2. Nav2のAction Clientの作成
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        
        # 3. ステートの初期化
        self.STATE_START = "START"
        self.STATE_GO_TO_HUMAN = "GO_TO_HUMAN"
        self.STATE_WHISPER = "WHISPER"
        self.STATE_GO_TO_ROOM = "GO_TO_ROOM"
        self.STATE_GO_BACK_TO_HUMAN = "GO_BACK_TO_HUMAN"
        self.STATE_EXIT = "EXIT"
        
        self.current_state = self.STATE_START
        self.target_room_pose_name = "" # "kitchenpose" または "livingroompose" が入る

        # メインループのタイマー (1秒周期)
        self.timer = self.create_timer(1.0, self.control_loop)
        self.nav_goal_handle = None
        self.nav_success = False

    def control_loop(self):
        if self.current_state == self.STATE_START:
            self.get_logger().info("=== 競技開始 ===")
            # ドアが開いた判定（またはキーボード入力など）があったら次へ
            self.get_logger().info("ユーザーの場所（humandetection）へ移動します。")
            self.send_navigation_goal("humandetection")
            self.current_state = self.STATE_GO_TO_HUMAN

        elif self.current_state == self.STATE_GO_TO_HUMAN:
            if self.nav_success:
                self.get_logger().info("ユーザーの前に到着しました。")
                self.nav_success = False
                self.current_state = self.STATE_WHISPER
                self.start_whisper_recognition()

        elif self.current_state == self.STATE_WHISPER:
            # 本来はWhisperのService/Actionの完了コールバックで処理しますが、流れのイメージです
            # 例: Whisperが "Go to the kitchen" と認識したと仮定
            whisper_result = "Go to the kitchen, bring me the green tea." 
            
            # テキストから部屋を判定して、移動先の座標名を決める
            if "kitchen" in whisper_result.lower():
                self.target_room_pose_name = "kitchenpose"
            elif "living" in whisper_result.lower():
                self.target_room_pose_name = "livingroompose"

            if self.target_room_pose_name:
                self.get_logger().info(f"{self.target_room_pose_name} へ移動を開始します。")
                self.send_navigation_goal(self.target_room_pose_name)
                self.current_state = self.STATE_GO_TO_ROOM

        elif self.current_state == self.STATE_GO_TO_ROOM:
            if self.nav_success:
                self.get_logger().info("目的の部屋に到着しました。物体認識・把持フェーズへ移行します。")
                # ここでYOLOやアームの処理を呼び出す
                # 掴み終わったら次のステートへ
                # self.current_state = self.STATE_GO_BACK_TO_HUMAN

    def send_navigation_goal(self, pose_name):
        """ YAMLから座標を取得してNav2にゴールを送信する関数 """
        if pose_name not in self.poses:
            self.get_logger().error(f"座標名 {pose_name} がYAMLに見つかりません！")
            return

        pose_data = self.poses[pose_name]
        
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = pose_data['frame_id']
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        
        # 翻訳（位置）の設定
        goal_msg.pose.pose.position.x = pose_data['translation']['x']
        goal_msg.pose.pose.position.y = pose_data['translation']['y']
        goal_msg.pose.pose.position.z = pose_data['translation']['z']
        
        # 回転（クォータニオン）の設定
        goal_msg.pose.pose.orientation.x = pose_data['rotation']['x']
        goal_msg.pose.pose.orientation.y = pose_data['rotation']['y']
        goal_msg.pose.pose.orientation.z = pose_data['rotation']['z']
        goal_msg.pose.pose.orientation.w = pose_data['rotation']['w']

        self.get_logger().info(f"Nav2にゴール送信中: {pose_name}")
        self.nav_client.wait_for_server()
        send_goal_future = self.nav_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('ゴールが拒否されました。')
            return
        self.get_logger().info('ゴールが受理されました。')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.get_nav_result_callback)

    def get_nav_result_callback(self, future):
        # 移動完了判定
        self.get_logger().info('目的地への移動が完了しました。')
        self.nav_success = True

    def start_whisper_recognition(self):
        # ここに前回動かしたWhisperのサービスを叩く処理を入れる
        pass

def main(args=None):
    rclpy.init(args=args)
    node = BringMeController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

    