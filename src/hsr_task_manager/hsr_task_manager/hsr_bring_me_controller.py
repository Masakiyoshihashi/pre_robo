#!/usr/bin/env python3
import time
import os
import yaml
import subprocess
from enum import Enum, auto

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

# 必要なメッセージ型・アクション型のインポート
from nav2_msgs.action import NavigateToPose
from sensor_msgs.msg import LaserScan
from sobits_interfaces.action import SpeechRecognition
# ※YOLOのバウンディングボックス等のメッセージ型に合わせて変更してください。
# ここでは例として一般的な vision_msgs を想定（環境に合わせて適宜修正してください）
from vision_msgs.msg import Detection2DArray 

class State(Enum):
    INIT_NAV_TO_DOOR = auto()         # opendoorへ移動中
    WAIT_DOOR_OPEN = auto()           # ドアオープン待機中
    NAV_TO_HUMAN = auto()             # humandetectionへ移動中
    START_YOLO = auto()               # YOLOノードをLaunch起動する
    HUMAN_DETECTING = auto()          # YOLOのトピックを待ち、左右を判定する
    WAIT_INSTRUCTION = auto()         # Whisper音声認識（命令）の開始・待機
    CONFIRM_INSTRUCTION = auto()      # 復唱・確認の発話
    WAIT_CONFIRMATION = auto()        # Yes/Noの音声認識・待機
    NAVIGATE_TO_ROOM = auto()         # 解析した部屋へ実際に移動
    START_YOLO_FOR_ITEM = auto()      # 【追加】目的地到着後に再度YOLOを起動
    ITEM_DETECTING = auto()           # 【追加】ターゲット物体の検出を待機・確認
    NAV_TO_EXIT = auto()              # 【新規追加】exitarenaへ移動中
    WAIT_EXIT_DOOR_OPEN = auto()      # 【新規追加】出口のドアオープン待機中
    NAV_TO_START = auto()             # 【新規追加】最初のopendoor位置へ戻る移動中
    FINISHED = auto()

class HsrBringMeController(Node):
    def __init__(self):
        super().__init__('hsr_bring_me_controller')
        self.state = State.INIT_NAV_TO_DOOR
        
        # 1. 座標データの読み込み
        yaml_path = os.path.expanduser('~/colcon_ws/src/sobits_navigation_stack/sobits_slam/location/location_example.yaml')
        with open(yaml_path, 'r') as f:
            config = yaml.safe_load(f)
            self.poses = config['location_pose']

        # ターゲット変数と候補リスト
        self.target_room = None
        self.target_item = None
        self.human_direction = None # "LEFT" or "RIGHT"
        self.ROOMS = ["kitchen", "living room", "lobby"]
        self.ITEMS = ["sponge", "tea", "chips", "air freshener"]

        # アクションクライアントの作成
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.whisper_client = ActionClient(self, SpeechRecognition, '/speech_recognition')
        
        # LiDAR サブスクライバの作成
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        
        # YOLO結果 サブスクライバの作成 (トピック名は環境に合わせて修正してください)
        self.yolo_sub = self.create_subscription(Detection2DArray, '/yolo_node/object_boxes', self.yolo_callback, 10)

        # フラグ・カウンターの管理
        self.nav_success = False
        self.door_initially_closed = False
        self.open_counter = 0
        self.is_waiting_action = False
        self.recognized_text = ""
        self.yolo_process = None # Launchプロセス管理用

        # 出口ドア用の管理フラグ【新規追加】
        self.exit_door_initially_closed = False
        self.exit_open_counter = 0

        # 最初の行動：ノード起動と同時に opendoor への移動を開始
        self.get_logger().info("=== 競技開始: opendoor へ移動を開始します ===")
        # self.send_navigation_goal("opendoor")

        # 状態監視用のタイマー (0.5秒周期)
        self.timer = self.create_timer(0.5, self.control_loop)
        self.prev_state = None

    def speak(self, text: str):
        """画面ログに出力する発話関数"""
        self.get_logger().info(f"[ロボット発話]: {text}")

    def control_loop(self):
        """ 各ステートの完了判定と遷移を管理するメインループ """
        if self.prev_state != self.state:
            self.get_logger().info(f"===== STATE -> {self.state.name} =====")
            self.prev_state = self.state

        if self.is_waiting_action:
            return

        # 【ステート1】opendoor への移動中
        if self.state == State.INIT_NAV_TO_DOOR:
            self.nav_success = True
            if self.nav_success:
                self.get_logger().info("opendoor 地点に到着しました。ドアの開放を待機します。")
                self.nav_success = False
                self.state = State.WAIT_DOOR_OPEN

        # 【ステート2】ドアオープン待機中 (判定は scan_callback で行われます)
        elif self.state == State.WAIT_DOOR_OPEN:
            pass

        # 【ステート3】humandetection への移動中
        elif self.state == State.NAV_TO_HUMAN:
            if self.nav_success:
                self.get_logger().info("humandetection 地点に到着しました！YOLOを起動します。")
                self.nav_success = False
                self.state = State.START_YOLO

        # 【ステート4】YOLOをLaunchファイル経由で起動する
        elif self.state == State.START_YOLO:
            self.get_logger().info("yolo.launch.py をバックグラウンドで起動中...")
            try:
                # subprocessで外部のros2 launchを非同期で走らせる
                self.yolo_process = subprocess.Popen(
                    ["ros2", "launch", "yolo_ros", "yolo.launch.py", "weight_file:=yolo26n.pt",],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
                )
                self.get_logger().info("YOLOが起動しました。人の位置（左右）をスキャンしています...")
                self.state = State.HUMAN_DETECTING
            except Exception as e:
                self.get_logger().error(f"YOLOの起動に失敗しました: {e}")
                self.state = State.WAIT_INSTRUCTION # 失敗時はそのまま音声認識へ

        # 【ステート5】YOLOでの左右検知中 (判定は yolo_callback で行われます)
        elif self.state == State.HUMAN_DETECTING:
            pass

        # 【ステート6】Whisperによる命令の受付
        elif self.state == State.WAIT_INSTRUCTION:
            if not self.recognized_text:
                self.speak("I am ready for your command. Please tell me.")
                time.sleep(1.0)
                self.call_whisper_action(timeout=8)
            else:
                room, item = self.parse_instruction(self.recognized_text)
                if room and item:
                    self.target_room = room
                    self.target_item = item
                    self.recognized_text = ""
                    self.state = State.CONFIRM_INSTRUCTION
                else:
                    self.get_logger().warn("RoomまたはItemが抽出できませんでした。再試行します。")
                    self.speak("Sorry, I couldn't understand. Please say again.")
                    time.sleep(1.5)
                    self.recognized_text = ""

        # 【ステート7】命令の復唱
        elif self.state == State.CONFIRM_INSTRUCTION:
            confirm_msg = f"You want me to go to the {self.target_room} and bring the {self.target_item}. Is that correct?"
            self.speak(confirm_msg)
            time.sleep(3.5)
            self.state = State.WAIT_CONFIRMATION

        # 【ステート8】Yes / No の確認待機
        elif self.state == State.WAIT_CONFIRMATION:
            if not self.recognized_text:
                self.call_whisper_action(timeout=5)
            else:
                ans = self.parse_yes_no(self.recognized_text)
                self.recognized_text = ""
                if ans == "YES":
                    self.speak("Okay, I will go now.")
                    time.sleep(1.0)
                    self.state = State.NAVIGATE_TO_ROOM
                elif ans == "NO":
                    self.speak("Oh, sorry. Please tell me the command again.")
                    time.sleep(1.5)
                    self.state = State.WAIT_INSTRUCTION
                else:
                    self.speak("Please say yes or no.")
                    time.sleep(1.0)

        # 【ステート9】解析された部屋へ移動
        elif self.state == State.NAVIGATE_TO_ROOM:
            self.get_logger().info(f"目的地の部屋 [{self.target_room}] に向かって移動を開始します。")
            if self.target_room in self.poses:
                self.send_navigation_goal(self.target_room)
                self.state = State.START_YOLO_FOR_ITEM  # 次の部屋に到着したら、物体検出用のYOLOを起動する
            else:
                # YAMLのキー名が "kitchenpose" 等になっている場合への対策
                yaml_key = self.target_room.replace(" ", "") + "pose" # "living room" -> "livingroompose"
                if yaml_key in self.poses:
                    self.send_navigation_goal(yaml_key)
                    self.state = State.START_YOLO_FOR_ITEM
                else:
                    self.get_logger().error(f"座標 {self.target_room} がYAMLに見つかりません。")
                    self.state = State.FINISHED

        # 【新規追加ステート: 目的地到着後のYOLO起動】
        elif self.state == State.START_YOLO_FOR_ITEM:
            if self.nav_success:
                self.get_logger().info(f"目的地の {self.target_room} に到着しました！ターゲット物体 [{self.target_item}] を探すためにYOLOを起動します。")
                self.nav_success = False
                try:
                    # 物体検出用として再度YOLOを非同期起動
                    self.yolo_process = subprocess.Popen(
                        ["ros2", "launch", "yolo_ros", "yolo.launch.py", "weight_file:=best.pt",],
                        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
                    )
                    self.get_logger().info(f"YOLO起動完了。対象物 [{self.target_item}] を探しています...")
                    self.state = State.ITEM_DETECTING
                except Exception as e:
                    self.get_logger().error(f"物体検出用のYOLO起動に失敗しました: {e}")
                    self.state = State.FINISHED

        # 【新規追加ステート: ターゲット物体の検出待機中】
        elif self.state == State.ITEM_DETECTING:
            pass

        # 【新規追加ステート: exitarenaへの移動開始】
        elif self.state == State.NAV_TO_EXIT:
            if self.nav_success:
                self.get_logger().info("exitarena地点に到着しました。出口ドアの開放を待機します。")
                self.nav_success = False
                self.state = State.WAIT_EXIT_DOOR_OPEN

        # 【新規追加ステート: 出口ドアオープン待機中】
        elif self.state == State.WAIT_EXIT_DOOR_OPEN:
            pass

        # 【新規追加ステート: 最初のopendoor位置へ復帰中】
        elif self.state == State.NAV_TO_START:
            if self.nav_success:
                self.get_logger().info("最初の opendoor 地点に戻りました。ロボットを停止します。")
                self.nav_success = False
                self.state = State.FINISHED

        # 【ステート10】終了
        elif self.state == State.FINISHED:
            self.get_logger().info("=== 全フェーズ（ドア通過・人検知・音声理解・部屋移動・指定物体検出・退場）が完了しました！ ===")
            self.timer.cancel()
            rclpy.shutdown()

    def scan_callback(self, msg):
        """ LiDARによるドアオープン検知 """
        # 初期進入のドアオープンチェック
        if self.state == State.WAIT_DOOR_OPEN:
            mid_idx = len(msg.ranges) // 2
            front_ranges = msg.ranges[mid_idx - 2 : mid_idx + 3]
            valid_ranges = [r for r in front_ranges if msg.range_min < r < msg.range_max]
            if not valid_ranges: return
                
            front_distance = sum(valid_ranges) / len(valid_ranges)

            if not self.door_initially_closed:
                if front_distance <= 0.5:
                    self.door_initially_closed = True
                    self.get_logger().info(f"閉まったドアを確認 ({front_distance:.2f}m)。")
                return

            if front_distance >= 1.0: # 競技エリアへ入れる距離
                self.open_counter += 1
                if self.open_counter >= 3:
                    self.get_logger().info("★★★ ドアオープン確認！ humandetectionへ移動します ★★★")
                    self.send_navigation_goal("humandetection")
                    self.state = State.NAV_TO_HUMAN
            else:
                self.open_counter = 0

        # アリーナ退場時のドアオープンチェック【新規追加】
        elif self.state == State.WAIT_EXIT_DOOR_OPEN:
            mid_idx = len(msg.ranges) // 2
            front_ranges = msg.ranges[mid_idx - 2 : mid_idx + 3]
            valid_ranges = [r for r in front_ranges if msg.range_min < r < msg.range_max]
            if not valid_ranges: return
                
            front_distance = sum(valid_ranges) / len(valid_ranges)

            if not self.exit_door_initially_closed:
                if front_distance <= 0.5:
                    self.exit_door_initially_closed = True
                    self.get_logger().info(f"閉まっている出口ドアを確認 ({front_distance:.2f}m)。")
                return

            if front_distance >= 1.0: # 出口から出られる距離
                self.exit_open_counter += 1
                if self.exit_open_counter >= 3:
                    self.get_logger().info("★★★ 出口ドアの開放を確認！ 最初の opendoor 位置へ移動します ★★★")
                    self.send_navigation_goal("opendoor")
                    self.state = State.NAV_TO_START
            else:
                self.exit_open_counter = 0

    def yolo_callback(self, msg):
        """ YOLOの検出結果を処理する（左右の人間、および目的地でのターゲット物体の両方を処理） """
        # ステートが人検出でも物体検出でもないときは無視
        if self.state not in [State.HUMAN_DETECTING, State.ITEM_DETECTING]:
            return

        # 1. 人の左右検知フェーズの処理
        if self.state == State.HUMAN_DETECTING:
            if len(msg.detections) > 0:
                for detection in msg.detections:
                    # バウンディングボックスの中心X座標を取得
                    bbox_center_x = detection.bbox.center.position.x

                    # カメラ解像度が 640x480 の場合、320より小さければ左、大きければ右
                    if bbox_center_x < 320:
                        self.human_direction = "LEFT"
                    else:
                        self.human_direction = "RIGHT"

                    self.get_logger().info(f"🎉 人を検知しました！ 位置はロボットから見て【 {self.human_direction} 】です。")
                    
                    if self.yolo_process:
                        self.get_logger().info("YOLOプロセスを一時終了します。")
                        self.yolo_process.terminate()
                        self.yolo_process = None

                    # 次のWhisper音声認識フェーズへ進む
                    self.state = State.WAIT_INSTRUCTION
                    break

        # 2. 目的地の部屋でのターゲット物体（item）検出フェーズの処理 【変更】
        elif self.state == State.ITEM_DETECTING:
            if len(msg.detections) > 0:
                for detection in msg.detections:
                    try:
                        detected_label = detection.results[0].hypothesis.class_id.lower()
                    except (AttributeError, IndexError):
                        detected_label = ""

                    # 認識されたラベルと、Whisperが聞き取ったターゲット物体 が一致するか
                    if self.target_item and (self.target_item.lower() in detected_label):
                        self.get_logger().info(f"✨ ターゲット物体 [{self.target_item}] を検知しました！ (YOLO Label: {detected_label})")
                        self.speak(f"I found the {self.target_item} here.")

                        # 目標を発見したため、YOLOを終了
                        if self.yolo_process:
                            self.get_logger().info("YOLOプロセスを終了します。")
                            self.yolo_process.terminate()
                            self.yolo_process = None

                        # 💥 【既存処理を変更】FINISHEDへ直行せず、exitarena へのナビゲーションを開始する
                        self.get_logger().info("exitarena へ向かって移動を開始します。")
                        self.send_navigation_goal("exitarena")
                        self.state = State.NAV_TO_EXIT
                        break

    def call_whisper_action(self, timeout: int = 5):
        """ Whisperアクションクライアントの呼び出し """
        self.whisper_client.wait_for_server()
        goal_msg = SpeechRecognition.Goal()
        goal_msg.timeout_sec = int(timeout)
        goal_msg.silent_mode = False
        goal_msg.feedback_rate = 0.5

        self.is_waiting_action = True
        send_goal_future = self.whisper_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.whisper_goal_response)

    def whisper_goal_response(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.is_waiting_action = False
            return
        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self.whisper_result_callback)

    def whisper_result_callback(self, future):
        result = future.result().result
        try:
            self.recognized_text = result.result_text
        except AttributeError:
            self.recognized_text = str(result)
        self.get_logger().info(f"【音声認識完了】: {self.recognized_text}")
        self.is_waiting_action = False

    def parse_instruction(self, text: str):
        text_lower = text.lower()
        room_found, item_found = None, None
        for room in self.ROOMS:
            if room in text_lower:
                room_found = room
                break
        for item in self.ITEMS:
            if item in text_lower:
                item_found = item
                break
        return room_found, item_found

    def parse_yes_no(self, text: str):
        text_lower = text.lower()
        if any(y in text_lower for y in ["yes", "yeah", "ok", "correct", "はい"]): return "YES"
        if any(n in text_lower for n in ["no", "nope", "wrong", "いいえ"]): return "NO"
        return "UNKNOWN"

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
        self.is_waiting_action = True
        self.nav_success = False

        future = self.nav_client.send_goal_async(goal_msg)
        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.is_waiting_action = False
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.get_nav_result_callback)

    def get_nav_result_callback(self, future):
        status = future.result().status
        if status == 4: # SUCCEEDED
            self.nav_success = True
        self.is_waiting_action = False

def main(args=None):
    rclpy.init(args=args)
    node = HsrBringMeController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        if node.yolo_process:
            node.yolo_process.terminate()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()

    