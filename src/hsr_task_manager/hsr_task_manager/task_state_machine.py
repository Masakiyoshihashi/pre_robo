#!/usr/bin/env python3
import time
from enum import Enum, auto

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

# 必要なメッセージ型・アクション型のインポート
from sobits_interfaces.action import SpeechRecognition
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped

class State(Enum):
    INIT_DOOR_OPEN = auto()
    NAVIGATE_TO_INSTRUCTION = auto() # インストラクション地点への移動
    WAIT_INSTRUCTION = auto()        # 音声認識（命令）の開始・待機
    CONFIRM_INSTRUCTION = auto()     # 復唱・確認の発話
    WAIT_CONFIRMATION = auto()       # Yes/Noの音声認識・待機
    NAVIGATE_TO_ROOM = auto()        # 解析した部屋へ実際に移動（Nav2連動）
    FINISHED = auto()

class HSRVoiceStateMachine(Node):
    def __init__(self):
        super().__init__('hsr_voice_state_machine')
        self.state = State.INIT_DOOR_OPEN
        
        # ターゲット変数
        self.target_room = None
        self.target_item = None

        # 候補リスト（すべて小文字）
        self.ROOMS = ["kitchen", "living room", "lobby"]
        self.ITEMS = ["sponge", "tea", "chips", "air freshener"]

        # ご提示いただいた location_pose 座標データの辞書定義
        self.LOCATION_POSES = {
            "opendoor": {
                "x": -2.6456070, "y": 0.6489580, "z": 0.0,
                "qx": 0.0, "qy": 0.0, "qz": -0.7109050, "qw": 0.7032880
            },
            "humandetection": {
                "x": -2.6065283, "y": -0.4303555, "z": 0.0,
                "qx": 0.0, "qy": 0.0, "qz": -0.7231450, "qw": 0.6906963
            },
            "living room": {  # キーをROOMSリストに合わせるため "living room" に変更
                "x": -0.6323690, "y": -0.0868278, "z": 0.0,
                "qx": 0.0, "qy": 0.0, "qz": -0.0688586, "qw": 0.9976264
            },
            "kitchen": {     # キーを "kitchen" に変更
                "x": -0.6355710, "y": -1.1685034, "z": 0.0,
                "qx": 0.0, "qy": 0.0, "qz": -0.0647309, "qw": 0.9979028
            },
            "lobby": {       # lobbyのデータが不足していたため、一旦livingroomposeと同じ値を初期値に設定しています
                "x": -0.6323690, "y": -0.0868278, "z": 0.0,
                "qx": 0.0, "qy": 0.0, "qz": -0.0688586, "qw": 0.9976264
            },
            "exitarena": {
                "x": -2.5056653, "y": 0.0418060, "z": 0.0,
                "qx": 0.0, "qy": 0.0, "qz": 0.8331661, "qw": 0.5530229
            }
        }

        # アクションクライアント
        self.whisper_client = ActionClient(self, SpeechRecognition, '/speech_recognition')
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        # 非同期処理用フラグ
        self.is_waiting_action = False
        self.recognized_text = ""
        self.nav_goal_handle = None

        self.get_logger().info("HSR Voice State Machine Initialized.")
        
        # 1秒周期のメインループタイマー
        self.timer = self.create_timer(1.0, self.spin_once)

    def speak(self, text: str, lang: int = 2):
        """HSRに喋らせるヘルパー関数"""
        self.get_logger().info(f"[ロボット発話]: {text}")

    def call_whisper_action(self, timeout: int = 5):
        """Whisper音声認識リクエストを非同期で送る"""
        if self.is_waiting_action:
            return

        self.get_logger().info("Whisperサーバーの接続を待っています...")
        self.whisper_client.wait_for_server()

        goal_msg = SpeechRecognition.Goal()
        goal_msg.timeout_sec = int(timeout) # エラー防止のため必ずint型で渡す
        goal_msg.silent_mode = False
        goal_msg.feedback_rate = 0.5

        self.get_logger().info("音声認識を開始します... 話しかけてください。")
        self.is_waiting_action = True
        self.recognized_text = ""

        send_goal_future = self.whisper_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.whisper_goal_response_callback)

    def whisper_goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("Whisperゴールが拒否されました")
            self.is_waiting_action = False
            return
        
        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self.whisper_result_callback)

    def whisper_result_callback(self, future):
        """音声認識完了時の処理"""
        result = future.result().result
        try:
            self.recognized_text = result.result_text
        except AttributeError:
            self.recognized_text = str(result)

        self.get_logger().info(f"【音声認識結果】: {self.recognized_text}")
        self.is_waiting_action = False

    def send_navigation_goal(self, pose_data):
        """Nav2を使って指定された目標位置へ移動させる（非同期）"""
        self.get_logger().info("Nav2サーバーの接続を待っています...")
        self.nav_client.wait_for_server()

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = "map"
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        
        # 座標の代入
        goal_msg.pose.pose.position.x = pose_data["x"]
        goal_msg.pose.pose.position.y = pose_data["y"]
        goal_msg.pose.pose.position.z = pose_data["z"]
        goal_msg.pose.pose.orientation.x = pose_data["qx"]
        goal_msg.pose.pose.orientation.y = pose_data["qy"]
        goal_msg.pose.pose.orientation.z = pose_data["qz"]
        goal_msg.pose.pose.orientation.w = pose_data["qw"]

        self.get_logger().info("移動コマンドを送信します...")
        self.is_waiting_action = True

        send_goal_future = self.nav_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.nav_goal_response_callback)

    def nav_goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("移動目標が拒否されました")
            self.is_waiting_action = False
            return
        
        self.nav_goal_handle = goal_handle
        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self.nav_result_callback)

    def nav_result_callback(self, future):
        """ロボットの自律移動が完了した時の処理"""
        status = future.result().status
        # STATUS_SUCCEEDED = 4 (ナビゲーションが無事目標に到達)
        if status == 4:
            self.get_logger().info("目標地点に無事、到着しました！")
        else:
            self.get_logger().warn(f"ナビゲーションが正常に終了しませんでした。Status: {status}")
        
        self.is_waiting_action = False

    def parse_instruction(self, text: str):
        """テキストからroomとitemを抽出する"""
        text_lower = text.lower()
        room_found = None
        item_found = None

        # roomの抽出
        for room in self.ROOMS:
            if room in text_lower:
                room_found = room
                break

        # itemの抽出
        for item in self.ITEMS:
            if item in text_lower:
                item_found = item
                break

        return room_found, item_found

    def parse_yes_no(self, text: str):
        """テキストからYes/Noを判定する"""
        text_lower = text.lower()
        yes_words = ["yes", "yeah", "ok", "correct", "はい", "合ってる"]
        no_words = ["no", "nope", "wrong", "いいえ", "違う"]

        for y in yes_words:
            if y in text_lower: return "YES"
        for n in no_words:
            if n in text_lower: return "NO"
        return "UNKNOWN"

    def spin_once(self):
        """状態遷移ロジック"""
        # アクションの応答待ちの間は処理をスキップ
        if self.is_waiting_action:
            return

        if self.state == State.INIT_DOOR_OPEN:
            self.get_logger().info("[STATE: INIT_DOOR_OPEN] スタート地点へ移動中...")
            # ドアオープンの位置（opendoor）へ自律移動します
            pose_data = self.LOCATION_POSES["opendoor"]
            # self.send_navigation_goal(pose_data)
            self.state = State.NAVIGATE_TO_INSTRUCTION

        elif self.state == State.NAVIGATE_TO_INSTRUCTION:
            self.get_logger().info("[STATE: NAVIGATE_TO_INSTRUCTION] 命令を受ける場所へ移動中...")
            # 人がいるインストラクションの位置（humandetection）へ自律移動します
            pose_data = self.LOCATION_POSES["humandetection"]
            self.send_navigation_goal(pose_data)
            self.state = State.WAIT_INSTRUCTION

        elif self.state == State.WAIT_INSTRUCTION:
            # まだ認識結果がない場合はアクションを呼び出す
            if not self.recognized_text:
                self.speak("I am ready for your command. Please tell me.", lang=2)
                time.sleep(1.5)
                self.call_whisper_action(timeout=8)
            else:
                # 認識結果がある場合、解析を行う
                room, item = self.parse_instruction(self.recognized_text)
                if room and item:
                    self.target_room = room
                    self.target_item = item
                    self.recognized_text = "" # クリア
                    self.state = State.CONFIRM_INSTRUCTION
                else:
                    self.get_logger().warn("RoomまたはItemが抽出できませんでした。やり直します。")
                    self.speak("Sorry, I couldn't understand the room or item. Please say again.", lang=2)
                    time.sleep(2.0)
                    self.recognized_text = "" # クリア

        elif self.state == State.CONFIRM_INSTRUCTION:
            confirm_msg = f"You want me to go to the {self.target_room} and bring the {self.target_item}. Is that correct?"
            self.speak(confirm_msg, lang=2)
            time.sleep(4.0)
            self.state = State.WAIT_CONFIRMATION

        elif self.state == State.WAIT_CONFIRMATION:
            if not self.recognized_text:
                self.call_whisper_action(timeout=5)
            else:
                ans = self.parse_yes_no(self.recognized_text)
                self.recognized_text = "" # クリア
                if ans == "YES":
                    self.speak("Okay, I will go now.", lang=2)
                    time.sleep(1.5)
                    self.state = State.NAVIGATE_TO_ROOM
                elif ans == "NO":
                    self.speak("Oh, sorry. Please tell me the command again.", lang=2)
                    time.sleep(2.0)
                    self.state = State.WAIT_INSTRUCTION
                else:
                    self.speak("Please say yes or no.", lang=2)
                    time.sleep(1.5)

        elif self.state == State.NAVIGATE_TO_ROOM:
            self.get_logger().info(f"[STATE: NAVIGATE_TO_ROOM] 解析された部屋 [{self.target_room}] に向かって移動します。")
            
            # 解析した対象の部屋の座標を取得して、自律移動を指示
            if self.target_room in self.LOCATION_POSES:
                pose_data = self.LOCATION_POSES[self.target_room]
                self.send_navigation_goal(pose_data)
                self.state = State.FINISHED
            else:
                self.get_logger().error(f"指定された部屋 {self.target_room} の座標データが見つかりません。")
                self.state = State.FINISHED

        elif self.state == State.FINISHED:
            self.get_logger().info("=== 音声認識、確認、指定部屋への自律移動まで完了！ ===")
            self.timer.cancel()
            rclpy.shutdown()

def main(args=None):
    rclpy.init(args=args)
    node = HSRVoiceStateMachine()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()

if __name__ == '__main__':
    main()
