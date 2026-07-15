#!/usr/bin/env python3
import sys
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

# Whisperのアクション定義をインポート
from sobits_interfaces.action import SpeechRecognition

class WhisperClient(Node):
    def __init__(self):
        super().__init__('whisper_client')
        
        # /speech_recognition アクションサーバーに対するクライアントを作成
        self.action_client = ActionClient(self, SpeechRecognition, '/speech_recognition')
        self.get_logger().info("Whisper Client Node has started.")
        
        # 起動後すぐにサーバー接続とリクエスト送信を開始
        self.send_goal()

    def send_goal(self):
        self.get_logger().info("Whisperアクションサーバーの接続を待っています...")
        self.action_client.wait_for_server()

        # ゴール（リクエスト設定）の作成
        goal_msg = SpeechRecognition.Goal()
        goal_msg.timeout_sec = 10  # 👈 整数（int）にする！
        goal_msg.silent_mode = False  # Falseにすると画面に進捗が表示されます
        goal_msg.feedback_rate = 0.5  # フィードバックを何秒ごとに送るか

        self.get_logger().info("サーバーに接続しました。音声を認識中... マイクに向かって話してください！")

        # 非同期でリクエストを送信
        self.send_goal_future = self.action_client.send_goal_async(
            goal_msg, 
            feedback_callback=self.feedback_callback
        )
        self.send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        """サーバーがリクエストを受け付けたかどうかを処理するコールバック"""
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("ゴール（リクエスト）が拒否されました。")
            return

        self.get_logger().info("リクエストが承認されました。最終結果を待っています...")
        self.get_result_future = goal_handle.get_result_async()
        self.get_result_future.add_done_callback(self.get_result_callback)

    def feedback_callback(self, feedback_msg):
        """喋っている最中の途中経過（途中テキスト）を受け取るコールバック"""
        feedback = feedback_msg.feedback
        # 認識途中の文字列をターミナルに表示
        self.get_logger().info(f"[途中経過 (Feedback)]: {feedback.addition_text}")

    def get_result_callback(self, future):
        """最終的な認識結果を受け取るコールバック"""
        result = future.result().result
        
        # 先ほどのアクション終了ログに合わせて、result_textを取得
        try:
            recognized_text = result.result_text
            self.get_logger().info("====================================")
            self.get_logger().info(f"🎉 最終認識結果: {recognized_text}")
            self.get_logger().info("====================================")
        except AttributeError:
            self.get_logger().error("結果のデータ構造に 'result_text' が見つかりませんでした。")
            self.get_logger().info(f"生データ: {result}")
            
        # 処理が終わったらノードを終了
        rclpy.shutdown()

def main(args=None):
    rclpy.init(args=args)
    node = WhisperClient()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

if __name__ == '__main__':
    main()

