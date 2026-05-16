#!/usr/bin/env python3
import os
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import requests

class PushoverNotificationNode(Node):
    def __init__(self):
        super().__init__('notification_node')
        self.sub = self.create_subscription(String, '/cane/notify', self.notify_cb, 10)
        
        # Load Pushover credentials from environment variables
        self.pushover_user_key  = os.environ.get('PUSHOVER_USER_KEY', '')
        self.pushover_app_token = os.environ.get('PUSHOVER_APP_TOKEN', '')
        
        if not self.pushover_user_key or not self.pushover_app_token:
            self.get_logger().error("PUSHOVER_USER_KEY or PUSHOVER_APP_TOKEN is missing in the environment. Notifications will fail.")
        else:
            self.get_logger().info("Pushover Notification node ready.")

    def notify_cb(self, msg: String):
        if not self.pushover_user_key or not self.pushover_app_token:
            self.get_logger().warn("Cannot send notification. Pushover credentials missing.")
            return

        try:
            # Pushover API payload
            payload = {
                "token": self.pushover_app_token,
                "user": self.pushover_user_key,
                "message": msg.data,
                "title": "SmartCane Assistant"
            }
            
            response = requests.post(
                "https://api.pushover.net/1/messages.json",
                data=payload,
                timeout=5
            )
            
            if response.status_code == 200:
                self.get_logger().info(f"Pushed to phone via Pushover: '{msg.data}'")
            else:
                self.get_logger().error(f"Failed to push. Pushover API responded: {response.text}")
                
        except Exception as e:
            self.get_logger().error(f"Pushover network error: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = PushoverNotificationNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()