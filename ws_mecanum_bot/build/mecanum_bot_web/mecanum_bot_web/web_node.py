import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from flask import Flask, render_template
from ament_index_python.packages import get_package_share_directory
from flask_socketio import SocketIO
import threading
import os

try:
    # Lấy đường dẫn thư mục share của package trong 'install'
    package_share_dir = get_package_share_directory('mecanum_bot_web')
    template_dir = os.path.join(package_share_dir, 'templates')
    static_dir = os.path.join(package_share_dir, 'static') # Định nghĩa static_dir ở đây
except Exception:
    # Dự phòng nếu chạy file lẻ
    base_path = os.path.dirname(os.path.abspath(__file__))
    template_dir = os.path.join(base_path, 'templates')
    static_dir = os.path.join(base_path, 'static')

print(f"[*] Flask đang tìm template tại: {template_dir}")
print(f"[*] Flask đang tìm static (logo/car) tại: {static_dir}")

# --- KHỞI TẠO FLASK VỚI ĐỦ CẢ HAI THƯ MỤC ---
app = Flask(__name__, 
            template_folder=template_dir, 
            static_folder=static_dir,
            static_url_path='/static')

socketio = SocketIO(app, cors_allowed_origins="*")

@app.route('/')
def index():
    return render_template('index.html')

class WebNode(Node):
    def __init__(self):
        super().__init__('web_node')
        # Lắng nghe đúng topic odometry của bạn
        self.create_subscription(Odometry, '/wheel/odometry', self.callback, 10)

    def callback(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        socketio.emit('update_map', {'x': x, 'y': y})

def run_flask():
    socketio.run(app, host='0.0.0.0', port=5000)

def main():
    threading.Thread(target=run_flask, daemon=True).start()
    rclpy.init()
    node = WebNode()
    rclpy.spin(node)
    rclpy.shutdown()
