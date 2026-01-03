import tkinter as tk
from std_msgs.msg import Bool
import rclpy
import threading


class GUIEpisode(tk.Tk):
    def __init__(self):
        super().__init__()
        self.geometry("400x300")
        self.title("Episode GUI")

        self.publisher_episode = None

        self.create_widgets()

        # Start ROS 2 node in a separate thread
        self.init_ros2()

    def create_widgets(self):
        self.label = tk.Label(self, text="Episode GUI", font=("Arial", 16))
        self.label.pack(pady=10)

        self.button_start = tk.Button(
            self, text="Start Episode", command=self.start_episode, width=20, height=2
        )
        self.button_start.pack(pady=10)

        self.button_stop = tk.Button(
            self, text="Stop Episode", command=self.stop_episode, width=20, height=2
        )
        self.button_stop.pack(pady=10)

    def init_ros2(self):
        rclpy.init()
        self.node = rclpy.create_node("gui_episode_node")
        self.publisher_episode = self.node.create_publisher(Bool, "/start_episode", 10)
        self.publisher_episode_stop = self.node.create_publisher(Bool, "/stop_episode", 10)
        self.node.get_logger().info("ROS2 node created")

        def spin_ros():
            while rclpy.ok():
                rclpy.spin_once(self.node, timeout_sec=0.1)

        self.ros_thread = threading.Thread(target=spin_ros, daemon=True)
        self.ros_thread.start()

    def start_episode(self):
        print("Starting episode...")
        if self.publisher_episode:
            self.publisher_episode.publish(Bool(data=True))

    def stop_episode(self):
        print("Stoping episode...")
        if self.publisher_episode_stop:
            self.publisher_episode_stop .publish(Bool(data=False))

    def on_closing(self):
        print("Closing GUI...")
        if self.publisher_episode:
            self.publisher_episode_stop .publish(Bool(data=False))
        self.node.destroy_node()
        rclpy.shutdown()
        self.destroy()


def main():
    try:
        gui = GUIEpisode()
        gui.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        gui.node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
