import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64

class PIDErrorPublisher(Node):
    def __init__(self):
        super().__init__('pid_error_publisher')
        self.publisher_ = self.create_publisher(Float64, '/pid_error', 10)
        self.timer = self.create_timer(0.1, self.timer_callback)  # 10 Hz
        self.t = 0.0
        self.prev_err = 0.0
        self.integral = 0.0

    def timer_callback(self):
        # Example error calculation (replace this with your actual PID error)
        err = 10.0 * (1.0 - self.t / 10.0)
        dt = 0.1
        self.integral += 0.5 * (err + self.prev_err) * dt
        self.prev_err = err
        self.t += dt

        msg = Float64()
        msg.data = err
        self.publisher_.publish(msg)
        self.get_logger().info(f'Publishing PID error: {err}')

def main(args=None):
    rclpy.init(args=args)
    pid_error_publisher = PIDErrorPublisher()
    rclpy.spin(pid_error_publisher)
    pid_error_publisher.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
