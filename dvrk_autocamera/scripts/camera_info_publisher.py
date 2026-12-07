import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo

class CameraInfoPublisher(Node):
    def __init__(self, node_name: str, topic_name: str, frame_id: str, k_matrix: list, d_coeff: list, r_matrix: list, p_matrix: list, publish_rate: float = 30.0, width: int = 640, height: int = 480):
        """
        Custom ROS 2 component designed to be instantiated and managed inside a parent node class.
        
        Args:
            node_name (str): The unique name assigned to this ROS 2 node.
            topic_name (str): The target topic to publish info messages (e.g., '/gwstereo/left/camera_info').
            frame_id (str): The TF optical coordinate frame name.
            width (int): Target frame width resolution (e.g., 640).
            height (int): Target frame height resolution (e.g., 480).
            k_matrix (list): 9-element camera intrinsic matrix.
            d_coeff (list): 5-element distortion coefficients array.
            r_matrix (list): 9-element stereo rectification matrix.
            p_matrix (list): 12-element camera projection matrix.
            publish_rate (float): Loop execution frequency in Hz.
        """
        super().__init__(node_name)
        
        self.frame_id = frame_id
        self.publisher_ = self.create_publisher(CameraInfo, topic_name, 10)
        
        # Hardcode properties passed natively into the object on instantiation
        self.info_msg = CameraInfo()
        self.info_msg.width = width
        self.info_msg.height = height
        self.info_msg.distortion_model = 'plumb_bob'
        
        # Enforce exact ROS 2 flat-array structures 
        self.info_msg.k = list(k_matrix)
        self.info_msg.d = list(d_coeff)
        self.info_msg.r = list(r_matrix)
        self.info_msg.p = list(p_matrix)

        # Stand up a dynamic timer handled by the ROS executor
        self.timer = self.create_timer(1.0 / publish_rate, self._timer_callback)
        self.get_logger().info(f"Initialized '{node_name}' component. Publishing to {topic_name} at {publish_rate}Hz.")

    def _timer_callback(self):
        """Maintains dynamic timestamp synchronization without interrupting image streams."""
        self.info_msg.header.stamp = self.get_clock().now().to_msg()
        self.info_msg.header.frame_id = self.frame_id
        self.publisher_.publish(self.info_msg)