from rclpy.node import Node
from sensor_msgs.msg import CameraInfo
from rclpy.node import Node
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from pathlib import Path
from rclpy.qos import QoSProfile, QoSDurabilityPolicy

class StereoCameraInfoPublisher(Node):
    def __init__(self, node_name: str,  topic: str, publish_rate: float = 30.0):
        """Publish left and right CameraInfo messages.

        cameras contains 'left' and 'right' settings dictionaries. Each must
        provide topic_name, frame_id, k_matrix, d_coeff, r_matrix, and p_matrix.
        width and height are optional and default to 640 and 480.
        """
        super().__init__(node_name)

        qos = QoSProfile(
            depth=10,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
        )
        self.cam_info = {'left': CameraInfo(), 'right': CameraInfo()}
        self.publisher = self.create_publisher(CameraInfo, topic=topic, qos_profile=qos)
                    
        pkg_share = Path(get_package_share_directory('dvrk_autocamera'))
        yaml_path = pkg_share / 'config' / 'cam_info.yaml'
        
        with open(yaml_path, 'r') as f:
            settings = yaml.safe_load(f)

        for side in ('left', 'right'):
            side_cfg = settings[side]
            cam = self.cam_info[side]
            cam.header.frame_id = side_cfg.get('frame_id', f'{side}_camera_optical_frame')
            cam.width = int(side_cfg.get('width', 640))
            cam.height = int(side_cfg.get('height', 480))
            cam.distortion_model = side_cfg.get('distortion_model', 'plumb_bob')
            cam.k = [float(x) for x in side_cfg['k_matrix']]
            cam.d = [float(x) for x in side_cfg['d_coeff']]
            cam.r = [float(x) for x in side_cfg['r_matrix']]
            cam.p = [float(x) for x in side_cfg['p_matrix']]


        self.timer = self.create_timer(1.0 / publish_rate, self._timer_callback)
        self.get_logger().info(
            f"Initialized '{node_name}' stereo camera info publisher at {publish_rate}Hz."
        )

    def _timer_callback(self):
        stamp = self.get_clock().now().to_msg()
        for side in self.cam_info:
            msg = self.cam_info[side]
            msg.header.stamp = stamp
            self.publisher.publish(msg)
            
def main(args=None):
    rclpy.init(args=args)
    
    node = StereoCameraInfoPublisher(
        node_name='stereo_camera_info_publisher',
        topic='/autocamera/info'
    )
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()