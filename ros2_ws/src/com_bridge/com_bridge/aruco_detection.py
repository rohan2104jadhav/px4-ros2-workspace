import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped
from cv_bridge import CvBridge, CvBridgeError
import cv2
import numpy as np
from scipy.spatial.transform import Rotation as R

class ArucoTrackerNode(Node):
    def __init__(self):
        super().__init__('aruco_tracker_node')
        self.get_logger().info("Starting ArucoTrackerNode (OpenCV 4.8+ Modern API)")

        # 1. Load Parameters
        self.declare_parameter('aruco_id', 0)
        self.declare_parameter('dictionary', 2) # DICT_4X4_250 is 2
        self.declare_parameter('marker_size', 0.5)

        self._param_aruco_id = self.get_parameter('aruco_id').value
        self._param_dictionary_id = self.get_parameter('dictionary').value
        self._param_marker_size = self.get_parameter('marker_size').value

        # 2. Initialize ArUco (Modern API for 4.8.1+)
        # In 4.8.1+, use the new API
        self._dictionary = cv2.aruco.getPredefinedDictionary(self._param_dictionary_id)
        self._detector_params = cv2.aruco.DetectorParameters()
        self._detector = cv2.aruco.ArucoDetector(self._dictionary, self._detector_params)

        # 3. Setup Variables
        self._bridge = CvBridge()
        self._camera_matrix = None
        self._dist_coeffs = None
        self._target = [0.0, 0.0, 0.0]

        # 4. ROS Communication Setup (Best Effort QoS to match your C++)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)

        # Subscribers
        self._image_sub = self.create_subscription(
            Image, '/camera', self.image_callback, qos)
        
        self._camera_info_sub = self.create_subscription(
            CameraInfo, '/camera_info', self.camera_info_callback, qos)

        # Publishers
        self._image_pub = self.create_publisher(Image, '/image_proc', qos)
        self._target_pose_pub = self.create_publisher(PoseStamped, '/target_pose', qos)

    def camera_info_callback(self, msg):
        if self._camera_matrix is not None:
            return
        
        # Convert K and D to numpy arrays
        self._camera_matrix = np.array(msg.k).reshape((3, 3))
        self._dist_coeffs = np.array(msg.d)
        self.get_logger().info(f"Camera matrix updated. fx: {self._camera_matrix[0,0]}")

    def image_callback(self, msg):
        if self._camera_matrix is None:
            return

        try:
            # Convert ROS Image to OpenCV
            cv_image = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

            # Detect markers (Modern API)
            corners, ids, rejected = self._detector.detectMarkers(cv_image)
            
            if ids is not None:
                cv2.aruco.drawDetectedMarkers(cv_image, corners, ids)

                for i in range(len(ids)):
                    if ids[i][0] != self._param_aruco_id:
                        continue

                    # Mirroring your C++ logic: Undistort corners manually
                    # Note: cv2.undistortPoints expects shape (N, 1, 2)
                    pts = corners[i].reshape(-1, 1, 2)
                    undistorted_pts = cv2.undistortPoints(
                        pts, self._camera_matrix, self._dist_coeffs, 
                        None, self._camera_matrix)

                    # Define 3D object points
                    h = self._param_marker_size / 2.0
                    obj_points = np.array([
                        [-h,  h, 0.0],
                        [ h,  h, 0.0],
                        [ h, -h, 0.0],
                        [-h, -h, 0.0]
                    ], dtype=np.float32)

                    # Solve PnP
                    success, rvec, tvec = cv2.solvePnP(
                        obj_points, undistorted_pts, self._camera_matrix, None)

                    if success:
                        # Draw Axes (available in 4.5.4)
                        cv2.drawFrameAxes(cv_image, self._camera_matrix, None, 
                                          rvec, tvec, self._param_marker_size)
                        
                        self._target = tvec.flatten()
                        self.publish_target_pose(msg.header.stamp, rvec, tvec)

            # Annotate and Publish Image
            self.annotate_image(cv_image)
            out_msg = self._bridge.cv2_to_imgmsg(cv_image, encoding='bgr8')
            out_msg.header = msg.header
            self._image_pub.publish(out_msg)

        except CvBridgeError as e:
            self.get_logger().error(f"cv_bridge exception: {e}")

    def publish_target_pose(self, stamp, rvec, tvec):
        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = "camera_frame"

        # Position
        pose.pose.position.x = float(tvec[0])
        pose.pose.position.y = float(tvec[1])
        pose.pose.position.z = float(tvec[2])

        # Rotation
        rot_matrix, _ = cv2.Rodrigues(rvec)
        quat = R.from_matrix(rot_matrix).as_quat() # [x, y, z, w]

        pose.pose.orientation.x = quat[0]
        pose.pose.orientation.y = quat[1]
        pose.pose.orientation.z = quat[2]
        pose.pose.orientation.w = quat[3]

        self._target_pose_pub.publish(pose)

    def annotate_image(self, image):
        text = f"X: {self._target[0]:.2f} Y: {self._target[1]:.2f} Z: {self._target[2]:.2f}"
        pos = (image.shape[1] - 450, image.shape[0] - 20)
        cv2.putText(image, text, pos, cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2)

def main(args=None):
    rclpy.init(args=args)
    node = ArucoTrackerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()