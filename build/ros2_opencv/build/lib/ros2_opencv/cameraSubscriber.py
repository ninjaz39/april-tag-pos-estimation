import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np
from scipy.spatial.transform import Rotation as R

# Install if needed: pip install pupil-apriltags
from pupil_apriltags import Detector

class AprilTagPoseNode(Node):
    def __init__(self):
        super().__init__('apriltag_pose_node')
        self.bridgeObject = CvBridge()
        self.topicName = 'camera_image'
        self.queueSize = 10

        self.subscription = self.create_subscription(
            Image,
            self.topicName,
            self.listener_callbackFunction,
            self.queueSize
        )

        # --- Camera Intrinsics ---
        # Replace these with your actual camera calibration values
        self.fx = 600.0  # focal length x
        self.fy = 600.0  # focal length y
        self.cx = 320.0  # principal point x
        self.cy = 240.0  # principal point y

        # Tag size in meters (measure your printed tag)
        self.tag_size = 0.1  # 10cm

        self.detector = Detector(
            families='tag36h11',   # change to match your tag family
            nthreads=1,
            quad_decimate=1.0,
            quad_sigma=0.0,
            refine_edges=1,
            decode_sharpening=0.25
        )

        self.get_logger().info('AprilTag Pose Node started')

    def listener_callbackFunction(self, imageMessage):
        frame = self.bridgeObject.imgmsg_to_cv2(imageMessage)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        results = self.detector.detect(
            gray,
            estimate_tag_pose=True,
            camera_params=(self.fx, self.fy, self.cx, self.cy),
            tag_size=self.tag_size
        )

        for result in results:
            tag_id = result.tag_id

            # Translation vector (x, y, z) in meters
            tvec = result.pose_t.flatten()

            # Rotation matrix → Euler angles
            rotation_matrix = result.pose_R
            r = R.from_matrix(rotation_matrix)
            euler_angles = r.as_euler('xyz', degrees=True)

            self.get_logger().info(
                f'Tag ID: {tag_id} | '
                f'Translation (m): x={tvec[0]:.3f}, y={tvec[1]:.3f}, z={tvec[2]:.3f} | '
                f'Rotation (deg): roll={euler_angles[0]:.1f}, pitch={euler_angles[1]:.1f}, yaw={euler_angles[2]:.1f}'
            )

            # Draw detection on frame
            corners = result.corners.astype(int)
            cv2.polylines(frame, [corners], isClosed=True, color=(0, 255, 0), thickness=2)
            cv2.putText(frame, f'ID:{tag_id} z:{tvec[2]:.2f}m',
                        tuple(corners[0]),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

        cv2.imshow("AprilTag Detection", frame)
        cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = AprilTagPoseNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()