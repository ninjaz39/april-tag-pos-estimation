import rclpy
import cv2
from sensor_msgs.msg import Image
from rclpy.node import Node
from cv_bridge import CvBridge

class PublisherNodeClass(Node):

    def __init__(self):
        super().__init__('camera_publsiher')
        self.deviceNUmber = 0
        self.topicName = 'camera_image'
        self.camera = cv2.VideoCapture(self.deviceNUmber)
        self.camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc('M','J','P','G'))
        self.camera.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        self.bridgeObject = CvBridge()
        self.queueSize = 10
        self.publisher_ = self.create_publisher(Image, self.topicName, self.queueSize)
        self.periodCommunication = 0.01
        self.timer = self.create_timer(self.periodCommunication, self.timer_callbackFunction)
        self.count = 0

    def timer_callbackFunction(self):
        success, frame = self.camera.read()
        if success == True:
            ROS2ImageMessage = self.bridgeObject.cv2_to_imgmsg(frame)
            self.publisher_.publish(ROS2ImageMessage)
            self.get_logger().info('Publishing %d' % self.count)
            self.count += 1
    
def main(args=None):
    rclpy.init(args=args)
    publsiherObject = PublisherNodeClass()
    rclpy.spin(publsiherObject)
    publsiherObject.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()