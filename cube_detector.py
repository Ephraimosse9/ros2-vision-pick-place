import rclpy
import cv2
import numpy as np

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge


class CubeDetector(Node):

    def __init__(self):
        super().__init__("cube_detector")

        self.bridge = CvBridge()
        self.camera_k = None

        self.camera_x = 0.45
        self.camera_y = 0.0
        self.camera_z = 1.90

        self.table_height = 0.75
        self.cube_height = 0.04

        self.info_subscription = self.create_subscription(
            CameraInfo,
            "/overhead_camera/camera_info",
            self.camera_info_callback,
            qos_profile_sensor_data
        )

        self.position_publisher = self.create_publisher(
            PointStamped,
            "/cube_detector/position",
            10
        )
        self.subscription = self.create_subscription(
            Image,
            "/overhead_camera/image",
            self.image_callback,
            qos_profile_sensor_data
        )

        self.publisher = self.create_publisher(
            Image,
            "/cube_detector/image",
            10
        )
    def camera_info_callback(self, msg):
        self.camera_k = msg.k


    def pixel_to_world(self, u, v):

        if self.camera_k is None:
            return None

        fx = self.camera_k[0]
        fy = self.camera_k[4]

        cx = self.camera_k[2]
        cy = self.camera_k[5]

        if fx <= 0 or fy <= 0:
            return None

        cube_top = self.table_height + self.cube_height

        depth = self.camera_z - cube_top

        # Pixel coordinates to camera coordinates
        xc = (u - cx) * depth / fx
        yc = (v - cy) * depth / fy

        # Camera coordinates to world coordinates
        x = self.camera_x - yc
        y = self.camera_y - xc

        # Centre of the cube
        z = self.table_height + self.cube_height / 2

        return x, y, z
    
    def image_callback(self, msg):

        # Convert ROS image to OpenCV image
        image = self.bridge.imgmsg_to_cv2(
            msg, desired_encoding="bgr8"
        ).copy()

        # Convert to HSV colour space
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

        # Define orange colour range
        lower = np.array([5, 100, 80])
        upper = np.array([30, 255, 255])

        # Extract orange pixels
        mask = cv2.inRange(hsv, lower, upper)

        # Find contours
        contours, _ = cv2.findContours(
            mask,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        )

        if contours:

            largest = max(contours, key=cv2.contourArea)

            if cv2.contourArea(largest) > 30:

                x, y, w, h = cv2.boundingRect(largest)

                # Calculate centre in pixel coordinates
                u = x + w // 2
                v = y + h // 2

                # Convert pixel coordinates to world coordinates
                position = self.pixel_to_world(u, v)

                if position is not None:

                    x_world, y_world, z_world = position

                    # Create position message
                    point = PointStamped()

                    point.header.stamp = msg.header.stamp
                    point.header.frame_id = "world"

                    point.point.x = x_world
                    point.point.y = y_world
                    point.point.z = z_world

                    # Publish physical position
                    self.position_publisher.publish(point)

                    self.get_logger().info(
                        f"World position: "
                        f"x={x_world:.4f}, "
                        f"y={y_world:.4f}, "
                        f"z={z_world:.4f}",
                        throttle_duration_sec=1.0
                    )

                # Draw bounding box
                cv2.rectangle(
                    image,
                    (x, y),
                    (x + w, y + h),
                    (0, 255, 0),
                    2
                )

                # Draw centre
                cv2.circle(
                    image, (u, v), 3, (0, 0, 255), -1
                )

                self.get_logger().info(
                    f"Cube detected: u={u}, v={v}",
                    throttle_duration_sec=1.0
                )

        # Publish processed image
        output = self.bridge.cv2_to_imgmsg(
            image, encoding="bgr8"
        )

        output.header = msg.header

        self.publisher.publish(output)


def main():
    rclpy.init()
    node = CubeDetector()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()