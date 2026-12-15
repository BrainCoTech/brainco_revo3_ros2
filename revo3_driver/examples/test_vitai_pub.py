#!/usr/bin/env python3
"""Standalone official-style ViTai ROS 2 publisher (10 ms timer)."""

from pathlib import Path
import sys

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, PointCloud
from geometry_msgs.msg import Point32
from std_msgs.msg import String

# Source execution uses ../vitai_node; ros2 run finds the installed helper beside us.
source_scripts = Path(__file__).resolve().parent.parent / "vitai_node"
if source_scripts.is_dir():
    sys.path.insert(0, str(source_scripts))
from vitai_backend import _load_sdk


class VtPublisherNode(Node):
    def __init__(self):
        super().__init__("VtPublisherNode")
        qos_profile = QoSProfile(depth=10)
        self.raw_img_pub = self.create_publisher(Image, "raw_img", qos_profile)
        self.warped_img_pub = self.create_publisher(Image, "warped_img", qos_profile)
        self.depth_map_pub = self.create_publisher(Image, "depth_map", qos_profile)

        # 通过使用ros2标准 PointCloud 来发布marker数据
        self.origin_markers_pub = self.create_publisher(PointCloud, "origin_markers", qos_profile)
        self.markers_pub = self.create_publisher(PointCloud, "markers", qos_profile)
        self.vector_pub = self.create_publisher(PointCloud, "vector", qos_profile)

        self.slip_state_pub = self.create_publisher(String, "slip_state", qos_profile)

        self.timer = None
        self.bridge = CvBridge()
        self.finder = None
        self.vtsensor = None
        self.declare_parameter("serial_number", "")
        try:
            self.init_vt()
            self.timer = self.create_timer(0.01, self.timer_callback)
        except Exception:
            self.destroy_node()
            raise

    def init_vt(self):
        sdk = _load_sdk()
        self.sdk_error = sdk.VTSError
        self.data_types = sdk.VTSDataType
        self.finder = sdk.VTSDeviceFinder()
        serials = self.finder.get_sns()
        if not serials:
            raise RuntimeError("No ViTai sensors found")
        serial = self.get_parameter("serial_number").value.strip() or serials[0]
        if serial not in serials:
            raise RuntimeError(f"ViTai sensor {serial} not found; available: {serials}")
        config = self.finder.get_device_by_sn(serial)
        self.vtsensor = sdk.VTSensor(config=config)
        self.vtsensor.calibrate()
        self.get_logger().info(f"ViTai sensor {serial}: collection timer 10 ms")

    def timer_callback(self):
        try:
            data = self.vtsensor.collect_sensor_data(
                    self.data_types.TIME_STAMP,
                    self.data_types.RAW_IMG,
                    self.data_types.WARPED_IMG,
                    self.data_types.DIFF_IMG,
                    self.data_types.DEPTH_MAP,
                    self.data_types.MARKER_IMG,
                    self.data_types.MARKER_ORIGIN_VECTOR,
                    self.data_types.MARKER_CURRENT_VECTOR,
                    self.data_types.MARKER_OFFSET_VECTOR,
                    self.data_types.XYZ_VECTOR,
                    self.data_types.SLIP_STATE
                )
        except self.sdk_error as e:
            self.get_logger().error(f"Error collecting sensor data: {e}, suggestion: {getattr(e, 'suggestion', '')}")
            return
        
        raw_frame = data[self.data_types.RAW_IMG]
        warped_frame = data[self.data_types.WARPED_IMG]
        depth_map = data[self.data_types.DEPTH_MAP]
        origin_markers = data[self.data_types.MARKER_ORIGIN_VECTOR]
        current_markers = data[self.data_types.MARKER_CURRENT_VECTOR]
        slip_state = data[self.data_types.SLIP_STATE]
        xyz_vector = data[self.data_types.XYZ_VECTOR]


        self.publish_image(self.raw_img_pub, raw_frame, encoding="bgr8")
        self.publish_image(self.warped_img_pub, warped_frame, encoding="bgr8")
        self.publish_image(self.depth_map_pub, depth_map, encoding="32FC1")
        self.publish_marker(self.origin_markers_pub, origin_markers)
        self.publish_marker(self.markers_pub, current_markers)
        self.publish_msg(self.slip_state_pub, slip_state.name)
        self.publish_vector(self.vector_pub, xyz_vector) 
            
    def publish_image(self, pub, image, encoding):
        if image is None:
            return
        ros_img = self.bridge.cv2_to_imgmsg(image, encoding=encoding)
        ros_img.header.stamp = self.get_clock().now().to_msg()
        ros_img.header.frame_id = "vitai_sensor"
        pub.publish(ros_img)

    def publish_marker(self, pub, markers):
        """发布 marker 点云数据 (N, 2) -> PointCloud"""
        if markers is None:
            return
            
        msg = PointCloud()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "vitai_sensor"
        
        markers = markers.reshape(-1, 2)
        
        for i in range(len(markers)):
            p = Point32()
            p.x = float(markers[i, 0])
            p.y = float(markers[i, 1])
            p.z = 0.0
            msg.points.append(p)
        
        pub.publish(msg)

    def publish_vector(self, pub, vector):
        """发布3D向量 -> PointCloud"""
        if vector is None:
            return
        msg = PointCloud()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "vitai_sensor"
        vector = vector.reshape(-1, 3)
        for i in range(len(vector)):
            p = Point32()
            p.x = float(vector[i, 0])
            p.y = float(vector[i, 1])
            p.z = float(vector[i,2])
            msg.points.append(p)

        pub.publish(msg)

    def publish_msg(self, pub, data):
        msg = String()
        msg.data = data
        pub.publish(msg)

    def destroy_node(self):
        if self.timer is not None:
            self.timer.cancel()
        if self.vtsensor is not None:
            try:
                self.vtsensor.release()
            except Exception as error:
                self.get_logger().error(f"Error releasing ViTai sensor: {error}")
            finally:
                self.vtsensor = None
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = VtPublisherNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
