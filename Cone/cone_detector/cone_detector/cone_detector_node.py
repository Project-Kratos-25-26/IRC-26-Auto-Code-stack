#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cone_msgs.msg import ConeDetection, ConeDetectionArray
from cv_bridge import CvBridge
import cv2
import os
from ultralytics import YOLO
import numpy as np

import message_filters

class ConeDetectorNode(Node):
    def __init__(self):
        super().__init__('cone_detector_node')
        
        self.get_logger().info("--- Initializing Cone Detector Node ---")

        # Declare params
        self.declare_parameter('depth_topic', '/zed/zed_node/depth/depth_registered')
        self.depth_topic = self.get_parameter('depth_topic').value
        
        self.declare_parameter('model_path', '/home/kratos/ros2_ws/src/Cone/cone_detector/cone_detector/models/best.pt')
        self.model_path = self.get_parameter('model_path').value
        
        self.declare_parameter('confidence', 0.25)
        self.conf_thresh = float(self.get_parameter('confidence').value)

        self.image_topic= '/zed/zed_node/rgb/image_rect_color'

        # Log Param Configuration
        self.get_logger().info(f"RGB Topic: {self.image_topic}")
        self.get_logger().info(f"Depth Topic: {self.depth_topic}")
        self.get_logger().info(f"Model Path: {self.model_path}")
        self.get_logger().info(f"Confidence Threshold: {self.conf_thresh}")

        self.bridge = CvBridge()

        # Try loading YOLO model
        try:
            self.get_logger().info(f"Attempting to load YOLO model from: {self.model_path}")
            if not os.path.exists(self.model_path):
                self.get_logger().error(f"Model file NOT FOUND at: {self.model_path}")
            
            self.model = YOLO(self.model_path)
            # optional: names / palette
            self.names = getattr(self.model, 'names', {})
            self.get_logger().info("YOLO model loaded successfully.")
        except Exception as e:
            self.get_logger().error(f"CRITICAL: Failed to load YOLO model: {e}")
            self.model = None

        # ---------------- Utils ----------------
        self.color_ranges = {
            'red': {
                'lower': [np.array([0, 50, 50]), np.array([170, 50, 50])],
                'upper': [np.array([10, 255, 255]), np.array([180, 255, 255])]
            },
            'orange': {
                'lower': np.array([10, 100, 100]),
                'upper': np.array([25, 255, 255])
            },
            'yellow': {
                'lower': np.array([25, 100, 100]),
                'upper': np.array([35, 255, 255])
            },
            'green': {
                'lower': np.array([35, 50, 50]),
                'upper': np.array([85, 255, 255])
            },
            'blue': {
                'lower': np.array([85, 50, 50]),
                'upper': np.array([170, 255, 255])
            }
        }

        # ---------------- ROS I/O ----------------
        self.pub_detections = self.create_publisher(ConeDetectionArray, '/cone_detector/detections', 30)

        self.get_logger().info("Setting up ApproximateTimeSynchronizer...")
        self.rgb_sub = message_filters.Subscriber(self, Image, self.image_topic)
        self.depth_sub = message_filters.Subscriber(self, Image, self.depth_topic)

        # Syncs messages with matching timestamps (approximate 0.1s slop)
        self.ts = message_filters.ApproximateTimeSynchronizer(
            [self.rgb_sub, self.depth_sub], 10, 0.1
        )
        self.ts.registerCallback(self.image_cb)

        self.get_logger().info("Cone Detector Node ready and spinning.")

    def detect_color_in_roi(self, cv_image, x1, y1, x2, y2):
        roi = cv_image[y1:y2, x1:x2]
        if roi.size == 0:
            return "unknown"

        # Ensure BGR before HSV
        if roi.shape[2] == 4:
            roi = cv2.cvtColor(roi, cv2.COLOR_BGRA2BGR)

        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)

        max_pixels = 0
        best_color = "unknown"

        # Debug log for color counts (optional, can be noisy)
        # color_counts_log = []

        for name, ranges in self.color_ranges.items():
            if isinstance(ranges['lower'], list):
                mask1 = cv2.inRange(hsv, ranges['lower'][0], ranges['lower'][1])
                mask2 = cv2.inRange(hsv, ranges['upper'][0], ranges['upper'][1])
                mask = cv2.bitwise_or(mask1, mask2)
            else:
                mask = cv2.inRange(hsv, ranges['lower'], ranges['upper'])

            count = cv2.countNonZero(mask)
            # color_counts_log.append(f"{name}:{count}")

            if count > max_pixels:
                max_pixels = count
                best_color = name
        
        # Uncomment if you need deep color debugging
        # self.get_logger().info(f"Color Analysis for box ({x1},{y1}): {color_counts_log} -> Winner: {best_color}")

        return best_color

    def image_cb(self, rgb_msg, depth_msg):
        self.get_logger().info(f"Received Synced Pair! RGB TS: {rgb_msg.header.stamp.sec}, Depth TS: {depth_msg.header.stamp.sec}")

        try:
            # Convert RGB
            cv_image = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding='passthrough')
            # Convert Depth (32FC1 = 32-bit Float, 1 Channel)
            cv_depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='32FC1')
            
            self.get_logger().debug(f"Image shapes - RGB: {cv_image.shape}, Depth: {cv_depth.shape}")

        except Exception as e:
            self.get_logger().error(f"CV Bridge conversion failed: {e}")
            return

        # Ensure BGR for YOLO
        cv_image_bgr = cv_image
        if cv_image.shape[2] == 4:
            cv_image_bgr = cv2.cvtColor(cv_image, cv2.COLOR_BGRA2BGR)

        # YOLO Inference
        if self.model is None:
            self.get_logger().error("Model is None. Skipping inference.")
            return

        try:
            results = self.model.predict(cv_image_bgr, conf=self.conf_thresh, verbose=False)[0]
        except Exception as e:
            self.get_logger().error(f"YOLO Inference failed: {e}")
            return

        det_array = ConeDetectionArray()
        det_array.header = rgb_msg.header

        if results.boxes:
            num_boxes = len(results.boxes)
            self.get_logger().info(f"YOLO detected {num_boxes} objects.")

            for i, box in enumerate(results.boxes):
                x1, y1, x2, y2 = map(int, box.xyxy[0])
                conf = float(box.conf[0])
                
                # Dimensions
                w = float(x2 - x1)
                h = float(y2 - y1)
                cx = int((x1 + x2) / 2.0)
                cy = int((y1 + y2) / 2.0)

                # --- Debug Depth extraction ---
                bounds = 5
                y_min = max(0, cy-bounds)
                y_max = min(cv_depth.shape[0], cy+bounds)
                x_min = max(0, cx-bounds)
                x_max = min(cv_depth.shape[1], cx+bounds)

                roi_depth = cv_depth[y_min:y_max, x_min:x_max]
                
                # Calculate stats for debugging
                nan_count = np.count_nonzero(np.isnan(roi_depth))
                total_pixels = roi_depth.size
                valid_pixels = roi_depth[~np.isnan(roi_depth)]
                
                distance = -1.0
                if valid_pixels.size > 0:
                    distance = float(np.median(valid_pixels))
                
                self.get_logger().info(
                    f"Box {i+1}: Center({cx},{cy}) | "
                    f"Depth ROI size: {total_pixels} px | "
                    f"NaNs: {nan_count} | "
                    f"Valid Median: {distance:.3f}m"
                )

                if np.isnan(distance) or distance <= 0:
                    self.get_logger().warn(f"Box {i+1}: Invalid distance detected ({distance}).")
                    distance = -1.0 

                # Color Detection
                color = self.detect_color_in_roi(cv_image, x1, y1, x2, y2)

                det = ConeDetection()
                det.header = rgb_msg.header
                det.cx = float(cx)
                det.cy = float(cy)
                det.width = w
                det.height = h
                det.distance = distance
                det.confidence = conf
                det.color = color

                det_array.detections.append(det)
        else:
            self.get_logger().info("YOLO detected 0 objects.")

        self.pub_detections.publish(det_array)
        self.get_logger().info(f"Published {len(det_array.detections)} cone detections.")


def main(args=None):
    rclpy.init(args=args)
    node = ConeDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Keyboard Interrupt. Shutting down...")
    except Exception as e:
        node.get_logger().error(f"Unexpected error in main spin: {e}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()