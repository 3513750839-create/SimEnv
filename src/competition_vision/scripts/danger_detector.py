#!/home/robot/YOLOv8/venv/bin/python
# -*- coding: utf-8 -*-
"""
ROS1 Noetic + YOLOv8 danger detection node.

Input:
  /real_sense/rgb/image_raw   sensor_msgs/Image (camera)

Output:
  /yolo/annotated             sensor_msgs/Image (rgb8, with boxes + confidence)
  /yolo/detections            std_msgs/String (JSON)

Model:
  /home/robot/YOLOv8/runs/detect/train_v2/weights/best.pt
"""

import json
import os
import sys

# Make ROS Python packages importable from inside the YOLO virtualenv,
# without letting /usr/lib/python3/dist-packages shadow the venv packages.
ROS_PYTHON = "/opt/ros/noetic/lib/python3/dist-packages"
SIMENV_PYTHON = "/home/robot/SimEnv/devel/lib/python3/dist-packages"
for p in (ROS_PYTHON, SIMENV_PYTHON):
    if os.path.isdir(p) and p not in sys.path:
        sys.path.append(p)

import cv2
import numpy as np
import rospy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from ultralytics import YOLO

DEFAULT_MODEL_PATH = "/home/robot/YOLOv8/runs/detect/train_v2/weights/best.pt"
DEFAULT_IMAGE_TOPIC = "/real_sense/rgb/image_raw"
DEFAULT_ANNOTATED_TOPIC = "/yolo/annotated"
DEFAULT_DETECTIONS_TOPIC = "/yolo/detections"


def ros_image_to_bgr(msg):
    encoding = msg.encoding.lower()
    h, w = msg.height, msg.width

    if encoding in ("rgb8", "bgr8"):
        channels = 3
    elif encoding in ("rgba8", "bgra8"):
        channels = 4
    elif encoding in ("mono8", "8uc1"):
        channels = 1
    else:
        raise ValueError("Unsupported image encoding: %s" % msg.encoding)

    raw = np.frombuffer(msg.data, dtype=np.uint8)
    expected_row_bytes = w * channels
    packed = raw.reshape(h, msg.step)[:, :expected_row_bytes]

    if channels == 1:
        return cv2.cvtColor(packed.reshape(h, w), cv2.COLOR_GRAY2BGR)

    img = packed.reshape(h, w, channels)

    if encoding == "rgb8":
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    if encoding == "rgba8":
        return cv2.cvtColor(img, cv2.COLOR_RGBA2BGR)
    if encoding == "bgra8":
        return cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)

    return img.copy()


def bgr_to_ros_image(img, header, encoding="rgb8"):
    """Publish an OpenCV BGR image as an RGB camera topic for rviz."""
    if encoding == "rgb8":
        img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)

    out = Image()
    out.header = header
    out.height = img.shape[0]
    out.width = img.shape[1]
    out.encoding = encoding
    out.is_bigendian = 0
    out.step = img.shape[1] * img.shape[2]
    out.data = np.ascontiguousarray(img).tobytes()
    return out


class YoloRosNode:
    def __init__(self):
        model_path = rospy.get_param("~model_path", DEFAULT_MODEL_PATH)
        self.image_topic = rospy.get_param("~input_topic", DEFAULT_IMAGE_TOPIC)
        annotated_topic = rospy.get_param("~annotated_topic", DEFAULT_ANNOTATED_TOPIC)
        detections_topic = rospy.get_param("~detections_topic", DEFAULT_DETECTIONS_TOPIC)
        self.conf_thres = rospy.get_param("~conf_threshold", 0.50)
        self.device = rospy.get_param("~device", 0)
        self.encoding = rospy.get_param("~image_encoding", "rgb8")

        rospy.loginfo("Loading YOLO model: %s", model_path)
        self.model = YOLO(model_path)
        self.names = self.model.names

        self.annotated_pub = rospy.Publisher(annotated_topic, Image, queue_size=1)
        self.det_pub = rospy.Publisher(detections_topic, String, queue_size=10)

        self.sub = rospy.Subscriber(
            self.image_topic,
            Image,
            self.image_callback,
            queue_size=1,
            buff_size=2 ** 24,
        )

        rospy.loginfo("YOLO ROS node started")
        rospy.loginfo("Input topic: %s", self.image_topic)
        rospy.loginfo("Annotated topic: %s (%s)", annotated_topic, self.encoding)
        rospy.loginfo("Detection topic: %s", detections_topic)

    def image_callback(self, msg):
        try:
            frame = ros_image_to_bgr(msg)

            results = self.model.predict(
                source=frame,
                conf=self.conf_thres,
                device=self.device,
                rect=False,
                verbose=False,
            )

            result = results[0]
            detections = []

            if result.boxes is not None:
                for box in result.boxes:
                    cls_id = int(box.cls.item())
                    conf = float(box.conf.item())
                    x1, y1, x2, y2 = [float(v) for v in box.xyxy[0].tolist()]
                    class_name = self.names[cls_id]

                    detections.append({
                        "class_id": cls_id,
                        "class_name": class_name,
                        "confidence": round(conf, 4),
                        "bbox_xyxy": [round(x1, 1), round(y1, 1),
                                      round(x2, 1), round(y2, 1)],
                        "center_uv": [round((x1 + x2) / 2.0, 1),
                                      round((y1 + y2) / 2.0, 1)],
                    })

                    if class_name == "danger":
                        rospy.loginfo_throttle(
                            1.0,
                            "DANGER detected: conf=%.3f center=(%.1f, %.1f)",
                            conf,
                            (x1 + x2) / 2.0,
                            (y1 + y2) / 2.0,
                        )

            payload = {
                "stamp": msg.header.stamp.to_sec(),
                "frame_id": msg.header.frame_id,
                "detections": detections,
            }
            self.det_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

            annotated = result.plot()
            self.annotated_pub.publish(
                bgr_to_ros_image(annotated, msg.header, self.encoding)
            )

        except Exception as exc:
            rospy.logerr_throttle(1.0, "YOLO callback error: %s", str(exc))


if __name__ == "__main__":
    rospy.init_node("yolo_danger_detector", anonymous=False)
    YoloRosNode()
    rospy.spin()
