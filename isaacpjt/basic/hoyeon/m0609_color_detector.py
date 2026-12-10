"""[종합 미션] 색상 감지 노드 (PC B: ROS2)

위치: ~/cobot3_ws/src/m0609/m0609/m0609_color_detector.py
실행: ros2 run m0609 m0609_color_detector

/rgb (sensor_msgs/Image) 를 받아 HSV 로 파랑/초록 픽셀 면적을 세고,
더 넓은 쪽 색을 /color_id (std_msgs/Int32) 로 발행한다. 파랑=1, 초록=2, 둘 다 안 보이면 0 (미감지)
"""

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Int32

NONE, BLUE, GREEN = 0, 1, 2
COLOR_NAME = {NONE: "NONE", BLUE: "BLUE", GREEN: "GREEN"}
COLOR_LOG = {NONE: "0 (미감지)", BLUE: "1 (파랑 →Place 1)", GREEN: "2 (초록 →Place 2)"}
TEXT_BGR = {NONE: (200, 200, 200), BLUE: (255, 0, 0), GREEN: (0, 200, 0)}

# OpenCV HSV 범위 (H: 0~179, S: 0~255, V: 0~255)
# 바닥·로봇(흰색/회색)이 잡히지 않게 채도(S) 하한을 둔다
HSV_RANGES = {
    BLUE: (np.array([100, 120, 40]), np.array([130, 255, 255])),
    GREEN: (np.array([40, 120, 40]), np.array([80, 255, 255])),
}
MIN_PIXELS = 200     # 이보다 좁으면 "안 보임"
SHOW_WINDOW = True   # 감지 결과 창 띄우기 (화면 없는 PC 면 False)


def image_to_bgr(msg):
    """sensor_msgs/Image -> OpenCV BGR 배열 (cv_bridge 없이)"""
    channels = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4}.get(msg.encoding)
    if channels is None:
        raise ValueError(f"지원하지 않는 encoding: {msg.encoding}")
    buf = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    img = buf[:, : msg.width * channels].reshape(msg.height, msg.width, channels)
    convert = {
        "rgb8": cv2.COLOR_RGB2BGR,
        "rgba8": cv2.COLOR_RGBA2BGR,
        "bgra8": cv2.COLOR_BGRA2BGR,
    }.get(msg.encoding)
    return cv2.cvtColor(img, convert) if convert is not None else img.copy()


def detect_color(bgr):
    """(색 번호, {색: 면적(px)}) 를 돌려준다. 안 보이면 색 번호 0"""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    areas = {c: int(cv2.countNonZero(cv2.inRange(hsv, low, high))) for c, (low, high) in HSV_RANGES.items()}
    best = max(areas, key=areas.get)
    return (best if areas[best] >= MIN_PIXELS else NONE), areas


class ColorDetector(Node):
    def __init__(self):
        super().__init__("color_detector_node")
        self.create_subscription(Image, "/rgb", self.on_image, 10)
        self.pub = self.create_publisher(Int32, "/color_id", 10)
        self.last_color = None
        self.get_logger().info("색상 감지 노드 시작: /rgb -> /color_id (파랑=1, 초록=2, 미감지=0)")

    def on_image(self, msg):
        try:
            bgr = image_to_bgr(msg)
        except ValueError as e:
            self.get_logger().warn(str(e))
            return
        color, areas = detect_color(bgr)
        self.pub.publish(Int32(data=color))

        if color != self.last_color:  # 결과가 바뀔 때만 로그
            self.get_logger().info(
                f"color_id = {COLOR_LOG[color]}  blue_area={areas[BLUE]}  green_area={areas[GREEN]}"
            )
            self.last_color = color

        if SHOW_WINDOW:
            view = bgr.copy()
            cv2.putText(view, f"color_id = {color}  {COLOR_NAME[color]}" + (f" (id={color})" if color else ""),
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, TEXT_BGR[color], 2)
            cv2.imshow("color_detector", view)
            cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = ColorDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
