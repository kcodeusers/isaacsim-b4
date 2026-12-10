"""[종합 미션] 색상 감지 노드 (PC B: ROS2)

위치: ~/cobot3_ws/src/m0609/m0609/m0609_color_detector.py
실행: ros2 run m0609 m0609_color_detector

/rgb (sensor_msgs/Image) 를 받아 HSV 로 파랑/초록 픽셀을 세고,
더 많은 쪽 색을 /color_id (std_msgs/Int32) 로 발행한다. 파랑=1, 초록=2
(어느 색도 충분히 안 보이면 발행하지 않는다)
"""

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Int32

BLUE, GREEN = 1, 2
COLOR_NAME = {BLUE: "blue", GREEN: "green"}

# OpenCV HSV 범위 (H: 0~179, S: 0~255, V: 0~255)
# 바닥(회청색)이 파랑으로 잡히지 않게 채도(S) 하한을 높게 둔다
HSV_RANGES = {
    BLUE: (np.array([100, 170, 40]), np.array([130, 255, 255])),
    GREEN: (np.array([40, 170, 40]), np.array([80, 255, 255])),
}
ROI_RATIO = 0.6      # 영상 가운데 60% 영역만 본다 (가장자리의 마커가 섞이지 않게)
MIN_PIXELS = 200     # 이보다 적으면 "안 보임"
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
    """(색 번호 또는 None, {색: 픽셀 수}, {색: 마스크}) 를 돌려준다"""
    h, w = bgr.shape[:2]
    my, mx = int(h * (1 - ROI_RATIO) / 2), int(w * (1 - ROI_RATIO) / 2)
    roi = bgr[my : h - my, mx : w - mx]
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    masks = {c: cv2.inRange(hsv, low, high) for c, (low, high) in HSV_RANGES.items()}
    counts = {c: int(cv2.countNonZero(m)) for c, m in masks.items()}
    best = max(counts, key=counts.get)
    return (best if counts[best] >= MIN_PIXELS else None), counts, masks


class ColorDetector(Node):
    def __init__(self):
        super().__init__("m0609_color_detector")
        self.create_subscription(Image, "/rgb", self.on_image, 10)
        self.pub = self.create_publisher(Int32, "/color_id", 10)
        self.last_color = None
        self.get_logger().info("색상 감지 노드 시작: /rgb -> /color_id (blue=1, green=2)")

    def on_image(self, msg):
        try:
            bgr = image_to_bgr(msg)
        except ValueError as e:
            self.get_logger().warn(str(e))
            return
        color, counts, masks = detect_color(bgr)

        if color is not None:
            self.pub.publish(Int32(data=color))
        if color != self.last_color:  # 바뀔 때만 로그
            name = COLOR_NAME.get(color, "none")
            self.get_logger().info(
                f"color_id={color or 0} ({name}) | blue {counts[BLUE]} px, green {counts[GREEN]} px"
            )
            self.last_color = color

        if SHOW_WINDOW:
            self.show(bgr, color, masks)

    def show(self, bgr, color, masks):
        h, w = bgr.shape[:2]
        my, mx = int(h * (1 - ROI_RATIO) / 2), int(w * (1 - ROI_RATIO) / 2)
        view = bgr.copy()
        if color is not None:
            view[my : h - my, mx : w - mx][masks[color] > 0] = (0, 0, 255)  # 감지된 픽셀을 빨갛게
        cv2.rectangle(view, (mx, my), (w - mx, h - my), (255, 255, 255), 1)
        text = f"color_id={color or 0} {COLOR_NAME.get(color, 'none')}"
        cv2.putText(view, text, (5, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        cv2.imshow("m0609_color_detector", view)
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
