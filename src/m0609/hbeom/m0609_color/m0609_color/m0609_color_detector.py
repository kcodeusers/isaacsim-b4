"""[PC B · ROS2] 손목 카메라 색 감지 노드

    구독  /rgb       sensor_msgs/Image (Isaac 손목 D455 컬러, rgb8)
    발행  /detected_color  std_msgs/Int32    1 = 파랑, 2 = 초록, 0 = 못 찾음

    방법: HSV 로 바꿔 파랑·초록 범위를 뽑고, 영상 가운데 영역(ROI)에서 가장 큰 덩어리의 색을 고름
          (일반 비전으로 충분한 문제라 AI 모델은 쓰지 않음)

실행
    ros_set
    source ~/cobot3_ws/install/setup.bash
    ros2 run m0609_color m0609_color_detector
    ros2 run m0609_color m0609_color_detector --ros-args -p show:=true     # 확인 창 띄우기
"""
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Int32

# OpenCV HSV: H 0~179, S 0~255, V 0~255
# Isaac 기본 바닥이 옅은 파랑(S 100~130)이라 S 하한을 높게 잡아 큐브(S 160 이상)만 남김
RANGES = {
    1: ("파랑", np.array([100, 160, 60]), np.array([130, 255, 255])),
    2: ("초록", np.array([40, 120, 60]), np.array([85, 255, 255])),
}
KERNEL = np.ones((5, 5), np.uint8)


def classify(bgr, roi=0.8, min_area=1500):
    """가장 큰 색 덩어리로 판단 -> (색 id, {id: 덩어리 면적}, {id: 외곽선}, ROI 시작점)
    전체 픽셀 수로 세면 바닥·마커의 흩어진 픽셀이 쌓여 오판하므로, 한 덩어리 면적만 봄"""
    h, w = bgr.shape[:2]
    mh, mw = int(h * (1 - roi) / 2), int(w * (1 - roi) / 2)
    hsv = cv2.cvtColor(bgr[mh:h - mh, mw:w - mw], cv2.COLOR_BGR2HSV)
    areas, blobs = {}, {}
    for cid, (_, lo, hi) in RANGES.items():
        mask = cv2.morphologyEx(cv2.inRange(hsv, lo, hi), cv2.MORPH_OPEN, KERNEL)
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        blobs[cid] = max(cnts, key=cv2.contourArea) if cnts else None
        areas[cid] = int(cv2.contourArea(blobs[cid])) if cnts else 0
    best = max(areas, key=areas.get)
    return (best if areas[best] >= min_area else 0), areas, blobs, (mw, mh)


class ColorDetector(Node):
    def __init__(self):
        super().__init__("m0609_color_detector")
        self.declare_parameter("image_topic", "rgb")
        self.declare_parameter("result_topic", "detected_color")  # 팀원 Isaac(pick_place_color 노드)이 구독하는 이름
        self.declare_parameter("min_area", 1500)     # 덩어리 면적(픽셀)이 이 이상이어야 인정
        self.declare_parameter("roi", 0.8)           # 가운데 몇 % 만 볼지 (가장자리의 마커 무시)
        self.declare_parameter("show", False)
        g = self.get_parameter
        self.min_area, self.roi, self.show = g("min_area").value, g("roi").value, g("show").value

        # 센서 QoS(best effort) 로 구독하면 발행 쪽이 reliable 이든 best effort 든 다 받음
        self.create_subscription(Image, g("image_topic").value, self.on_image, qos_profile_sensor_data)
        self.pub = self.create_publisher(Int32, g("result_topic").value, 10)
        self.last, self.count = None, 0
        self.get_logger().info(f"구독 /{g('image_topic').value} -> 발행 /{g('result_topic').value}")

    def to_bgr(self, msg):
        ch = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4}.get(msg.encoding)
        if ch is None:
            self.get_logger().warn(f"지원하지 않는 인코딩: {msg.encoding}", throttle_duration_sec=5.0)
            return None
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch]
        img = img.reshape(msg.height, msg.width, ch)
        code = {"rgb8": cv2.COLOR_RGB2BGR, "rgba8": cv2.COLOR_RGBA2BGR, "bgra8": cv2.COLOR_BGRA2BGR}.get(msg.encoding)
        return cv2.cvtColor(img, code) if code is not None else img.copy()

    def on_image(self, msg):
        bgr = self.to_bgr(msg)
        if bgr is None:
            return
        cid, areas, blobs, (ox, oy) = classify(bgr, self.roi, self.min_area)
        self.pub.publish(Int32(data=cid))
        self.count += 1
        if cid != self.last:
            name = RANGES[cid][0] if cid else "없음"
            self.get_logger().info(f"감지: {name} ({cid}) | 덩어리 면적 파랑 {areas[1]}, 초록 {areas[2]} px")
            self.last = cid
        if self.show:
            vis = bgr.copy()
            h, w = vis.shape[:2]
            cv2.rectangle(vis, (ox, oy), (w - ox, h - oy), (255, 255, 255), 1)
            if cid:
                x, y, bw, bh = cv2.boundingRect(blobs[cid])
                cv2.rectangle(vis, (x + ox, y + oy), (x + ox + bw, y + oy + bh), (0, 0, 255), 2)
            cv2.putText(vis, f"color_id = {cid}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2)
            cv2.imshow("m0609_color_detector", vis)
            cv2.waitKey(1)


def main():
    rclpy.init()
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
