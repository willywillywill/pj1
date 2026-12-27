#!/opt/yolo_env/bin/python3
# -*- coding: utf-8 -*-
"""訂閱彩色相機影像，用 YOLO (NCNN) 辨識限速牌 30 / 40 / 50。

訂閱: /camera/color/image_raw   (sensor_msgs/Image)
發布: /speed_sign/speed_limit   (std_msgs/Int32)  目前畫面信心最高的速限，沒看到為 0
      /speed_sign/detections    (std_msgs/String) 所有偵測結果 (JSON)
      /speed_sign/image         (sensor_msgs/Image) 畫框影像，有人訂閱時才產生
"""
import json
import os
import re
import time

import numpy as np
import rospy
from sensor_msgs.msg import Image
from std_msgs.msg import Int32, String

import ncnn  # noqa: F401  比照 yolo.py，在 torch 之前載入
from ultralytics import YOLO

DEFAULT_MODEL = os.path.join(
    os.path.dirname(os.path.dirname(os.path.realpath(__file__))),
    "models", "best_ncnn_model")

# encoding: (通道數, 轉成 BGR 的通道順序)
ENCODINGS = {
    "bgr8": (3, [0, 1, 2]),
    "rgb8": (3, [2, 1, 0]),
    "bgra8": (4, [0, 1, 2]),
    "rgba8": (4, [2, 1, 0]),
    "mono8": (1, [0, 0, 0]),
}


def image_to_bgr(msg):
    """sensor_msgs/Image 轉 BGR 陣列 (YOLO 對 numpy 輸入預期 BGR)。"""
    if msg.encoding not in ENCODINGS:
        raise ValueError("不支援的影像格式: %s" % msg.encoding)
    channels, order = ENCODINGS[msg.encoding]
    data = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    data = data[:, :msg.width * channels]  # 去掉每列結尾的補齊位元組
    data = data.reshape(msg.height, msg.width, channels)
    return np.ascontiguousarray(data[:, :, order])


def bgr_to_image(bgr, header):
    msg = Image()
    msg.header = header  # 沿用原時間戳與座標系
    msg.height, msg.width = bgr.shape[:2]
    msg.encoding = "bgr8"
    msg.step = msg.width * 3
    msg.data = np.ascontiguousarray(bgr).tobytes()
    return msg


def class_to_speed(name):
    """類別名稱轉速限，例如 speed_30 -> 30。"""
    match = re.search(r"\d+", name)
    return int(match.group()) if match else 0


class SpeedSignNode:
    def __init__(self):
        model_path = rospy.get_param("~model", DEFAULT_MODEL)
        image_topic = rospy.get_param("~image_topic", "/camera/color/image_raw")
        self.conf = rospy.get_param("~conf", 0.5)
        self.last_time = None

        if not os.path.isdir(model_path):
            raise IOError("找不到模型資料夾: %s" % model_path)
        self.model = YOLO(model_path, task="detect")
        # 先跑一次，讓模型在收到第一張影像前就載入完成
        self.model.predict(np.zeros((480, 640, 3), np.uint8), verbose=False)

        self.pub_limit = rospy.Publisher("/speed_sign/speed_limit", Int32, queue_size=1)
        self.pub_det = rospy.Publisher("/speed_sign/detections", String, queue_size=1)
        self.pub_image = rospy.Publisher("/speed_sign/image", Image, queue_size=1)

        # queue_size=1 且 buff_size 夠大，推論較慢時只處理最新影像，不累積延遲
        rospy.Subscriber(image_topic, Image, self.callback,
                         queue_size=1, buff_size=2 ** 24)
        rospy.loginfo("限速牌辨識已啟動 | 影像: %s | 模型: %s | 類別: %s",
                      image_topic, model_path, list(self.model.names.values()))

    def callback(self, msg):
        try:
            start = time.perf_counter()
            result = self.model.predict(
                image_to_bgr(msg), conf=self.conf, verbose=False)[0]
            detections = self.parse(result)
            elapsed_ms = (time.perf_counter() - start) * 1000.0

            speed = detections[0]["speed"] if detections else 0
            self.pub_limit.publish(speed)
            self.pub_det.publish(json.dumps({
                "stamp": msg.header.stamp.to_sec(),
                "detections": detections,
            }))
            if self.pub_image.get_num_connections() > 0:
                self.pub_image.publish(bgr_to_image(result.plot(), msg.header))

            self.log(detections, elapsed_ms)
        except Exception as e:
            rospy.logerr_throttle(5, "處理影像失敗: %s" % e)

    def parse(self, result):
        """轉成 dict 清單，依信心值由高到低排序。"""
        detections = []
        for box, cls_id, conf in zip(result.boxes.xyxy.tolist(),
                                     result.boxes.cls.tolist(),
                                     result.boxes.conf.tolist()):
            name = result.names[int(cls_id)]
            detections.append({
                "speed": class_to_speed(name),
                "class": name,
                "conf": round(conf, 3),
                "box": [int(round(v)) for v in box],  # x1, y1, x2, y2 (像素)
            })
        return sorted(detections, key=lambda d: d["conf"], reverse=True)

    def log(self, detections, elapsed_ms):
        now = time.perf_counter()
        fps = 1.0 / (now - self.last_time) if self.last_time else 0.0
        self.last_time = now
        text = ", ".join("%d (%.2f)" % (d["speed"], d["conf"]) for d in detections)
        rospy.loginfo_throttle(1, "限速牌: %s | %.1f FPS | %.0f ms"
                               % (text or "無", fps, elapsed_ms))


if __name__ == "__main__":
    rospy.init_node("speed_sign")
    try:
        SpeedSignNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
