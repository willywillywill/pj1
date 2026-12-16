#!/opt/yolo_env/bin/python3
# -*- coding: utf-8 -*-
"""訂閱 RGB + 對齊後深度,用 YOLO26 過濾後發布。
保留條件:像素屬於偵測到的物體、深度在 [min_depth, max_depth] 內,
且與該物體深度中位數相差不超過 depth_tolerance。"""
import cv2
import numpy as np
import message_filters
import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
import ncnn
import torch
from ultralytics import YOLO


def depth_to_meters(depth):
    """16UC1 單位為 mm,32FC1 單位為 m;無效值一律設為 0。"""
    if depth.dtype == np.uint16:
        return depth.astype(np.float32) * 0.001
    meters = depth.astype(np.float32)
    return np.where(np.isfinite(meters), meters, 0.0)


def object_mask(result, index, shape):
    """有分割結果就用輪廓,否則退回使用 bounding box。"""
    mask = np.zeros(shape, np.uint8)
    if result.masks is not None:
        polygon = result.masks.xy[index]
        if len(polygon) >= 3:
            cv2.fillPoly(mask, [polygon.astype(np.int32)], 1)
    else:
        x1, y1, x2, y2 = result.boxes.xyxy[index].cpu().numpy().astype(int)
        mask[max(y1, 0):max(y2, 0), max(x1, 0):max(x2, 0)] = 1
    return mask.astype(bool)


class YoloRgbdFilter:
    def __init__(self):
        model_path = rospy.get_param("~model", "yolo26n-seg.pt")
        self.conf = rospy.get_param("~conf", 0.5)
        self.imgsz = rospy.get_param("~imgsz", 640)
        self.min_depth = rospy.get_param("~min_depth", 0.2)
        self.max_depth = rospy.get_param("~max_depth", 3.0)
        self.tolerance = rospy.get_param("~depth_tolerance", 0.3)  # <=0 代表停用
        classes = str(rospy.get_param("~classes", "")).strip()
        self.classes = [int(c) for c in classes.split(",")] if classes else None

        self.model = YOLO(model_path)
        self.bridge = CvBridge()

        self.pub_rgb = rospy.Publisher("~rgb_filtered", Image, queue_size=1)
        self.pub_depth = rospy.Publisher("~depth_filtered", Image, queue_size=1)
        self.pub_debug = rospy.Publisher("~debug", Image, queue_size=1)

        # buff_size 要夠大,否則推論較慢時會累積舊影像造成延遲
        rgb_sub = message_filters.Subscriber(
            rospy.get_param("~rgb_topic", "/camera/color/image_raw"),
            Image, queue_size=1, buff_size=2 ** 24)
        depth_sub = message_filters.Subscriber(
            rospy.get_param("~depth_topic", "/camera/aligned_depth_to_color/image_raw"),
            Image, queue_size=1, buff_size=2 ** 24)
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [rgb_sub, depth_sub], queue_size=10, slop=0.05)
        self.sync.registerCallback(self.callback)
        rospy.loginfo("YOLO26 RGB-D filter ready: %s", model_path)

    def callback(self, rgb_msg, depth_msg):
        try:
            bgr = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding="bgr8")
            depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding="passthrough")
            if depth.shape[:2] != bgr.shape[:2]:
                rospy.logerr_throttle(
                    5, "RGB %s 與深度 %s 尺寸不同,請使用對齊到彩色影像的深度"
                    % (bgr.shape[:2], depth.shape[:2]))
                return

            result = self.model.predict(
                bgr, conf=self.conf, imgsz=self.imgsz,
                classes=self.classes, verbose=False)[0]
            keep, labels = self.build_mask(result, depth_to_meters(depth))

            rgb_out = np.where(keep[..., None], bgr, 0).astype(np.uint8)
            invalid = 0 if depth.dtype == np.uint16 else np.nan
            depth_out = np.where(keep, depth, invalid).astype(depth.dtype)

            self.publish(self.pub_rgb, rgb_out, "bgr8", rgb_msg.header)
            self.publish(self.pub_depth, depth_out, depth_msg.encoding, depth_msg.header)

            if self.pub_debug.get_num_connections() > 0:
                debug = result.plot()
                for text, x, y in labels:
                    cv2.putText(debug, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX,
                                0.6, (0, 255, 255), 2)
                self.publish(self.pub_debug, debug, "bgr8", rgb_msg.header)
        except Exception as e:
            rospy.logerr_throttle(5, "處理影像失敗: %s" % e)

    def build_mask(self, result, meters):
        keep = np.zeros(meters.shape, bool)
        labels = []
        in_range = (meters > 0) & (meters >= self.min_depth) & (meters <= self.max_depth)
        for i in range(len(result.boxes)):
            valid = object_mask(result, i, meters.shape) & in_range
            if not valid.any():
                continue
            distance = float(np.median(meters[valid]))
            if self.tolerance > 0:  # 去除混入的背景與飛點
                valid &= np.abs(meters - distance) <= self.tolerance
            keep |= valid
            x1, y1 = result.boxes.xyxy[i].cpu().numpy().astype(int)[:2]
            name = result.names[int(result.boxes.cls[i])]
            labels.append(("%s %.2fm" % (name, distance), int(x1), int(y1) + 20))
        return keep, labels

    def publish(self, publisher, image, encoding, header):
        msg = self.bridge.cv2_to_imgmsg(image, encoding=encoding)
        msg.header = header  # 沿用原時間戳與座標系
        publisher.publish(msg)


if __name__ == "__main__":
    rospy.init_node("yolo26_rgbd_filter")
    YoloRgbdFilter()
    rospy.spin()
