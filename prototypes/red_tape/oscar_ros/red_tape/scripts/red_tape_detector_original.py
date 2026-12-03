#!/usr/bin/env python3

import cv2
import numpy as np


def detectRedTape(frame):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

    #Detect both red hue ranges
    lowerRed = cv2.inRange(
        hsv,
        np.array([0, 100, 70]),
        np.array([10, 255, 255])
    )

    upperRed = cv2.inRange(
        hsv,
        np.array([170, 100, 70]),
        np.array([179, 255, 255])
    )

    mask = cv2.bitwise_or(lowerRed, upperRed)

    #Remove small regions and fill gaps
    kernel = np.ones((5, 5), np.uint8)

    mask = cv2.morphologyEx(
        mask, cv2.MORPH_OPEN, kernel
    )

    mask = cv2.morphologyEx(
        mask, cv2.MORPH_CLOSE, kernel
    )

    contours, _ = cv2.findContours(
        mask,
        cv2.RETR_EXTERNAL,
        cv2.CHAIN_APPROX_SIMPLE
    )

    detections = []

    for contour in contours:
        area = cv2.contourArea(contour)

        if area < 150:
            continue

        x, y, w, h = cv2.boundingRect(contour)

        if w < 8 or h < 8:
            continue

        fillRatio = area / float(w * h)

        if fillRatio < 0.40:
            continue

        centerX = x + w / 2.0
        centerY = y + h / 2.0

        detections.append({
            "x": x,
            "y": y,
            "width": w,
            "height": h,
            "centerX": centerX,
            "centerY": centerY,
            "area": area,
            "fillRatio": fillRatio
        })

    return detections, mask


def annotateFrame(frame, detections):
    output = frame.copy()

    for index, detection in enumerate(detections):
        x = detection["x"]
        y = detection["y"]
        w = detection["width"]
        h = detection["height"]

        cv2.rectangle(
            output,
            (x, y),
            (x + w, y + h),
            (0, 255, 0),
            2
        )

        cv2.putText(
            output,
            f"Red tape {index + 1}",
            (x, max(20, y - 10)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (0, 255, 0),
            2
        )

    return output
