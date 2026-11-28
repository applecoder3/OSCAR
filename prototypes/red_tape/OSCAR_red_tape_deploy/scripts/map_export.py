#!/usr/bin/env python3

import csv
import math
from pathlib import Path

import cv2
import numpy as np
import yaml


def exportMap(grid, detections, directory):
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)

    width = grid.info.width
    height = grid.info.height
    resolution = grid.info.resolution

    origin = grid.info.origin.position
    q = grid.info.origin.orientation

    yaw = math.atan2(
        2 * (q.w*q.z + q.x*q.y),
        1 - 2 * (q.y*q.y + q.z*q.z)
    )

    data = np.asarray(
        grid.data, dtype=np.int16
    ).reshape(height, width)

    image = np.full(
        (height, width), 205, dtype=np.uint8
    )

    image[(data >= 0) & (data <= 25)] = 254
    image[data >= 65] = 0

    image = np.flipud(image).copy()

    cv2.imwrite(
        str(directory / "room_map.pgm"), image
    )

    metadata = {
        "image": "room_map.pgm",
        "resolution": float(resolution),
        "origin": [
            float(origin.x),
            float(origin.y),
            float(yaw)
        ],
        "negate": 0,
        "occupied_thresh": 0.65,
        "free_thresh": 0.25
    }

    with open(directory / "room_map.yaml", "w") as file:
        yaml.safe_dump(metadata, file)

    scale = 4

    marked = cv2.resize(
        image,
        None,
        fx=scale,
        fy=scale,
        interpolation=cv2.INTER_NEAREST
    )

    marked = cv2.cvtColor(
        marked, cv2.COLOR_GRAY2BGR
    )

    with open(
        directory / "red_tape_locations.csv",
        "w",
        newline=""
    ) as file:

        writer = csv.writer(file)

        writer.writerow([
            "ID", "X_m", "Y_m", "Observations"
        ])

        for index, detection in enumerate(
            detections, start=1
        ):
            x = detection["x"]
            y = detection["y"]

            dx = x - origin.x
            dy = y - origin.y

            gx = (
                math.cos(yaw)*dx
                + math.sin(yaw)*dy
            ) / resolution

            gy = (
                -math.sin(yaw)*dx
                + math.cos(yaw)*dy
            ) / resolution

            px = int(gx * scale)
            py = int((height - 1 - gy) * scale)

            writer.writerow([
                index,
                round(x, 3),
                round(y, 3),
                detection.get("observations", 1)
            ])

            cv2.circle(
                marked, (px, py),
                6, (0, 0, 255), -1
            )

            cv2.putText(
                marked,
                str(index),
                (px + 8, py - 8),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 0, 255),
                2
            )

    cv2.imwrite(
        str(directory / "red_tape_map.png"),
        marked
    )
