import rclpy
import time
import math
from collections import deque

import numpy as np

from room_explorer import RoomExplorer


class ConnectedExplorer(RoomExplorer):

    def serviceCallbacks(self):
        now = time.monotonic()

        if now - getattr(self, "lastCallbackService", 0.0) >= 0.05:
            for _ in range(4):
                rclpy.spin_once(self, timeout_sec=0.0)

            self.lastCallbackService = time.monotonic()


    def connectedCandidates(self, robotX, robotY):

        self.updateMap(0.5)

        costmap = self.getGlobalCostmap()

        if costmap is None:
            print("STOP: Global costmap unavailable")
            return []

        meta = costmap.metadata
        width = int(meta.size_x)
        height = int(meta.size_y)
        resolution = float(meta.resolution)

        originX = meta.origin.position.x
        originY = meta.origin.position.y

        grid = np.asarray(
            costmap.data, dtype=np.uint8
        ).reshape(height, width)

        robotCol = math.floor(
            (robotX - originX) / resolution
        )

        robotRow = math.floor(
            (robotY - originY) / resolution
        )

        if not (
            0 <= robotRow < height
            and 0 <= robotCol < width
        ):
            print("STOP: Robot outside global costmap")
            return []

        #Unknown, lethal and inscribed cells are excluded
        traversable = grid < 253

        startCost = int(grid[robotRow, robotCol])

        print(
            f"Robot costmap cell: {startCost}",
            flush=True
        )

        if not traversable[robotRow, robotCol]:
            print(
                "STOP: Robot position is blocked "
                "or unknown in the global costmap",
                flush=True
            )
            return []

        #Find all connected traversable cells
        reached = np.zeros(
            (height, width), dtype=bool
        )

        queue = deque([(robotRow, robotCol)])

        reached[robotRow, robotCol] = True

        processed = 0

        while queue:

            row, col = queue.popleft()

            for dr, dc in (
                (-1, 0), (1, 0),
                (0, -1), (0, 1)
            ):

                rr = row + dr
                cc = col + dc

                if not (
                    0 <= rr < height
                    and 0 <= cc < width
                ):
                    continue

                if reached[rr, cc]:
                    continue

                if not traversable[rr, cc]:
                    continue

                reached[rr, cc] = True

                queue.append((rr, cc))

            processed += 1

            if processed % 256 == 0:
                self.serviceCallbacks()

        #Select spaced viewpoints inside connected space
        candidates = []

        step = max(1, round(0.25 / resolution))

        for row in range(0, height, step):

            self.serviceCallbacks()

            for col in range(0, width, step):

                if not reached[row, col]:
                    continue

                x = originX + (col + 0.5) * resolution
                y = originY + (row + 0.5) * resolution

                distance = math.hypot(
                    x - robotX,
                    y - robotY
                )

                if not 0.60 <= distance <= 2.0:
                    continue

                if any(
                    math.hypot(x-vx, y-vy) < 0.50
                    for vx, vy in
                    self.visited + self.attempted
                ):
                    continue

                cost = int(grid[row, col])

                #Prefer unexplored viewpoints
                novelty = min(
                    (
                        math.hypot(x-vx, y-vy)
                        for vx, vy in self.visited
                    ),
                    default=1.0
                )

                score = (
                    1.5 * novelty
                    - 0.25 * distance
                    - cost / 253.0
                )

                candidates.append(
                    (score, x, y)
                )

        candidates.sort(reverse=True)

        print(
            f"Connected cells: {processed}; "
            f"candidate viewpoints: {len(candidates)}",
            flush=True
        )

        return candidates

    def reachableFrontier(self, robotX, robotY):

        candidates = self.connectedCandidates(
            robotX, robotY
        )

        checked = []

        for _, x, y in candidates:

            self.updateMap(0.1)

            if not self.motionReady():
                raise RuntimeError(
                    "Planning safety stop"
                )

            if any(
                math.hypot(x-cx, y-cy) < 0.40
                for cx, cy in checked
            ):
                continue

            if len(checked) >= 12:
                break

            if not self.isClear(x, y, radius=0.30):
                continue

            checked.append((x, y))

            goal = self.makePose(x, y)

            yaw = math.atan2(
                y - robotY,
                x - robotX
            )

            goal.pose.orientation.z = math.sin(yaw / 2)
            goal.pose.orientation.w = math.cos(yaw / 2)

            try:
                path = self.getPath(
                    self.makePose(robotX, robotY),
                    goal,
                    use_start=False
                )

            except Exception as error:
                print(f"Path check error: {error}")
                continue

            if path is None or len(path.poses) < 2:
                continue

            #Reject plans that terminate too far
            #from the requested inspection location
            endpoint = path.poses[-1].pose.position

            if math.hypot(
                endpoint.x - x,
                endpoint.y - y
            ) > 0.15:
                continue

            self.attempted.append((x, y))

            print(
                f"Accepted connected viewpoint: "
                f"({x:.2f}, {y:.2f})",
                flush=True
            )

            return goal

        print(
            f"No connected path accepted "
            f"after {len(checked)} checks",
            flush=True
        )

        return None

    def inspectionGoal(self):

        #The connected planner already searches
        #known-space inspection viewpoints
        return None
