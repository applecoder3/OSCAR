#!/usr/bin/env python3

import math
import os
import sys
import time
from pathlib import Path

import rclpy

from std_msgs.msg import Bool, String
from sensor_msgs.msg import Image
from rclpy.qos import qos_profile_sensor_data
from lifecycle_msgs.srv import GetState

root = Path(__file__).resolve().parent.parent

sys.path.insert(
    0,
    str(root / "ros2_ws/src/rover_navigation/rover_navigation")
)

from smart_explorer import SmartExplorer


class RoomExplorer(SmartExplorer):

    def __init__(self):
        super().__init__()

        self.hardwareStatus = {}
        self.statusTime = 0.0
        self.cameraTime = 0.0
        self.visited = []

        self.armPub = self.create_publisher(
            Bool, "/pico/arm", 10
        )

        self.create_subscription(
            String, "/pico/status",
            self.statusCallback, 10
        )

        self.create_subscription(
            Image, "/camera/image_raw",
            self.cameraCallback,
            qos_profile_sensor_data
        )

        self.deadline = time.monotonic() + 900

    def statusCallback(self, msg):
        self.hardwareStatus = dict(
            item.split("=", 1)
            for item in msg.data.split(";")
            if "=" in item
        )
        self.statusTime = time.monotonic()

    def cameraCallback(self, msg):
        self.cameraTime = time.monotonic()

    def sensorsReady(self):
        return (
            time.monotonic() - self.statusTime < 1.0
            and time.monotonic() - self.cameraTime < 2.0
            and self.hardwareStatus.get("firmware_ready") == "True"
            and self.hardwareStatus.get("scan_ok") == "True"
            and self.hardwareStatus.get("odom_ok") == "True"
            and self.hardwareStatus.get("estop") == "False"
        )

    def motionReady(self):
        now = time.monotonic()
        position = self.robotPosition()

        checks = {
            "status_fresh": now - self.statusTime < 1.0,
            "firmware_ready": self.hardwareStatus.get("firmware_ready") == "True",
            "scan_ok": self.hardwareStatus.get("scan_ok") == "True",
            "odom_ok": self.hardwareStatus.get("odom_ok") == "True",
            "estop_clear": self.hardwareStatus.get("estop") == "False",
            "armed": self.hardwareStatus.get("armed") == "True",
            "robot_pose": position is not None,
            "mission_time": now < self.deadline
        }

        failed = [name for name, value in checks.items() if not value]

        if failed:
            print("FAILED CHECKS:", failed, flush=True)
            print("Hardware:", self.hardwareStatus, flush=True)
            print("Status age:", now - self.statusTime, flush=True)
            print("Camera age:", now - self.cameraTime, flush=True)

        return all(checks.values())

    def waitForNav2(self):
        for name in (
            "controller_server",
            "planner_server",
            "behavior_server",
            "bt_navigator",
            "velocity_smoother",
            "collision_monitor"
        ):
            client = self.create_client(
                GetState, f"/{name}/get_state"
            )

            deadline = time.monotonic() + 60

            while time.monotonic() < deadline:

                if not client.wait_for_service(
                    timeout_sec=1.0
                ):
                    continue

                future = client.call_async(
                    GetState.Request()
                )

                rclpy.spin_until_future_complete(
                    self, future, timeout_sec=2.0
                )

                if (
                    future.done()
                    and future.result() is not None
                    and future.result().current_state.id == 3
                ):
                    print(f"ACTIVE: {name}", flush=True)
                    break

            else:
                raise RuntimeError(f"Inactive Nav2 node: {name}")

            self.destroy_client(client)

    def waitForHardware(self):
        deadline = time.monotonic() + 45

        while time.monotonic() < deadline:

            self.updateMap(0.2)

            if (
                self.currentMap is not None
                and self.robotPosition() is not None
                and self.sensorsReady()
            ):
                return

        raise RuntimeError(
            "Map, camera, LiDAR, odometry or UART unavailable"
        )

    def arm(self):
        self.armPub.publish(Bool(data=True))

        deadline = time.monotonic() + 3

        while time.monotonic() < deadline:

            self.updateMap(0.1)

            if self.motionReady():
                print("Motors armed", flush=True)
                return

        raise RuntimeError("Motor arming failed")

    def monitorTask(self, timeout):
        deadline = time.monotonic() + timeout

        while not self.isTaskComplete():

            #Hardware safety failure
            if not self.motionReady():
                self.armPub.publish(Bool(data=False))
                self.cancelTask()

                raise RuntimeError(
                    "Hardware safety stop"
                )

            #Navigation timeout
            if time.monotonic() >= deadline:

                print(
                    "Navigation timeout: canceling viewpoint",
                    flush=True
                )

                self.cancelTask()
                cancelDeadline = time.monotonic() + 5.0

                while not self.isTaskComplete():

                    if (
                        not self.motionReady()
                        or time.monotonic() >= cancelDeadline
                    ):
                        self.armPub.publish(Bool(data=False))

                        raise RuntimeError(
                            "Unsafe or incomplete cancellation"
                        )

                if not self.motionReady():
                    self.armPub.publish(Bool(data=False))
                    raise RuntimeError("Hardware safety stop")

                return "FAILED"

        return self.getResult().name

    def stationaryInspection(self, duration=4.0):
        deadline = time.monotonic() + duration

        print("Stationary camera inspection", flush=True)

        while time.monotonic() < deadline:
            self.updateMap(0.1)

            if not self.motionReady():
                self.armPub.publish(Bool(data=False))
                raise RuntimeError("Inspection safety stop")

        print("Inspection period complete", flush=True)

    def inspect(self):
        print("Inspecting surroundings", flush=True)

        #Eight viewing directions, 45 degrees apart
        for index in range(8):

            self.stationaryInspection(4.0)

            if not self.motionReady():
                raise RuntimeError("Inspection safety stop")

            print(
                f"Camera inspection {index + 1}/8",
                flush=True
            )

            if index == 7:
                break

            #Use Nav2 collision-checked rotation
            if not self.spin(math.pi / 4, 20):
                raise RuntimeError("Inspection spin rejected")

            if self.monitorTask(25) != "SUCCEEDED":
                raise RuntimeError("Inspection spin failed")

    def inspectionGoal(self):
        #Select a safe viewpoint in already mapped space
        position = self.robotPosition()

        if position is None:
            return None

        grid = self.currentMap

        step = max(
            1, round(0.75 / grid.info.resolution)
        )

        candidates = []

        for row in range(step, grid.info.height, step):
            for col in range(step, grid.info.width, step):

                x, y = self.gridToWorld(row, col)

                distance = math.hypot(
                    x - position[0],
                    y - position[1]
                )

                if distance < 0.60:
                    continue

                if any(
                    math.hypot(x-vx, y-vy) < 0.75
                    for vx, vy in self.visited + self.attempted
                ):
                    continue

                if self.isClear(x, y, radius=0.30):
                    candidates.append((distance, x, y))

        candidates.sort()

        for _, x, y in candidates[:15]:

            goal = self.makePose(x, y)

            self.attempted.append((x, y))

            path = self.getPath(
                self.makePose(*position),
                goal,
                use_start=True
            )

            if path is not None and len(path.poses) >= 2:
                return goal

        return None

    def runMission(self):

        self.waitForNav2()
        self.waitForHardware()

        if os.environ.get("OSCAR_ARM") != "1":
            print("Motors remain disarmed")
            return

        self.deadline = time.monotonic() + 900

        self.arm()

        self.visited.append(self.robotPosition())

        self.inspect()

        for index in range(20):

            if not self.motionReady():
                raise RuntimeError("Mission safety stop")

            position = self.robotPosition()

            #Explore unknown areas first
            goal = self.reachableFrontier(*position)

            #Then inspect additional known-space viewpoints
            if goal is None:
                goal = self.inspectionGoal()

            if goal is None:
                print("No additional reachable viewpoints")
                break

            if not self.motionReady():
                raise RuntimeError("Navigation not ready")

            print(
                f"Navigating to viewpoint {index + 1}",
                flush=True
            )

            if not self.goToPose(goal):
                raise RuntimeError("Navigation goal rejected")

            result = self.monitorTask(45)

            if result != "SUCCEEDED":
                print(
                    f"Viewpoint rejected: {result}",
                    flush=True
                )

                if not self.motionReady():
                    raise RuntimeError("Hardware safety stop")

                print("Selecting another reachable viewpoint", flush=True)
                continue

            self.visited.append((
                goal.pose.position.x,
                goal.pose.position.y
            ))

            #Allow stationary target localization
            self.stationaryInspection(4.0)

            if not self.motionReady():
                raise RuntimeError("Inspection safety stop")

        print("MISSION FINISHED", flush=True)


def main():

    rclpy.init()
    explorer = RoomExplorer()

    try:
        explorer.runMission()

    except KeyboardInterrupt:
        print("Mission interrupted")

    finally:

        if rclpy.ok():

            for _ in range(3):
                explorer.armPub.publish(Bool(data=False))
                explorer.updateMap(0.1)

            try:
                explorer.cancelTask()
            except Exception:
                pass

        explorer.destroyNode()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
