from pathlib import Path
from datetime import datetime
from zipfile import ZipFile, ZIP_DEFLATED
import os
import subprocess
import hashlib

root = Path.cwd().resolve()

if not (root / "oscar_preflight").is_dir():
    raise SystemExit("ERROR: Wrong project directory.")

stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
output = root.parent / f"OSCAR_integration_snapshot_{stamp}.zip"

checks = [
    ("nodes", ["ros2", "node", "list"]),
    ("topics", ["ros2", "topic", "list", "-t"]),
    ("actions", ["ros2", "action", "list", "-t"]),
    ("pico_status", [
        "ros2", "topic", "echo", "/pico/status",
        "std_msgs/msg/String", "--once"
    ]),
    ("odometry", [
        "ros2", "topic", "echo", "/odom",
        "nav_msgs/msg/Odometry",
        "--field", "pose.pose.position", "--once"
    ]),
    ("bridge_parameters", [
        "ros2", "param", "dump", "/oscar_serial_bridge"
    ]),
    ("odometry_parameters", [
        "ros2", "param", "dump", "/oscar_rear_odometry"
    ]),
    ("cmd_vel", [
        "ros2", "topic", "info", "/cmd_vel", "-v"
    ]),
    ("cmd_vel_nav", [
        "ros2", "topic", "info", "/cmd_vel_nav", "-v"
    ]),
    ("cmd_vel_smoothed", [
        "ros2", "topic", "info", "/cmd_vel_smoothed", "-v"
    ]),
    ("scan", [
        "ros2", "topic", "info", "/scan", "-v"
    ]),
    ("map", [
        "ros2", "topic", "info", "/map", "-v"
    ]),
    ("telemetry", [
        "ros2", "topic", "info", "/pico/telemetry_raw", "-v"
    ]),
    ("planner", [
        "ros2", "lifecycle", "get", "/planner_server"
    ]),
    ("controller", [
        "ros2", "lifecycle", "get", "/controller_server"
    ]),
    ("navigator", [
        "ros2", "lifecycle", "get", "/bt_navigator"
    ]),
    ("smoother_parameters", [
        "ros2", "param", "dump", "/velocity_smoother"
    ]),
    ("collision_parameters", [
        "ros2", "param", "dump", "/collision_monitor"
    ])
]

skipDirs = {
    ".git", ".venv", "venv", "__pycache__", ".pytest_cache",
    "build", "install", "log", "logs", "datasets",
    "images", "labels", "training_runs", "evaluation_runs",
    "model_comparison", "node_modules", "weights",
    "models", "checkpoints"
}

sourceExts = {
    ".py", ".c", ".h", ".cpp", ".hpp", ".pio",
    ".sh", ".yaml", ".yml", ".xml", ".json",
    ".md", ".txt", ".cfg", ".ini", ".toml", ".cmake"
}

sourceNames = {
    "CMakeLists.txt", "Makefile", "Dockerfile",
    "setup.py", "setup.cfg", "requirements.txt", "package.xml"
}

with ZipFile(output, "w", ZIP_DEFLATED) as archive:

    archive.writestr(
        "README_FIRST.txt",
        "OSCAR SOFTWARE INTEGRATION SNAPSHOT\n\n"
        "Contains WSL source files and ROS runtime diagnostics.\n"
        "Physical hardware operation is NOT validated by this archive.\n"
        "Simulation uses provisional motion parameters and sensors.\n"
        "Review before distributing outside the project team.\n"
    )

    archive.writestr(
        "diagnostics/environment.txt",
        f"ROS_DISTRO={os.environ.get('ROS_DISTRO', 'unknown')}\n"
        f"PROJECT={root}\n"
    )

    print("=== COLLECTING ROS INFORMATION ===", flush=True)

    for name, command in checks:
        try:
            result = subprocess.run(
                command,
                capture_output=True,
                text=True,
                errors="replace",
                timeout=8,
                check=False
            )

            report = (
                f"COMMAND: {' '.join(command)}\n"
                f"EXIT CODE: {result.returncode}\n\n"
                f"STDOUT:\n{result.stdout[:30000]}\n"
                f"STDERR:\n{result.stderr[:10000]}\n"
            )

        except subprocess.TimeoutExpired:
            report = f"{name}: timed out after 8 seconds\n"

        except OSError as error:
            report = f"{name}: {error}\n"

        archive.writestr(f"diagnostics/{name}.txt", report)
        print(f"Captured: {name}", flush=True)

    print("=== COLLECTING SOURCE FILES ===", flush=True)

    roots = [(root, "prototype")]

    groupRoot = Path.home() / "projects" / "OSCAR" / "ros2_ws" / "src"

    if groupRoot.is_dir():
        roots.append((groupRoot, "group_ros2_sources"))

    fileCount = 0

    for base, label in roots:
        for folder, dirs, files in os.walk(base):
            dirs[:] = [
                name for name in dirs
                if name not in skipDirs and not name.startswith(".")
            ]

            for name in files:
                path = Path(folder) / name

                if path.suffix.lower() not in sourceExts:
                    if name not in sourceNames:
                        continue

                try:
                    if not path.is_file():
                        continue

                    if path.stat().st_size > 2000000:
                        continue

                    relative = path.relative_to(base)
                    destination = f"sources/{label}/{relative.as_posix()}"

                    archive.write(path, destination)
                    fileCount += 1

                except OSError:
                    continue

    print("=== COLLECTING AVAILABLE LOGS ===", flush=True)

    logNames = [
        "oscar_socat.log",
        "oscar_virtual_tf.log",
        "oscar_virtual_environment.log"
    ]

    for name in logNames:
        path = Path("/tmp") / name

        if path.is_file():
            try:
                with path.open("rb") as stream:
                    stream.seek(max(0, path.stat().st_size - 25000))
                    archive.writestr(f"logs/{name}", stream.read())
            except OSError:
                pass

print()
print("=== COLLECTION COMPLETE ===")
print("Source files collected:", fileCount)
print("ARCHIVE:", output)
print("SHA256:", hashlib.sha256(output.read_bytes()).hexdigest())
print("Upload the ZIP to ChatGPT.")
