import math
import time
import serial

PORT = "/tmp/oscar_uart/pico"
COUNTS_PER_REV = 2464
WHEEL_DIAMETER = 0.080
TRACK_WIDTH = 0.40  #Provisional until physical calibration
COMMAND_TIMEOUT = 0.30

countsPerMeter = COUNTS_PER_REV / (math.pi * WHEEL_DIAMETER)

leftCount = 0.0
rightCount = 0.0
vx = 0.0
wz = 0.0
armed = False

lastCommand = time.monotonic()
lastUpdate = lastCommand
lastTelemetry = 0.0
lastHello = 0.0
buffer = b""

with serial.Serial(PORT, 115200, timeout=0.02) as port:
    print("Command-responsive virtual Pico ready", flush=True)

    while True:
        now = time.monotonic()
        dt = min(now - lastUpdate, 0.1)
        lastUpdate = now

        #Stop movement when commands become stale
        if now - lastCommand > COMMAND_TIMEOUT:
            vx = 0.0
            wz = 0.0

        #Calculate rear-wheel movement
        if armed:
            leftSpeed = vx - wz * TRACK_WIDTH / 2.0
            rightSpeed = vx + wz * TRACK_WIDTH / 2.0

            leftCount += leftSpeed * dt * countsPerMeter
            rightCount += rightSpeed * dt * countsPerMeter

        #Receive UART commands
        buffer += port.read(256)

        while b"\n" in buffer:
            line, buffer = buffer.split(b"\n", 1)
            command = line.decode(errors="replace").strip()
            parts = command.split()

            if not parts:
                continue

            if parts[0] == "ARM":
                armed = True
                print("PI SENT: ARM", flush=True)

            elif parts[0] in ("STOP", "DISARM"):
                armed = False
                vx = 0.0
                wz = 0.0

            elif parts[0] == "VEL" and len(parts) == 4:
                try:
                    requestedVx = float(parts[1])
                    requestedVy = float(parts[2])
                    requestedWz = float(parts[3])
                except ValueError:
                    continue

                if armed:
                    vx = requestedVx
                    wz = requestedWz
                    lastCommand = time.monotonic()

        #Transmit firmware heartbeat
        if now - lastHello >= 0.5:
            port.write(b"HELLO OSCAR_V1\n")
            lastHello = now

        #Transmit encoder readings
        if now - lastTelemetry >= 0.1:
            port.write(
                f"ENC {round(leftCount)} {round(rightCount)}\n".encode()
            )
            lastTelemetry = now
