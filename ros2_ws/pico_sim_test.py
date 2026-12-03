
import os
import pty
import tty
import time
import math
import select
import serial
import threading
from unittest.mock import patch

import rclpy
from geometry_msgs.msg import Twist
from rover_navigation.cmd_vel_uart import CmdVelUartBridge


#Create a virtual serial connection
masterFd, slaveFd = pty.openpty()
tty.setraw(slaveFd)
serialPath = os.ttyname(slaveFd)

commands = []
picoState = {
    'armed': False,
    'lastCommand': 0.0
}
stopEvent = threading.Event()


#Simulate the Pico's command receiver
def picoSimulator():
    buffer = bytearray()

    while not stopEvent.is_set():
        #Simulate the Pico's 300 ms watchdog
        if picoState['armed']:
            elapsed = time.monotonic() - picoState['lastCommand']

            if elapsed > 0.3:
                picoState['armed'] = False
                print('PICO: Watchdog STOP')

        ready, _, _ = select.select([masterFd], [], [], 0.02)

        if not ready:
            continue

        data = os.read(masterFd, 1024)
        buffer.extend(data)

        while b'\n' in buffer:
            position = buffer.index(10)
            command = bytes(buffer[:position]).decode('ascii').strip()
            del buffer[:position + 1]

            commands.append(command)
            print('PICO RECEIVED:', command)

            if command == 'ARM':
                picoState['armed'] = True
                picoState['lastCommand'] = time.monotonic()
                print('PICO: Armed')

            elif command in ('STOP', 'DISARM'):
                picoState['armed'] = False
                print('PICO: Stopped')

            elif command.startswith('VEL '):
                parts = command.split()

                try:
                    if len(parts) != 4:
                        raise ValueError('Invalid command length')

                    vx, vy, wz = map(float, parts[1:])

                    if not all(math.isfinite(v) for v in (vx, vy, wz)):
                        raise ValueError('Invalid velocity')

                    if abs(vx) > 0.25 or abs(vy) > 0.25 or abs(wz) > 0.70:
                        raise ValueError('Velocity limit exceeded')

                    if not picoState['armed']:
                        raise ValueError('Controller disarmed')

                    picoState['lastCommand'] = time.monotonic()
                    print('PICO: Velocity accepted')

                except ValueError as error:
                    picoState['armed'] = False
                    print('PICO: Rejected -', error)

            else:
                picoState['armed'] = False
                print('PICO: Unknown command')

            #Echo for compatibility with our test bridge
            os.write(masterFd, (command + '\n').encode('ascii'))


#Redirect virtual loopback to our simulated Pico
def openSimulatedSerial(port, **settings):
    if port != 'loop://':
        raise RuntimeError('Only virtual testing is permitted')

    return serial.Serial(serialPath, **settings)


def main():
    thread = threading.Thread(target=picoSimulator, daemon=True)
    thread.start()

    node = None
    rclpy.init()

    try:
        with patch('serial.serial_for_url', side_effect=openSimulatedSerial):
            node = CmdVelUartBridge()

            publisher = node.create_publisher(Twist, '/cmd_vel', 10)

            #Allow ROS 2 discovery
            time.sleep(0.3)

            #Send one movement request
            message = Twist()
            message.linear.x = 0.1
            message.angular.z = 0.2

            publisher.publish(message)
            print('\nROS 2: Movement command published\n')

            #Process movement and timeout
            startTime = time.monotonic()

            while time.monotonic() - startTime < 1.2:
                rclpy.spin_once(node, timeout_sec=0.05)

            #Check the complete command sequence
            passed = (
                'ARM' in commands
                and any(cmd.startswith('VEL ') for cmd in commands)
                and 'STOP' in commands
                and not picoState['armed']
            )

            print('\nTEST RESULT:', 'PASS' if passed else 'FAIL')
            print('Commands received:', len(commands))
            print('Pico armed:', picoState['armed'])

    finally:
        if node is not None:
            node.stopMotors()
            node.serialPort.close()
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

        stopEvent.set()
        thread.join(timeout=1.0)
        os.close(masterFd)
        os.close(slaveFd)


if __name__ == '__main__':
    main()
