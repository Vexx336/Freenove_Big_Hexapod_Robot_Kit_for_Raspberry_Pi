# -*- coding: utf-8 -*-
import io
import os
import time
import fcntl
import socket
import struct
import sys
from threading import Condition
import threading

# --- opiport path bootstrap (see control.py) --------------------------------
# `hal/` sits next to `server/`; make it importable whether the tree is run
# from a checkout or installed to /opt/hexapod.
_SERVER_DIR = os.path.dirname(os.path.abspath(__file__))
_ROOT_DIR = os.path.dirname(_SERVER_DIR)
if _ROOT_DIR not in sys.path:
    sys.path.insert(0, _ROOT_DIR)

from led import Led
from servo import Servo
from Thread import stop_thread
from buzzer import Buzzer
from control import Control
from adc import ADC
from ultrasonic import Ultrasonic
from command import COMMAND as cmd
from camera import Camera  


def _interface_ip(interface):
    """IPv4 address bound to `interface`, or None.

    SIOCGIFADDR returns 16 bytes: struct sockaddr (2 byte family + 14 bytes addr).
    The address starts at offset 20 in the full 40-byte result of the ioctl.
    """
    if isinstance(interface, str):
        interface = interface.encode('utf-8')
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        return socket.inet_ntoa(fcntl.ioctl(sock.fileno(), 0x8915,
                                            struct.pack('256s', interface[:15]))[20:24])
    finally:
        sock.close()


def detect_primary_interface():
    """Pick the primary non-loopback interface name.

    Prefers the interface carrying the default route, then the stock names
    (wlan0, eth0, end0), then the first usable non-lo interface.
    `ROBOT_IFACE` overrides discovery.
    """
    env = os.environ.get('ROBOT_IFACE')
    if env:
        return env

    # 1. default route (no external command needed)
    try:
        with open('/proc/net/route') as fh:
            next(fh)
            for line in fh:
                fields = line.split()
                if len(fields) >= 4 and fields[1] == '00000000' and fields[3] == '0003':
                    return fields[0]
    except Exception:
        pass

    # 2. well-known names
    try:
        known = set(os.listdir('/sys/class/net'))
    except Exception:
        known = set()
    for name in ('wlan0', 'eth0', 'end0', 'enp0s3', 'wlan1', 'eth1'):
        if name in known:
            return name

    # 3. first non-lo interface
    for name in sorted(known):
        if name != 'lo':
            return name
    return 'wlan0'

class StreamingOutput(io.BufferedIOBase):
    def __init__(self):
        self.frame = None
        self.condition = Condition()

    def write(self, buf):
        with self.condition:
            self.frame = buf
            self.condition.notify_all()

def parse_command_frame(received_data):
    """Split one TCP read into command argument lists (wire protocol identical).

    Mirrors the stock framing exactly: commands are '\n'-separated, a trailing
    fragment without its '\n' is discarded, and each command is '#'-separated.
    Empty commands are dropped. Kept pure so tests/smoke_test.py can exercise
    parsing without sockets.
    """
    command_array = received_data.split('\n')
    if command_array[-1] != "":
        command_array = command_array[:-1]
    parsed = []
    for single_command in command_array:
        command_parts = single_command.split("#")
        if command_parts is None or command_parts[0] == '':
            continue
        parsed.append(command_parts)
    return parsed


class Server:
    def __init__(self):
        # Initialize server state and components
        self.is_tcp_active = False
        self.is_servo_relaxed = False
        self.led_controller = Led()
        self.adc_sensor = ADC()
        self.servo_controller = Servo()
        self.buzzer_controller = Buzzer()
        self.control_system = Control()
        self.ultrasonic_sensor = Ultrasonic()
        self.camera_device = Camera()  
        self.led_thread = None 
        self.ultrasonic_thread = None  
        self.control_system.condition_thread.start()

    def get_interface_ip(self, interface=None):
        """Return the IPv4 address to bind on (autodetected interface).

        Order: explicit `interface` arg -> ROBOT_IFACE -> primary interface
        (wlan0/eth0/end0/...) -> 0.0.0.0 so the server still starts headless.
        """
        candidates = []
        if interface:
            candidates.append(interface)
        candidates.append(detect_primary_interface())
        for name in ('wlan0', 'eth0', 'end0', 'wlan1', 'eth1'):
            if name not in candidates:
                candidates.append(name)
        for name in candidates:
            try:
                ip = _interface_ip(name)
            except OSError:
                continue
            if ip and not ip.startswith('127.'):
                self.interface = name
                return ip
        self.interface = '0.0.0.0'
        print('No usable interface address found; binding to 0.0.0.0')
        return '0.0.0.0'

    def start_server(self):
        # Start the video and command servers
        host_ip = self.get_interface_ip()
        self.video_socket = socket.socket()
        self.video_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
        self.video_socket.bind((host_ip, 8002))
        self.video_socket.listen(1)
        self.command_socket = socket.socket()
        self.command_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
        self.command_socket.bind((host_ip, 5002))
        self.command_socket.listen(1)
        print('Server address: ' + host_ip + ' (interface ' +
              getattr(self, 'interface', 'unknown') + ', video :8002, command :5002)')

    def stop_server(self):
        # Stop the video and command servers
        try:
            self.video_connection.close()
            self.command_connection.close()
        except:
            print('\n' + "No client connection")

    def reset_server(self):
        # Reset the server by stopping and then starting it again
        self.stop_server()
        self.start_server()
        self.video_thread = threading.Thread(target=self.transmit_video)
        self.command_thread = threading.Thread(target=self.receive_commands)
        self.video_thread.start()
        self.command_thread.start()

    def send_data(self, connection, data):
        # Send data over the specified connection
        try:
            connection.send(data.encode('utf-8'))
            # print("send",data)
        except Exception as e:
            print(e)

    def transmit_video(self):
        # Transmit video frames to the connected client
        try:
            self.video_connection, self.video_client_address = self.video_socket.accept()
            self.video_connection = self.video_connection.makefile('wb')
        except:
            pass
        self.video_socket.close()
        print("Video socket connected ... ")

        self.camera_device.start_stream()
        while True:
            try:
                frame = self.camera_device.get_frame() 
                frame_length = len(frame)
                # print("output .length:",lenFrame)
                length_binary = struct.pack('<I', frame_length)
                self.video_connection.write(length_binary)
                self.video_connection.write(frame)
            except Exception as e:
                self.camera_device.stop_stream()
                print("End transmit ... ")
                break

    def receive_commands(self):
        # Receive and process commands from the connected client
        try:
            self.command_connection, self.command_client_address = self.command_socket.accept()
            print("Client connection successful !")
        except:
            print("Client connect failed")
        self.command_socket.close()

        while True:
            try:
                received_data = self.command_connection.recv(1024).decode('utf-8')
            except:
                if self.is_tcp_active:
                    self.reset_server()
                    break
                else:
                    break
            if received_data == "" and self.is_tcp_active:
                self.reset_server()
                break
            else:
                command_array = parse_command_frame(received_data)
                print(command_array)
            for command_parts in command_array:
                if cmd.CMD_BUZZER in command_parts:
                    self.buzzer_controller.set_state(command_parts[1] == "1")
                elif cmd.CMD_POWER in command_parts:
                    try:
                        battery_voltage = self.adc_sensor.read_battery_voltage()
                        response_command = cmd.CMD_POWER + "#" + str(battery_voltage[0]) + "#" + str(battery_voltage[1]) + "\n"
                        # print(command)
                        self.send_data(self.command_connection, response_command)
                        if battery_voltage[0] < 5.5 or battery_voltage[1] < 6:
                            for _ in range(3):
                                self.buzzer_controller.set_state(True)
                                time.sleep(0.15)
                                self.buzzer_controller.set_state(False)
                                time.sleep(0.1)
                    except:
                        pass
                elif cmd.CMD_LED in command_parts:
                    try:
                        if self.led_thread is not None:
                            stop_thread(self.led_thread)
                    except:
                        pass
                    self.led_thread = threading.Thread(target=self.led_controller.process_light_command, args=(command_parts,))
                    self.led_thread.start()

                elif cmd.CMD_LED_MOD in command_parts:
                    try:
                        if self.led_thread is not None:
                            stop_thread(self.led_thread)
                    except:
                        pass
                    self.led_thread = threading.Thread(target=self.led_controller.process_light_command, args=(command_parts,))
                    self.led_thread.start()
                elif cmd.CMD_SONIC in command_parts:
                    response_command = cmd.CMD_SONIC + "#" + str(self.ultrasonic_sensor.get_distance()) + "\n"
                    self.send_data(self.command_connection, response_command)
                elif cmd.CMD_HEAD in command_parts:
                    if len(command_parts) == 3:
                        self.servo_controller.set_servo_angle(int(command_parts[1]), int(command_parts[2]))
                elif cmd.CMD_CAMERA in command_parts:
                    if len(command_parts) == 3:
                        x = self.control_system.restrict_value(int(command_parts[1]), 50, 180)
                        y = self.control_system.restrict_value(int(command_parts[2]), 0, 180)
                        self.servo_controller.set_servo_angle(0, x)
                        self.servo_controller.set_servo_angle(1, y)
                elif cmd.CMD_RELAX in command_parts:
                    if self.is_servo_relaxed == False:
                        self.control_system.relax(True)
                        self.is_servo_relaxed = True
                        print("relax")
                    else:
                        self.control_system.relax(False)
                        self.is_servo_relaxed = False
                        print("unrelax")
                elif cmd.CMD_SERVOPOWER in command_parts:
                    if command_parts[1] == "0":
                        self.control_system.servo_power_disable.on()
                    else:
                        self.control_system.servo_power_disable.off()

                else:
                    self.control_system.command_queue = command_parts
                    self.control_system.timeout = time.time()
        try:
            if self.led_thread is not None:
                stop_thread(self.led_thread)
        except:
            pass
        try:
            if self.ultrasonic_thread is not None:
                stop_thread(self.ultrasonic_thread)
        except:
            pass
        print("close_recv")

if __name__ == '__main__':
    pass