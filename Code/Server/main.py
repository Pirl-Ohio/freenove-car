import sys
import argparse
import os
import struct
import time
import signal
import math
from PyQt5.QtWidgets import QMainWindow, QApplication
from PyQt5.QtCore import QTimer
from server_ui import Ui_server_ui
from server import Server
import threading
import multiprocessing
from message import Message_Parse
from command import Command
from led import Led
from camera import Camera
from car import Car
from buzzer import Buzzer
from Thread import stop_thread
from threading import Thread

SERVER_DIR = os.path.dirname(os.path.abspath(__file__))
# pi-tv-hub: low power / switching off. pad_drive.py sends CMD_LOWPOWER#1/0 and CMD_SHUTDOWN after its idle times;
# as a fallback the server switches the car off by itself when no client at all has been connected for "off_min".
POWER_FILE = os.environ.get("FREENOVE_POWER_FILE", "/home/pitvhub/.config/freenove/power.json")
GOVERNOR = "/sys/devices/system/cpu/cpufreq/policy0/scaling_governor"
SERVO_CHANNELS = (8, 9)     # the head's pan / tilt servos on the PCA9685


def power_settings():
    try:
        import json
        with open(POWER_FILE) as f:
            d = json.load(f)
        return {"low_min": float(d.get("low_min", 5)), "off_min": float(d.get("off_min", 60))}
    except (OSError, ValueError, TypeError):
        return {"low_min": 5.0, "off_min": 60.0}


# pi-tv-hub: adaptive video (threading_video_send)
VIDEO_LADDER = [(1920, 1080), (1280, 720), (960, 540), (640, 360)]
VIDEO_SKIP_FRAMES = 1.2     # more than about a frame still queued: skip this one (latency over smoothness)
VIDEO_DOWN_S = 1.5          # falling behind this long: one size down
VIDEO_UP_S = 15.0           # a clear queue this long: one size up


def code_mtimes():
    """pi-tv-hub: the server's own .py files' modification times (see check_update)."""
    out = {}
    for name in os.listdir(SERVER_DIR):
        if name.endswith(".py"):
            try:
                out[name] = os.path.getmtime(os.path.join(SERVER_DIR, name))
            except OSError:
                pass
    return out


def stream_size():
    """The video stream's size: FREENOVE_STREAM_SIZE=WxH (e.g. 1280x720) in the service, else Freenove's 400x300."""
    try:
        w, h = (int(v) for v in os.environ.get("FREENOVE_STREAM_SIZE", "400x300").lower().split("x"))
        return (w, h)
    except ValueError:
        return (400, 300)

class mywindow(QMainWindow, Ui_server_ui):
    def __init__(self):
        self.app = QApplication(sys.argv)
        super(mywindow, self).__init__()
        self.setupUi(self)
        self.ui_button_state = True
        self.config_task()
        self.Button_Server.clicked.connect(self.on_pushButton_handle)
        if self.ui_button_state:
            self.on_pushButton_handle()
        self.app.lastWindowClosed.connect(self.close_application)
        signal.signal(signal.SIGINT, self.signal_handler)

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.check_signals)
        self.timer.start(100)
        self.time_record = time.time()

    def config_task(self):
        self.tcp_server = Server()
        self.command = Command()
        self.led = Led()
        self.car = Car()
        self.buzzer = Buzzer()
        self.camera = Camera(stream_size=stream_size())
        self.queue_cmd = multiprocessing.Queue()
        self.cmd_parse = Message_Parse()
        self.queue_led = multiprocessing.Queue()
        self.led_parse = Message_Parse()

        self.cmd_thread = None
        self.video_thread = None
        self.car_thread = None
        self.led_process = None
        self.action_process = None
        self.cmd_thread_is_running = False
        self.video_thread_is_running = False
        self.car_thread_is_running = False
        self.led_process_is_running = False
        self.action_process_is_running = False
        self.car_mode = 1
        self.rotation_flag = False
        # Safety (pi-tv-hub): stop the motors when the command client goes away, and, for a client that asks with
        # CMD_WATCHDOG#<ms>, when no drive command has arrived for that long (it sends them continuously).
        self.watchdog_s = 0.0
        self.last_drive = 0.0
        self.driving = False
        self.client_was_connected = False
        self.low_power = False
        self.no_client_since = time.time()
        self.next_power_check = 0.0
        self.code_at_start = code_mtimes()
        self.next_code_check = time.time() + 10
        self.send_sonic_data_time = time.time()
        self.send_light_data_time = time.time()
        self.send_line_data_time = time.time()
        self.led_mode = 0

    def stop_car(self):
        self.led.colorBlink(0)
        self.camera.stop_stream()
        self.camera.close()
        self.car.close()

    def on_pushButton_handle(self):
        if self.label.text() == "Server Off":
            self.label.setText("Server On")
            self.Button_Server.setText("Off")
            self.tcp_server.start_tcp_servers()
            self.set_threading_cmd_receive(True)
            self.set_threading_video_send(True)
            self.set_threading_car_task(True)
            self.set_process_led_running(True)
        elif self.label.text() == 'Server On':
            self.label.setText("Server Off")
            self.Button_Server.setText("On")
            self.tcp_server.stop_tcp_servers()
            self.set_threading_cmd_receive(False)
            self.set_threading_video_send(False)
            self.set_threading_car_task(False)
            self.set_process_led_running(False)
            self.tcp_server = Server()

    def send_sonic_data(self):
        if time.time() - self.send_sonic_data_time > 0.5:
            self.send_sonic_data_time = time.time()
            if self.tcp_server.get_command_server_busy() == False:
                distance = self.car.sonic.get_distance()
                if distance is None:
                    distance = -1          # pi-tv-hub: no fresh reading (the sensor isn't answering)
                cmd = self.command.CMD_MODE + "#3#{:.2f}".format(distance) + "\n"
                self.tcp_server.send_data_to_command_client(cmd)
                #print(cmd)

    def send_light_data(self):
        if time.time() - self.send_light_data_time > 0.3:
            self.send_light_data_time = time.time()
            if self.tcp_server.get_command_server_busy() == False:
                adc_light_1 = self.car.adc.read_adc(0)
                adc_light_2 = self.car.adc.read_adc(1)
                cmd = self.command.CMD_MODE + "#2#{:.2f}#{:.2f}".format(adc_light_1, adc_light_2) + "\n" 
                self.tcp_server.send_data_to_command_client(cmd)
                #print(cmd)
    def send_line_data(self):
        if time.time() - self.send_line_data_time > 0.3:
            self.send_line_data_time = time.time()
            if self.tcp_server.get_command_server_busy() == False:
                ir_value_1 = self.car.infrared.read_one_infrared(1)
                ir_value_2 = self.car.infrared.read_one_infrared(2)
                ir_value_3 = self.car.infrared.read_one_infrared(3)
                cmd = self.command.CMD_MODE + "#4#{:.2f}#{:.2f}#{:.2f}".format(ir_value_1, ir_value_2, ir_value_3) + "\n"
                self.tcp_server.send_data_to_command_client(cmd)
                #print(cmd)
    def send_power_data(self):
        if self.tcp_server.get_command_server_busy() == False:
            power = self.car.adc.read_adc(2) * (3 if self.car.adc.pcb_version == 1 else 2)
            cmd = self.command.CMD_POWER + "#" + str(power) + "\n"
            self.tcp_server.send_data_to_command_client(cmd)
            #print(cmd)

    def set_threading_cmd_receive(self, state, close_time=0.3):
        if self.cmd_thread is None:
            buf_state = False
        else:
            buf_state = self.cmd_thread.is_alive()
        if state != buf_state:
            if state:
                self.cmd_thread_is_running = True
                self.cmd_thread = threading.Thread(target=self.threading_cmd_receive)
                self.cmd_thread.start()
            else:
                self.cmd_thread_is_running = False
                if self.cmd_thread is not None:
                    self.cmd_thread.join(close_time)
                    self.cmd_thread = None

    def safe_stop(self, why):
        if self.driving:
            print("Safety stop: " + why)
        self.driving = False
        try:
            self.car.motor.set_motor_model(0, 0, 0, 0)
        except Exception as e:
            print(e)

    def check_update(self):
        """pi-tv-hub: when the server's code changes on disk and nobody is connected, exit so systemd restarts it
        with the new code (Restart=on-failure; the whole service, LED process included, is stopped and started)."""
        if time.time() < self.next_code_check:
            return
        self.next_code_check = time.time() + 5
        if self.tcp_server.is_command_server_connected() or self.tcp_server.is_video_server_connected():
            return
        if code_mtimes() != self.code_at_start:
            print("New server code on disk and no clients: exiting so systemd restarts it")
            try:
                self.car.motor.set_motor_model(0, 0, 0, 0)
            except Exception:
                pass
            os._exit(75)

    def set_low_power(self, on):
        """pi-tv-hub: low power: motors off, head centred then its servos released, the CPU's power-saving speed
        setting, and the video at 360p, 2 frames a second (threading_video_send). Off: back to normal."""
        if on == self.low_power:
            return
        self.low_power = on
        print("Low power:", "on" if on else "off")
        try:
            self.car.motor.set_motor_model(0, 0, 0, 0)
            if on:
                self.car.servo.set_servo_pwm('0', 90)
                self.car.servo.set_servo_pwm('1', 90)
                time.sleep(0.4)
                for ch in SERVO_CHANNELS:
                    self.car.servo.pwm_servo.set_pwm(ch, 0, 0)      # no pulses: the servos stop holding
        except Exception as e:
            print(f"Low power: {e}")
        try:
            with open(GOVERNOR, "w") as f:
                f.write("powersave" if on else "ondemand")
        except OSError as e:
            print(f"Low power (CPU): {e}")

    def shut_down(self, why):
        print("Switching off:", why)
        try:
            self.car.motor.set_motor_model(0, 0, 0, 0)
        except Exception:
            pass
        os.system("systemctl poweroff")

    def check_idle_off(self):
        """pi-tv-hub: nobody connected (no pad, no viewer) for the whole off time: switch off."""
        now = time.time()
        if self.tcp_server.is_command_server_connected() or self.tcp_server.is_video_server_connected():
            self.no_client_since = now
            return
        if now < self.next_power_check:
            return
        self.next_power_check = now + 30
        off_min = power_settings()["off_min"]
        if off_min > 0 and now - self.no_client_since > off_min * 60:
            self.shut_down("no pad or viewer for %d min" % off_min)

    def check_safety(self):
        connected = self.tcp_server.is_command_server_connected()
        if self.client_was_connected and not connected:
            self.safe_stop("command client disconnected")
            self.watchdog_s = 0.0
        self.client_was_connected = connected
        if self.driving and self.watchdog_s and time.time() - self.last_drive > self.watchdog_s:
            self.safe_stop("no drive command for {:.0f} ms".format(self.watchdog_s * 1000))

    def threading_safety(self):
        """pi-tv-hub: the watchdog and the update check on their own thread, so a command that blocks (a sensor
        read, a slow send) can never stop the car from being stopped."""
        while self.cmd_thread_is_running:
            try:
                self.check_safety()
                self.check_update()
                self.check_idle_off()
            except Exception as e:
                print(f"Safety check: {e}")
            time.sleep(0.02)

    def threading_cmd_receive(self):
        threading.Thread(target=self.threading_safety, daemon=True).start()
        while self.cmd_thread_is_running:
            cmd_queue = self.tcp_server.read_data_from_command_server()
            if cmd_queue.qsize() > 0:
                client_address, all_message = cmd_queue.get()
                main_message = all_message.strip()
                if "\n" in main_message:
                    for msg in main_message.split("\n"):
                        self.queue_cmd.put(msg)
                else:
                    self.queue_cmd.put(main_message)
            while not self.queue_cmd.empty():
                msg = self.queue_cmd.get()
                self.cmd_parse.clear_parameters()
                self.cmd_parse.parse(msg)
                print("{}".format(self.cmd_parse.input_string))
                if self.cmd_parse.command_string == "CMD_LOWPOWER":
                    self.set_low_power(bool(self.cmd_parse.int_parameter and self.cmd_parse.int_parameter[0]))
                    continue
                if self.cmd_parse.command_string == "CMD_SHUTDOWN":
                    self.shut_down("asked by the pad driver (idle)")
                    continue
                if self.cmd_parse.command_string == "CMD_WATCHDOG":
                    ms = self.cmd_parse.int_parameter[0] if self.cmd_parse.int_parameter else 0
                    self.watchdog_s = max(0, min(ms, 5000)) / 1000.0
                    print("Watchdog: {} ms".format(ms))
                    continue
                if self.cmd_parse.command_string in (self.command.CMD_MOTOR, self.command.CMD_M_MOTOR,
                                                     self.command.CMD_CAR_ROTATE):
                    self.last_drive = time.time()
                    self.driving = any(p != 0 for p in self.cmd_parse.int_parameter[:4])
                if self.cmd_parse.command_string == self.command.CMD_LED:
                    self.queue_led.put(msg)
                elif self.cmd_parse.command_string == self.command.CMD_LED_MOD:
                    self.queue_led.put(msg)
                else:
                    if self.cmd_parse.command_string == self.command.CMD_SONIC:
                        self.send_sonic_data()
                    elif self.cmd_parse.command_string == self.command.CMD_LIGHT:
                        self.send_light_data()
                    elif self.cmd_parse.command_string == self.command.CMD_LINE:
                        self.send_line_data()
                    elif self.cmd_parse.command_string == self.command.CMD_POWER:
                        self.send_power_data()
                    elif self.cmd_parse.command_string == self.command.CMD_BUZZER:
                        self.buzzer.set_state(self.cmd_parse.int_parameter[0])
                    elif self.cmd_parse.command_string == self.command.CMD_SERVO:
                        try:
                            print(len(self.cmd_parse.int_parameter))
                            data1 = str(self.cmd_parse.int_parameter[0])
                            data2 = int(self.cmd_parse.int_parameter[1])
                            print(data1, data2)
                            if data1 == None or data2 == None:
                                continue
                            self.car.servo.set_servo_pwm(data1, data2)
                        except Exception as e:
                            print(e)
                    elif self.cmd_parse.command_string == self.command.CMD_MOTOR:
                        self.car_mode = 1
                        try:
                            duty = [int(self.cmd_parse.int_parameter[i]) for i in range(4)]
                            if duty[0] == None or duty[1]== None or duty[2] == None or duty[3] == None:
                                continue
                            scale_factor = 0.8
                            scaled_duty = [int(round(d * scale_factor)) for d in duty]
                            self.car.motor.set_motor_model(scaled_duty[0], scaled_duty[1], scaled_duty[2], scaled_duty[3])
                        except:
                            pass
                    elif self.cmd_parse.command_string == self.command.CMD_M_MOTOR:
                        self.car_mode = 1
                        duty = [int(self.cmd_parse.int_parameter[i]) for i in range(4)]
                        LX = -int((duty[1] * math.sin(math.radians(duty[0]))))
                        LY = int(duty[1] * math.cos(math.radians(duty[0])))
                        RX = int(duty[3] * math.sin(math.radians(duty[2])))
                        RY = int(duty[3] * math.cos(math.radians(duty[2])))
                        FR = LY - LX + RX
                        FL = LY + LX - RX
                        BL = LY - LX - RX
                        BR = LY + LX + RX
                        if duty[0] == None or duty[1]== None or duty[2] == None or duty[3] == None:
                            continue
                        self.car.motor.set_motor_model(FL, BL, FR, BR)
                    elif self.cmd_parse.command_string == self.command.CMD_CAR_ROTATE:
                        try:
                            self.car_mode = 1
                            duty = [int(self.cmd_parse.int_parameter[i]) for i in range(4)]
                            if duty[3] == 0:
                                try:
                                    stop_thread(Rotate_Mode)
                                    self.rotation_flag = False
                                except:
                                    pass
                                LX = -int((duty[1] * math.sin(math.radians(duty[0]))))
                                LY = int(duty[1] * math.cos(math.radians(duty[0])))
                                RX = int(duty[3] * math.sin(math.radians(duty[2])))
                                RY = int(duty[3] * math.cos(math.radians(duty[2])))
                                FR = LY - LX + RX
                                FL = LY + LX - RX
                                BL = LY - LX - RX
                                BR = LY + LX + RX
                                if duty[0] == None or duty[1]== None or duty[2] == None:
                                    continue
                                self.car.motor.set_motor_model(FL, BL, FR, BR)
                            elif self.rotation_flag == False:
                                try:
                                    stop_thread(self.Rotate_Mode)
                                except:
                                    pass
                                self.rotation_flag = True
                                Rotate_Mode = Thread(target=self.car.mode_rotate, args=(duty[2],))
                                Rotate_Mode.start()
                        except Exception as e:
                            print(e)
                    elif self.cmd_parse.command_string == self.command.CMD_MODE:
                        if self.cmd_parse.int_parameter[0] == 0:
                            self.car_mode = 1
                            self.car.motor.set_motor_model(0, 0, 0, 0)
                            print("Car Mode: Manual Car")
                        elif self.cmd_parse.int_parameter[0] == 1:
                            self.car_mode = 2
                            print("Car Mode: Light Car")
                        elif self.cmd_parse.int_parameter[0] == 2:
                            self.car_mode = 3
                            print("Car Mode: Infrared Car")
                        elif self.cmd_parse.int_parameter[0] == 3:
                            self.car_mode = 4
                            print("Car Mode: Ultrasonic Car")
                    
            if self.queue_cmd.empty():
                time.sleep(0.001)

    def set_threading_car_task(self, state, close_time=0.3):
        if self.car_thread is None:
            buf_state = False
        else:
            buf_state = self.car_thread.is_alive()
        if state != buf_state:
            if state:
                self.car_thread_is_running = True
                self.car_thread = threading.Thread(target=self.threading_car_task)
                self.car_thread.start()
            else:
                self.car_thread_is_running = False
                if self.car_thread is not None:
                    self.car_thread.join(close_time)
                    self.car_thread = None

    def threading_car_task(self):
        while self.car_thread_is_running:
            if self.car_mode == 1:
                pass
            elif self.car_mode == 2:
                self.car.mode_light()
                self.send_light_data()
            elif self.car_mode == 3:
                self.car.mode_infrared()
            elif self.car_mode == 4:
                self.car.mode_ultrasonic()
                self.send_sonic_data()
            time.sleep(0.01)


    def set_threading_video_send(self, state, close_time=0.3):
        if self.video_thread is None:
            buf_state = False
        else:
            buf_state = self.video_thread.is_alive()
        if state != buf_state:
            if state:
                self.video_thread_is_running = True
                self.video_thread = threading.Thread(target=self.threading_video_send)
                self.video_thread.start()
            else:
                self.video_thread_is_running = False
                if self.video_thread is not None:
                    self.video_thread.join(close_time)
                    self.video_thread = None

    def threading_video_send(self):
        """pi-tv-hub: adaptive. When frames pile up in the send queue (the Wi-Fi can't keep up) it steps the size down
        (1080p -> 720p -> 540p -> 360p) and skips frames rather than fall behind; after VIDEO_UP_S of a clear queue it
        steps back up."""
        while self.video_thread_is_running:
            if self.tcp_server.is_video_server_connected():
                top = self.camera.top_size()
                ladder = [top] + [sz for sz in VIDEO_LADDER if sz[0] < top[0]]
                level, bad_since, good_since = 0, None, time.time()
                lp_was, last_sent = False, 0.0
                self.camera.start_stream(size=ladder[0])
                while self.tcp_server.is_video_server_connected():
                    if self.low_power and level != len(ladder) - 1:     # low power: smallest size
                        level = len(ladder) - 1
                        self.camera.stop_stream()
                        self.camera.start_stream(size=ladder[level])
                    elif not self.low_power and lp_was:                 # awake: back to the top size
                        level = 0
                        self.camera.stop_stream()
                        self.camera.start_stream(size=ladder[level])
                    lp_was = self.low_power
                    frame = self.camera.get_frame()
                    if self.low_power and time.time() - last_sent < 0.5:
                        continue                                        # low power: 2 frames a second
                    lenFrame = len(frame)
                    backlog = self.tcp_server.video_backlog()
                    now, queued = time.time(), backlog / max(lenFrame, 1)
                    skip = queued > VIDEO_SKIP_FRAMES       # still sending the last one: drop this frame
                    if skip:                               # skipping = the link is behind
                        bad_since, good_since = bad_since or now, None
                    elif queued < 0.5:
                        good_since = good_since or now
                        if bad_since and now - bad_since > 0.5:
                            bad_since = None               # caught up again
                    if not skip:
                        lengthBin = struct.pack('<I', lenFrame)
                        try:
                            self.tcp_server.send_data_to_video_client(lengthBin)
                            self.tcp_server.send_data_to_video_client(frame)
                            last_sent = time.time()
                        except:
                            break
                    step = 0
                    if self.low_power:
                        bad_since = good_since = None
                    if bad_since and now - bad_since > VIDEO_DOWN_S and level < len(ladder) - 1:
                        step = 1
                    elif good_since and now - good_since > VIDEO_UP_S and level > 0:
                        step = -1
                    if step:
                        level += step
                        print("Video: %s to %dx%d" % ("down" if step > 0 else "up", *ladder[level]))
                        self.camera.stop_stream()
                        self.camera.start_stream(size=ladder[level])
                        bad_since, good_since = None, time.time()
                self.camera.stop_stream()
            else:
                time.sleep(0.1)

    def set_process_led_running(self, state, close_time=0.3):
        if self.led_process is None:
            buf_state = False
        else:
            buf_state = self.led_process.is_alive()
        if state != buf_state:
            if state:
                self.led_process_is_running = True
                self.led_process = multiprocessing.Process(target=self.process_led_running, args=(self.queue_led,))
                self.led_process.start()
            else:
                self.led_process_is_running = False
                if self.led_process is not None:
                    try:
                        self.led_process.terminate()
                        self.led_process.join(close_time)
                        self.led_process = None
                    except Exception as e:
                        print(f"Error terminating LED process: {e}")

    def process_led_running(self, queue_led):
        try:
            while self.led_process_is_running:
                if not queue_led.empty():
                    queue_buf_cmd = queue_led.get()
                    self.led_parse.clear_parameters()
                    self.led_parse.parse(queue_buf_cmd)
                    print("LED: {}".format(queue_buf_cmd))

                    if self.led_parse.command_string == "CMD_LED" and self.led_mode == 1:
                        try:
                            data1 = int(self.led_parse.int_parameter[0])
                            data2 = int(self.led_parse.int_parameter[1])
                            data3 = int(self.led_parse.int_parameter[2])
                            data4 = int(self.led_parse.int_parameter[3])
                            if data1==None or data2==None or data3==None or data4==None:
                                continue
                            self.led.ledIndex(data1,data2,data3,data4)
                        except:
                            pass
                    if self.led_parse.command_string == "CMD_LED_MOD":
                        if self.led_parse.int_parameter[0] == 1:
                            self.led_mode = 1
                        elif self.led_parse.int_parameter[0] == 2:
                            self.led_mode = 2
                        elif self.led_parse.int_parameter[0] == 3:
                            self.led_mode = 3
                        elif self.led_parse.int_parameter[0] == 4:
                            self.led_mode = 4
                        elif self.led_parse.int_parameter[0] == 5:
                            self.led_mode = 5
                        else:
                            self.led_mode = 0
                if self.led_mode == 1:
                    pass
                elif self.led_mode == 2:
                    self.led.following()
                elif self.led_mode == 3:
                    self.led.colorBlink(1)
                elif self.led_mode == 4:
                    self.led.rainbowbreathing()
                elif self.led_mode == 5:
                    self.led.rainbowCycle()
                elif self.led_mode == 0:
                    self.led.colorBlink(0)
                        

        except KeyboardInterrupt:
            print("LED process interrupted, cleaning up...")
            self.led.colorBlink(0)

    def close_application(self):
        self.ui_button_state = False
        self.set_threading_cmd_receive(False)
        self.set_threading_video_send(False)
        self.set_threading_car_task(False)
        self.set_process_led_running(False)
        if self.tcp_server:
            self.tcp_server.stop_tcp_servers()
            self.tcp_server = None
        self.stop_car()
        if self.cmd_thread and self.cmd_thread.is_alive():
            self.cmd_thread.join(0.1)
        if self.video_thread and self.video_thread.is_alive():
            self.video_thread.join(0.1)
        if self.car_thread and self.car_thread.is_alive():
            self.car_thread.join(0.1)
        if self.led_process and self.led_process.is_alive():
            self.led_process.terminate()
            self.led_process.join(0.1)
        self.app.quit()
        sys.exit(1)

    def signal_handler(self, signal, frame):
        print("Caught Ctrl+C, stopping application...")
        self.close_application()

    def check_signals(self):
        if self.app.hasPendingEvents():
            self.app.processEvents()
        if not self.ui_button_state and not self.cmd_thread_is_running and not self.video_thread_is_running and not self.led_process_is_running and not self.action_process_is_running:
            self.app.quit()

if __name__ == '__main__':
    # Parse command line arguments
    parser = argparse.ArgumentParser(description='Freenove 4WD Smart Car Server')
    parser.add_argument('-t', '--terminal', action='store_true', help='Run in terminal mode (no GUI)')
    parser.add_argument('-n', '--no-gui', action='store_true', help='Run in terminal mode (no GUI)')
    
    args = parser.parse_args()
    
    # Check if either flag is set
    headless_mode = args.terminal or args.no_gui
    if headless_mode:
        # Run in headless mode - only start server functionality
        app = QApplication(sys.argv)
        server_window = mywindow()
        
        # Start the server automatically
        if server_window.label.text() == "Server Off":
            server_window.on_pushButton_handle()
        
        # Handle Ctrl+C gracefully
        signal.signal(signal.SIGINT, server_window.signal_handler)
        
        # Keep the application running
        try:
            sys.exit(app.exec_())
        except KeyboardInterrupt:
            server_window.close_application()
            sys.exit(0)
    else:
        # Run with GUI (existing behavior)
        myshow = mywindow()
        myshow.show()
        sys.exit(myshow.app.exec_())