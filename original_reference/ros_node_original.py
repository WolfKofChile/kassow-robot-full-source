#!/usr/bin/env python3

import rclpy
import threading
import time
from PySide6.QtCore import QTimer
import math
import paho.mqtt.client as mqtt
from rclpy.node import Node
from kr_msgs.srv import MoveJoint, SetDiscreteOutput
from kr_msgs.msg import SystemState, JogJoint
from kr_msgs.srv import MoveJoint


class RosNode(Node):

    def __init__(self):
        super().__init__("kassow_gui")
        self.gripper_client = self.create_client(
        SetDiscreteOutput,
        "/kr/iob/set_digital_output"
        )
        self.gui = None
        self.motion_busy = False
        self.gripper_busy = False
        # ================= MQTT =================

        self.mqtt = mqtt.Client()

        try:
            self.mqtt.connect("localhost", 1883, 60)
            self.mqtt.loop_start()

            print(
                "========== MQTT CONNECTED ==========",
                flush=True
            )

        except Exception as e:

            print(
                "========== MQTT CONNECTION ERROR ==========",
                flush=True
            )

            print(e, flush=True)
        # Continuous jog state
        self.jog_joint_id = None
        self.jog_velocity = 0.0
        self.current_joint = [0.0] * 7
        self.create_subscription(
            SystemState,
            "/kr/system/state",
            self.state_callback,
            10
        )

        self.jog_pub = self.create_publisher(
            JogJoint,
            "/kr/motion/jog_joint",
            10
        )

        self.move_client = self.create_client(
            MoveJoint,
            "/kr/motion/move_joint"
        )

        # Match robot state update (~100 Hz)
        self.create_timer(0.01, self.publish_jog)
    
    def set_gui(self, gui):
        self.gui = gui

    def mqtt_publish_completed(self, message):

        try:

            result = self.mqtt.publish(
                "warehouse/robot/completed",
                message
            )

            if result.rc == mqtt.MQTT_ERR_SUCCESS:

                print(
                    f"MQTT SENT: {message}",
                    flush=True
                )

            else:

                print(
                    f"MQTT SEND ERROR: {result.rc}",
                    flush=True
                )

        except Exception as e:

            print(
                "MQTT ERROR:",
                e,
                flush=True
            )
    def publish_jog(self):
        if self.jog_joint_id is None:
            return

        msg = JogJoint()
        msg.jsvel = [0.0] * 7
        msg.jsvel[self.jog_joint_id] = float(self.jog_velocity)
        self.jog_pub.publish(msg)

    def jog_joint(self, joint, velocity):
        self.jog_joint_id = joint
        self.jog_velocity = velocity

        if self.gui:
            self.gui.add_log(f"Jog J{joint+1}: {velocity}")

    def stop_jog(self):
        self.jog_joint_id = None

        msg = JogJoint()
        msg.jsvel = [0.0] * 7
        self.jog_pub.publish(msg)

    def home(self):

        speed = 30

        if self.gui:
            speed = self.gui.get_speed()

        self.move_joint(
            [0.0,35.0,9.0,116.0,0.0,0.0,0.0],
            speed
        )
    def move_joint(self, config, speed=50):

        if self.motion_busy:
            print("Robot is busy", flush=True)
            return None

        if not self.move_client.wait_for_service(timeout_sec=1.0):
            print("MoveJoint service unavailable", flush=True)
            return None

        req = MoveJoint.Request()

        req.jsconf = list(config)
        req.ttype = 1

        min_time = 0.5
        max_time = 5.0

        speed = max(1.0, min(100.0, float(speed)))

        req.tvalue = max_time - (
            speed / 100.0
        ) * (max_time - min_time)

        req.bpoint = 0
        req.btype = 1
        req.bvalue = 2.0

        req.sync = 0.0
        req.chaining = 0

        print("SEND:", req.jsconf, flush=True)

        self.motion_busy = True

        future = self.move_client.call_async(req)

        return future
    

    def move_point(self, point, speed, name="Move"):

        print(f"========== {name} REQUEST ==========", flush=True)
        print(f"Point: {point}", flush=True)
        print(f"Speed: {speed}", flush=True)
        print(f"motion_busy = {self.motion_busy}", flush=True)

        future = self.move_joint(point, speed)

        if future is None:

            print(
                f"========== {name} FAILED ==========",
                flush=True
            )

            if self.gui:
                self.gui.add_log(
                    f"✗ {name} failed"
                )

            return

        print(
            f"{name}: MoveJoint request SENT",
            flush=True
        )

        def done_callback(f):

            try:

                result = f.result()

                print(
                    f"========== {name} COMPLETED ==========",
                    flush=True
                )

                print(result, flush=True)

                if self.gui:
                    self.gui.add_log(
                        f"✓ {name} completed"
                    )

            except Exception as e:

                print(
                    f"========== {name} ERROR ==========",
                    flush=True
                )

                print(
                    f"{type(e).__name__}: {e}",
                    flush=True
                )

                if self.gui:
                    self.gui.add_log(
                        f"✗ {name} failed: {e}"
                    )

            finally:

                self.motion_busy = False

        future.add_done_callback(done_callback)
    def state_callback(self, msg):

        self.current_joint = list(msg.sensed_pos)

        print("STATE:", self.current_joint)

    def get_current_joint(self):
        return list(self.current_joint)
    
    def reached(self, target):
    
            err = 0
    
            for i in range(7):
                err += abs(self.current_joint[i]-target[i])
    
            return err < 1.0
    def wait_target(self, target):
    
            while not self.reached(target):
                time.sleep(0.05)
    
    def run_ab(self, pointA, pointB, speed, repeat, loop):

        def wait_future(future, name):

            while not future.done():
                time.sleep(0.05)

            try:
                result = future.result()

                print(
                    f"========== {name} COMPLETED ==========",
                    flush=True
                )
                print(result, flush=True)

                return True

            except Exception as e:

                print(
                    f"========== {name} ERROR ==========",
                    flush=True
                )
                print(
                    f"{type(e).__name__}: {e}",
                    flush=True
                )

                return False

            finally:
                # Quan trọng: giải phóng busy cho bước tiếp theo
                self.motion_busy = False

        def worker():

            while True:

                for i in range(repeat):

                    # =========================
                    # MOVE A
                    # =========================

                    print(
                        "========== RUN AB: MOVE A ==========",
                        flush=True
                    )

                    while self.motion_busy:
                        time.sleep(0.05)

                    future_a = self.move_joint(
                        pointA,
                        speed
                    )

                    if future_a is None:
                        print(
                            "RUN AB: MOVE A FAILED",
                            flush=True
                        )
                        return

                    if not wait_future(
                        future_a,
                        "RUN AB - MOVE A"
                    ):
                        return

                    time.sleep(0.3)

                    # =========================
                    # MOVE B
                    # =========================

                    print(
                        "========== RUN AB: MOVE B ==========",
                        flush=True
                    )

                    while self.motion_busy:
                        time.sleep(0.05)

                    future_b = self.move_joint(
                        pointB,
                        speed
                    )

                    if future_b is None:
                        print(
                            "RUN AB: MOVE B FAILED",
                            flush=True
                        )
                        return

                    if not wait_future(
                        future_b,
                        "RUN AB - MOVE B"
                    ):
                        return

                    time.sleep(0.3)

                # =========================
                # COMPLETED
                # =========================

                print(
                    "========== RUN AB COMPLETED ==========",
                    flush=True
                )

                if self.gui:
                    self.gui.add_log(
                        "✓ Run AB completed"
                    )

                    self.gui.show_completed(
                        "Run AB"
                    )

                if not loop:
                    break

        threading.Thread(
            target=worker,
            daemon=True
        ).start()
    def gripper_pulse(self, index, name):

        if self.gripper_busy:
            print(
                f"GRIPPER BUSY: cannot execute {name}",
                flush=True
            )
            return False

        if not self.gripper_client.wait_for_service(timeout_sec=1.0):
            print(
                "Gripper service unavailable",
                flush=True
            )
            return False

        self.gripper_busy = True

        # =================================
        # VALUE = 1
        # =================================

        req_on = SetDiscreteOutput.Request()
        req_on.index = index
        req_on.value = 1

        print(
            f"GRIPPER {name}: index={index}, value=1",
            flush=True
        )

        future_on = self.gripper_client.call_async(req_on)

        def on_done(f):

            try:
                result = f.result()

                if not result.success:

                    print(
                        f"GRIPPER {name}: ON FAILED",
                        flush=True
                    )

                    self.gripper_busy = False
                    return

                print(
                    f"GRIPPER {name}: ON SUCCESS",
                    flush=True
                )

                # Không sleep trong ROS callback.
                # Tạo timer để gửi VALUE=0 sau 0.5s.

                def send_off():

                    self.gripper_timer.cancel()

                    req_off = SetDiscreteOutput.Request()
                    req_off.index = index
                    req_off.value = 0

                    print(
                        f"GRIPPER {name}: index={index}, value=0",
                        flush=True
                    )

                    future_off = self.gripper_client.call_async(
                        req_off
                    )

                    def off_done(f2):

                        try:

                            result2 = f2.result()

                            if result2.success:

                                print(
                                    f"========== GRIPPER {name} COMPLETED ==========",
                                    flush=True
                                )

                                if self.gui:
                                    self.gui.add_log(
                                        f"✓ Gripper {name}"
                                    )

                            else:

                                print(
                                    f"GRIPPER {name}: OFF FAILED",
                                    flush=True
                                )

                        except Exception as e:

                            print(
                                f"GRIPPER {name} OFF ERROR: {e}",
                                flush=True
                            )

                        finally:

                            self.gripper_busy = False

                    future_off.add_done_callback(off_done)

                # Timer 500 ms
                self.gripper_timer = self.create_timer(
                    0.5,
                    send_off
                )

            except Exception as e:

                print(
                    f"GRIPPER {name} ON ERROR: {e}",
                    flush=True
                )

                self.gripper_busy = False

        future_on.add_done_callback(on_done)

        return True


    def gripper_open(self):
        return self.gripper_pulse(2, "OPEN")


    def gripper_close(self):
        return self.gripper_pulse(1, "CLOSE")
    def pick_and_place(self, pointA, pointB, pick, place, speed):

        print("========== PICK & PLACE ==========", flush=True)
        print(f"Pick from: {pick}", flush=True)
        print(f"Place to: {place}", flush=True)

        # =========================
        # CHỌN PICK / PLACE
        # =========================

        if pick == "A" and place == "B":
            pick_point = pointA
            place_point = pointB

        elif pick == "B" and place == "A":
            pick_point = pointB
            place_point = pointA

        else:
            print("Invalid Pick & Place direction", flush=True)
            return

        # Copy để tránh dữ liệu GUI thay đổi giữa chừng
        pick_point = list(pick_point)
        place_point = list(place_point)

        # =========================
        # MOVE TO PICK
        # =========================

        print(
            f"========== MOVE TO PICK {pick} ==========",
            flush=True
        )

        future = self.move_joint(
            pick_point,
            speed
        )

        if future is None:

            print(
                "MOVE TO PICK FAILED",
                flush=True
            )

            if self.gui:
                self.gui.add_log(
                    "✗ Move to Pick failed"
                )

            return

        def pick_done(f):

            try:
                result = f.result()

                print(
                    f"========== MOVE TO PICK {pick} COMPLETED ==========",
                    flush=True
                )

                print(result, flush=True)

            except Exception as e:

                self.motion_busy = False

                print(
                    f"========== MOVE TO PICK {pick} ERROR ==========",
                    flush=True
                )

                print(
                    f"{type(e).__name__}: {e}",
                    flush=True
                )

                if self.gui:
                    self.gui.add_log(
                        "✗ Move to Pick failed"
                    )

                return

            self.motion_busy = False

            # =========================
            # CLOSE GRIPPER
            # =========================

            print(
                "========== GRIPPER CLOSE ==========",
                flush=True
            )

            if not self.gripper_close():

                print(
                    "GRIPPER CLOSE FAILED",
                    flush=True
                )

                if self.gui:
                    self.gui.add_log(
                        "✗ Gripper Close failed"
                    )

                return

            # Kiểm tra gripper hoàn thành bằng timer
            def wait_close():

                if self.gripper_busy:

                    QTimer.singleShot(
                        50,
                        wait_close
                    )

                    return

                print(
                    "========== GRIPPER CLOSE COMPLETED ==========",
                    flush=True
                )

                # =========================
                # MOVE TO PLACE
                # =========================

                print(
                    f"========== MOVE TO PLACE {place} ==========",
                    flush=True
                )

                future_place = self.move_joint(
                    place_point,
                    speed
                )

                if future_place is None:

                    print(
                        "MOVE TO PLACE FAILED",
                        flush=True
                    )

                    if self.gui:
                        self.gui.add_log(
                            "✗ Move to Place failed"
                        )

                    return

                def place_done(f2):

                    try:
                        result2 = f2.result()

                        print(
                            f"========== MOVE TO PLACE {place} COMPLETED ==========",
                            flush=True
                        )

                        print(result2, flush=True)

                    except Exception as e:

                        self.motion_busy = False

                        print(
                            f"========== MOVE TO PLACE {place} ERROR ==========",
                            flush=True
                        )

                        print(
                            f"{type(e).__name__}: {e}",
                            flush=True
                        )

                        if self.gui:
                            self.gui.add_log(
                                "✗ Move to Place failed"
                            )

                        return

                    self.motion_busy = False

                    # =========================
                    # OPEN GRIPPER
                    # =========================

                    print(
                        "========== GRIPPER OPEN ==========",
                        flush=True
                    )

                    if not self.gripper_open():

                        print(
                            "GRIPPER OPEN FAILED",
                            flush=True
                        )

                        if self.gui:
                            self.gui.add_log(
                                "✗ Gripper Open failed"
                            )

                        return

                    def wait_open():

                        if self.gripper_busy:

                            QTimer.singleShot(
                                50,
                                wait_open
                            )

                            return

                        print(
                            "========== GRIPPER OPEN COMPLETED ==========",
                            flush=True
                        )

                        # =========================
                        # COMPLETED
                        # =========================

                        print(
                            "========== PICK & PLACE COMPLETED ==========",
                            flush=True
                        )

                        if self.gui:

                            self.gui.add_log(
                                f"✓ Pick & Place {pick} → {place} completed"
                            )

                            self.gui.show_completed(
                                f"Pick & Place {pick} → {place}"
                            )

                    QTimer.singleShot(
                        50,
                        wait_open
                    )

                future_place.add_done_callback(
                    place_done
                )

            QTimer.singleShot(
                50,
                wait_close
            )

        future.add_done_callback(
            pick_done
        )