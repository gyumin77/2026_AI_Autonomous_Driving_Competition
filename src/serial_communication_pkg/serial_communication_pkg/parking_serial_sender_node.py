#!/usr/bin/env python3

import select
import sys
import termios
import threading
import time
import tty

import rclpy
import serial
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    QoSHistoryPolicy,
    QoSDurabilityPolicy,
    QoSReliabilityPolicy,
)
from std_msgs.msg import Bool

from interfaces_pkg.msg import MotionCommand
from .lib import protocol_convert_func_lib as PCFL


SUB_TOPIC_NAME = "topic_control_signal"
PARKING_ENABLE_TOPIC = "/parking_enable"

PORT = "/dev/ttyACM0"
BAUDRATE = 115200
SERIAL_BOOT_WAIT = 1.0


class SerialSenderNode(Node):

    def __init__(self):
        super().__init__("serial_sender_node")

        self.sub_topic = str(self.declare_parameter(
            "sub_topic",
            SUB_TOPIC_NAME,
        ).value)

        self.parking_enable_topic = str(self.declare_parameter(
            "parking_enable_topic",
            PARKING_ENABLE_TOPIC,
        ).value)

        self.port = str(self.declare_parameter(
            "port",
            PORT,
        ).value)

        self.baudrate = int(self.declare_parameter(
            "baudrate",
            BAUDRATE,
        ).value)

        self.serial_boot_wait = float(self.declare_parameter(
            "serial_boot_wait",
            SERIAL_BOOT_WAIT,
        ).value)

        self.serial_lock = threading.Lock()
        self.state_lock = threading.Lock()
        self.stop_event = threading.Event()

        self.enabled = False
        self.latest_steering = 0
        self.latest_left_speed = 0
        self.latest_right_speed = 0
        self.command_received = False

        self.ser = serial.Serial(
            port=self.port,
            baudrate=self.baudrate,
            timeout=1,
        )

        # Arduino 계열은 포트를 열 때 리셋될 수 있으므로 대기한다.
        time.sleep(self.serial_boot_wait)

        motion_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            durability=QoSDurabilityPolicy.VOLATILE,
            depth=1,
        )

        # g/s 상태는 마지막 값을 유지한다.
        enable_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            depth=1,
        )

        self.subscription = self.create_subscription(
            MotionCommand,
            self.sub_topic,
            self.data_callback,
            motion_qos,
        )

        self.parking_enable_pub = self.create_publisher(
            Bool,
            self.parking_enable_topic,
            enable_qos,
        )

        # 시작 시 차량과 주차 상태 머신을 모두 정지시킨다.
        self.publish_parking_enable(False)
        self.send_stop()

        self.keyboard_thread = threading.Thread(
            target=self.keyboard_loop,
            daemon=True,
        )
        self.keyboard_thread.start()

        self.get_logger().warn(
            "시리얼 준비 완료 | g: 주차 시작 | s: 정지"
        )

    # ======================================================
    # MotionCommand 수신
    # ======================================================

    def data_callback(self, msg: MotionCommand):

        with self.state_lock:
            self.latest_steering = int(msg.steering)
            self.latest_left_speed = int(msg.left_speed)
            self.latest_right_speed = int(msg.right_speed)
            self.command_received = True
            enabled = self.enabled

        # g가 눌린 상태에서 새로 들어온 명령만 전송한다.
        # g를 누를 때 과거에 저장된 후진 명령을 재전송하지 않는다.
        if not enabled:
            return

        self.send_serial_command(
            steering=msg.steering,
            left_speed=msg.left_speed,
            right_speed=msg.right_speed,
        )

    # ======================================================
    # 키보드
    # ======================================================

    def keyboard_loop(self):

        if not sys.stdin.isatty():
            self.get_logger().error(
                "현재 입력이 터미널이 아니어서 g/s 키를 읽을 수 없습니다."
            )
            return

        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)

        try:
            tty.setcbreak(fd)

            while (
                rclpy.ok()
                and not self.stop_event.is_set()
            ):
                readable, _, _ = select.select(
                    [sys.stdin],
                    [],
                    [],
                    0.1,
                )

                if not readable:
                    continue

                key = sys.stdin.read(1).lower()

                if key == "g":
                    self.start_parking()

                elif key == "s":
                    self.stop_parking()

        except Exception as exc:
            self.get_logger().error(
                f"키보드 입력 오류: {exc}"
            )

        finally:
            termios.tcsetattr(
                fd,
                termios.TCSADRAIN,
                old_settings,
            )

    def start_parking(self):

        with self.state_lock:
            self.enabled = True

            # 과거 명령 폐기.
            # 주차 노드가 g 신호를 받은 뒤 새로 보내는
            # 직진 명령부터 아두이노로 전달한다.
            self.command_received = False
            self.latest_steering = 0
            self.latest_left_speed = 0
            self.latest_right_speed = 0

        # 출발 전에 정지 프레임을 한 번 보내고,
        # 같은 g 동작으로 주차 노드를 시작한다.
        self.send_stop()
        self.publish_parking_enable(True)

        self.get_logger().warn(
            "[g] 주차 시작: 주차 노드가 직진 탐색을 시작합니다."
        )

    def stop_parking(self):

        with self.state_lock:
            self.enabled = False
            self.command_received = False
            self.latest_steering = 0
            self.latest_left_speed = 0
            self.latest_right_speed = 0

        self.publish_parking_enable(False)
        self.send_stop()

        self.get_logger().warn(
            "[s] 정지: 주차 상태 머신과 차량을 정지했습니다."
        )

    # ======================================================
    # ROS/Serial 출력
    # ======================================================

    def publish_parking_enable(self, enabled):

        msg = Bool()
        msg.data = bool(enabled)
        self.parking_enable_pub.publish(msg)

    def send_serial_command(
        self,
        steering,
        left_speed,
        right_speed,
    ):

        serial_msg = PCFL.convert_serial_message(
            int(steering),
            int(left_speed),
            int(right_speed),
        )

        try:
            with self.serial_lock:
                if self.ser.is_open:
                    self.ser.write(serial_msg.encode())
                    self.ser.flush()

        except serial.SerialException as exc:
            self.get_logger().error(
                f"시리얼 전송 실패: {exc}"
            )

    def send_stop(self):

        self.send_serial_command(
            steering=0,
            left_speed=0,
            right_speed=0,
        )

    def shutdown(self):

        self.stop_event.set()

        with self.state_lock:
            self.enabled = False

        try:
            self.publish_parking_enable(False)
        except Exception:
            pass

        for _ in range(3):
            self.send_stop()
            time.sleep(0.05)

        with self.serial_lock:
            if self.ser.is_open:
                self.ser.close()


def main(args=None):

    rclpy.init(args=args)
    node = None

    try:
        node = SerialSenderNode()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    except serial.SerialException as exc:
        print(f"시리얼 포트 오류: {exc}")

    finally:
        if node is not None:
            node.shutdown()
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
