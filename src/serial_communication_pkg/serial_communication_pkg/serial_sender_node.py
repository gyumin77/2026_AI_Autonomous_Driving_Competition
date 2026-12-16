#!/usr/bin/env python3

import sys
import time
import serial
import threading
import rclpy

from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.qos import QoSHistoryPolicy
from rclpy.qos import QoSDurabilityPolicy
from rclpy.qos import QoSReliabilityPolicy

from interfaces_pkg.msg import MotionCommand
from .lib import protocol_convert_func_lib as PCFL


# ==========================================================
# 설정
# ==========================================================

# motion_planner_node의 제어 명령 토픽
SUB_TOPIC_NAME = "topic_control_signal"

# 아두이노 시리얼 포트
PORT = "/dev/ttyACM0"

# 통신 속도
BAUDRATE = 115200

# 아두이노 부팅 대기 시간
# 시리얼 노드를 미리 실행하므로 실제 출발에는 영향 없음
ARDUINO_BOOT_WAIT_TIME = 1.0


class SerialSenderNode(Node):

    def __init__(self):
        super().__init__("serial_sender_node")

        # --------------------------------------------------
        # ROS 파라미터
        # --------------------------------------------------

        self.sub_topic = self.declare_parameter(
            "sub_topic",
            SUB_TOPIC_NAME
        ).value

        self.port = self.declare_parameter(
            "port",
            PORT
        ).value

        self.baudrate = int(
            self.declare_parameter(
                "baudrate",
                BAUDRATE
            ).value
        )

        # --------------------------------------------------
        # 상태 변수
        # --------------------------------------------------

        # False: 정지 상태
        # True: 모션 플래너 명령 전송
        self.started = False

        # 가장 최근에 받은 제어 명령
        self.latest_steering = 0
        self.latest_left_speed = 0
        self.latest_right_speed = 0

        # 아직 모션 명령을 받았는지 확인
        self.command_received = False

        # 시리얼 동시 쓰기 방지
        self.serial_lock = threading.Lock()

        # 노드 종료 상태
        self.shutting_down = False

        # --------------------------------------------------
        # 시리얼 연결
        # --------------------------------------------------

        self.ser = serial.Serial(
            port=self.port,
            baudrate=self.baudrate,
            timeout=1
        )

        # 아두이노 부팅 완료 대기
        time.sleep(ARDUINO_BOOT_WAIT_TIME)

        # 부팅 중 남은 데이터 제거
        self.ser.reset_input_buffer()
        self.ser.reset_output_buffer()

        # 노드를 실행하면 차량은 정지 상태로 대기
        self.send_serial_command(
            steering=0,
            left_speed=0,
            right_speed=0
        )

        # --------------------------------------------------
        # QoS 설정
        # --------------------------------------------------

        self.qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            durability=QoSDurabilityPolicy.VOLATILE,
            depth=1
        )

        # --------------------------------------------------
        # 모션 명령 구독
        # --------------------------------------------------

        self.subscription = self.create_subscription(
            MotionCommand,
            self.sub_topic,
            self.data_callback,
            self.qos_profile
        )

        # --------------------------------------------------
        # 키보드 입력 스레드
        # --------------------------------------------------

        self.keyboard_thread = threading.Thread(
            target=self.keyboard_input_loop,
            daemon=True
        )

        self.keyboard_thread.start()

    # ======================================================
    # 모션 플래너 명령 수신
    # ======================================================

    def data_callback(self, msg: MotionCommand):

        # 가장 최근 명령을 계속 저장
        self.latest_steering = int(
            msg.steering
        )

        self.latest_left_speed = int(
            msg.left_speed
        )

        self.latest_right_speed = int(
            msg.right_speed
        )

        self.command_received = True

        # g를 입력한 이후에만 실제 시리얼로 전송
        if self.started:

            self.send_serial_command(
                steering=self.latest_steering,
                left_speed=self.latest_left_speed,
                right_speed=self.latest_right_speed
            )

    # ======================================================
    # 키보드 입력
    # ======================================================

    def keyboard_input_loop(self):

        while (
            rclpy.ok()
            and not self.shutting_down
        ):

            try:
                command = sys.stdin.readline()

            except Exception:
                return

            # 터미널 입력이 종료된 경우
            if command == "":
                return

            command = command.strip().lower()

            # --------------------------------------------------
            # g + Enter: 즉시 출발
            # --------------------------------------------------

            if command == "g":

                self.started = True

                # 이미 받은 최신 명령이 있으면 즉시 전송
                if self.command_received:

                    self.send_serial_command(
                        steering=self.latest_steering,
                        left_speed=self.latest_left_speed,
                        right_speed=self.latest_right_speed
                    )

            # --------------------------------------------------
            # s + Enter: 즉시 정지
            # --------------------------------------------------

            elif command == "s":

                self.started = False

                self.send_serial_command(
                    steering=0,
                    left_speed=0,
                    right_speed=0
                )

    # ======================================================
    # 시리얼 명령 전송
    # ======================================================

    def send_serial_command(
        self,
        steering,
        left_speed,
        right_speed
    ):

        if not hasattr(self, "ser"):
            return

        if not self.ser.is_open:
            return

        serial_message = PCFL.convert_serial_message(
            int(steering),
            int(left_speed),
            int(right_speed)
        )

        try:
            with self.serial_lock:
                self.ser.write(
                    serial_message.encode()
                )

        except serial.SerialException:
            pass

    # ======================================================
    # 종료 처리
    # ======================================================

    def shutdown_serial(self):

        self.shutting_down = True
        self.started = False

        if not hasattr(self, "ser"):
            return

        if not self.ser.is_open:
            return

        try:
            self.send_serial_command(
                steering=0,
                left_speed=0,
                right_speed=0
            )

            self.ser.flush()

        except serial.SerialException:
            pass

        self.ser.close()


def main(args=None):

    rclpy.init(args=args)

    node = None

    try:
        node = SerialSenderNode()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    except serial.SerialException:
        pass

    finally:

        if node is not None:
            node.shutdown_serial()
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
