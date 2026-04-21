#!/usr/bin/env python3
"""
WareJet Controller Node
========================
Control PC에서 실행.

역할:
  1. pymycobot으로 실제 로봇 joint 값 읽어서 /warejet/joint_states 발행
  2. /trigger_work (String, data=sshopy_id) 구독 → Ware Pick & Unload 실행
  3. 완료 후 /work_complete (String, data=sshopy_id) 발행
     → FMS가 수신해 해당 SShopy에 /warejet_unload_complete 전달
"""

import math
import time
import threading

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import String
from sensor_msgs.msg import JointState
from pymycobot import MyCobot280


# ── 상수 ──────────────────────────────────────────────────────────────────────
JOINT_STATE_PUBLISH_HZ = 10.0
MAX_MOVE_WAIT_SEC       = 30.0   # is_moving() 폴링 최대 대기 시간

JOINT_NAMES = [
    "joint2_to_joint1",
    "joint3_to_joint2",
    "joint4_to_joint3",
    "joint5_to_joint4",
    "joint6_to_joint5",
    "joint6output_to_joint6",
    "gripper_controller",
]

GRIPPER_MIN = 42
GRIPPER_MAX = 100
URDF_CLOSED = -0.74
URDF_OPEN   =  0.15

# ── 선반 웨이포인트 ────────────────────────────────────────────────────────────
# 형식: { "shelf_id": { "pre_pick": [x,y,z,rx,ry,rz], "pick": [...], "place": [...] } }
# 실물 티칭 이후 채울 것. product_id → shelf_id 매핑 로직은 2차 계획에서 삽입.
SHELF_WAYPOINTS: dict = {
    # "A1": {
    #     "pre_pick": [...],
    #     "pick":     [...],
    #     "place":    [...],
    # },
}
# ─────────────────────────────────────────────────────────────────────────────


class WarejetControllerNode(Node):

    def __init__(self):
        super().__init__("ware_jet_controller_node")

        self._cb_group = ReentrantCallbackGroup()

        # ── 파라미터 ──────────────────────────────────────────────────────────
        self.declare_parameter("port", "/dev/ttyJETCOBOT")
        self.declare_parameter("baud", 1000000)

        port = self.get_parameter("port").value
        baud = self.get_parameter("baud").value

        # ── pymycobot 연결 ────────────────────────────────────────────────────
        self.get_logger().info(f"WareJet 연결 중: {port} @ {baud}")
        self._mc = MyCobot280(port, baud)
        time.sleep(0.5)
        self.get_logger().info("WareJet 연결 완료")

        # ── FMS 트리거 구독 / 완료 발행 ──────────────────────────────────────
        # Bridge: Main PC /warejet/trigger_work → (Domain 15) /trigger_work
        self._trigger_sub = self.create_subscription(
            String,
            "/trigger_work",
            self._on_trigger_work,
            10,
            callback_group=self._cb_group,
        )
        # Bridge: (Domain 15) /work_complete → Main PC /warejet/work_complete
        self._work_complete_pub = self.create_publisher(String, "/work_complete", 10)

        self.get_logger().info("  /trigger_work 구독 중")
        self.get_logger().info("  /work_complete 발행 준비")

        # ── joint_states Publisher ─────────────────────────────────────────────
        self._joint_state_pub = self.create_publisher(
            JointState, "/warejet/joint_states", 10
        )

        # ── joint_states 주기 발행 타이머 ────────────────────────────────────
        self._js_timer = self.create_timer(
            1.0 / JOINT_STATE_PUBLISH_HZ,
            self._publish_joint_states,
            callback_group=self._cb_group,
        )

        # ── 중복 실행 방지 플래그 ─────────────────────────────────────────────
        self._is_busy    = False
        self._busy_lock  = threading.Lock()

        self.get_logger().info("WareJet Controller 노드 시작")
        self.get_logger().info(
            f"  /warejet/joint_states 발행 중 ({JOINT_STATE_PUBLISH_HZ}Hz)"
        )

    # ── joint_states 발행 ─────────────────────────────────────────────────────

    def _publish_joint_states(self):
        try:
            angles_deg  = self._mc.get_angles()
            gripper_val = self._mc.get_gripper_value()
        except Exception as e:
            self.get_logger().warn(f"로봇 값 읽기 실패: {e}")
            return

        if not angles_deg or len(angles_deg) != 6:
            self.get_logger().warn("유효하지 않은 각도값, 스킵")
            return

        angles_rad = [math.radians(a) for a in angles_deg]

        if gripper_val is not None:
            t = (gripper_val - GRIPPER_MIN) / (GRIPPER_MAX - GRIPPER_MIN)
            t = max(0.0, min(1.0, t))
            gripper_rad = URDF_CLOSED + t * (URDF_OPEN - URDF_CLOSED)
        else:
            gripper_rad = URDF_CLOSED

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name     = JOINT_NAMES
        msg.position = angles_rad + [gripper_rad]
        msg.velocity = [0.0] * len(JOINT_NAMES)
        msg.effort   = [0.0] * len(JOINT_NAMES)
        self._joint_state_pub.publish(msg)

    # ── 이동 완료 대기 헬퍼 ──────────────────────────────────────────────────

    def _wait_move_complete(self):
        """is_moving()이 True인 동안 대기. MAX_MOVE_WAIT_SEC 초과 시 강제 진행."""
        deadline = time.time() + MAX_MOVE_WAIT_SEC
        while True:
            try:
                moving = self._mc.is_moving()
            except Exception as e:
                self.get_logger().warn(f"is_moving() 예외: {e} — 강제 진행")
                break
            if not moving:
                break
            if time.time() > deadline:
                self.get_logger().warn("is_moving() 타임아웃 — 강제 진행")
                break
            time.sleep(0.1)

    # ── 콜백: /trigger_work ──────────────────────────────────────────────────

    def _on_trigger_work(self, msg: String):
        sshopy_id = msg.data
        if not sshopy_id:
            self.get_logger().warn("/trigger_work 수신됐지만 sshopy_id가 비어있음 — 무시")
            return

        with self._busy_lock:
            if self._is_busy:
                self.get_logger().warn(
                    f"/trigger_work({sshopy_id}) 수신됐지만 이미 작업 중 — 무시"
                )
                return
            self._is_busy = True

        self.get_logger().info(
            f"/trigger_work({sshopy_id}) 수신 → Ware Pick & Unload 시작"
        )
        thread = threading.Thread(
            target=self._run_ware_pick_and_place,
            args=(sshopy_id,),
            daemon=True,
        )
        thread.start()

    # ── Ware Pick & Place ─────────────────────────────────────────────────────

    def _run_ware_pick_and_place(self, sshopy_id: str):
        try:
            self._do_pick()
            self._do_place()
            self._publish_work_complete(sshopy_id)
        except Exception as e:
            self.get_logger().error(f"Ware Pick & Place 중 오류: {e}")
        finally:
            with self._busy_lock:
                self._is_busy = False

    # ── 모션 ──────────────────────────────────────────────────────────────────

    def _do_pick(self):
        self.get_logger().info("Pick 모션 시작...")
        # TODO: SHELF_WAYPOINTS에서 선반 좌표 읽어 이동 (현재 플레이스홀더)
        self._mc.send_coords([151.6, -64.2, 349.0, -94.74, 1.12, -90.8], 30, 0)
        time.sleep(0.5)
        self._wait_move_complete()
        time.sleep(0.5)
        self.get_logger().info("그리퍼 닫기 (파지)")
        self._mc.set_gripper_value(0, 50)
        time.sleep(1.0)
        self.get_logger().info("Pick 모션 완료")

    def _do_place(self):
        self.get_logger().info("Place 모션 시작...")
        # TODO: SHELF_WAYPOINTS에서 선반 좌표 읽어 이동 (현재 플레이스홀더)
        self._mc.send_coords([73.8, 72.8, 323.6, -82.03, 7.84, -4.23], 30, 0)
        time.sleep(0.5)
        self._wait_move_complete()
        time.sleep(0.5)
        self.get_logger().info("그리퍼 열기 (적재)")
        self._mc.set_gripper_value(100, 50)
        time.sleep(1.0)
        self.get_logger().info("Place 모션 완료")

    # ── 완료 신호 발행 ────────────────────────────────────────────────────────

    def _publish_work_complete(self, sshopy_id: str):
        msg = String()
        msg.data = sshopy_id
        self._work_complete_pub.publish(msg)
        self.get_logger().info(f"/work_complete({sshopy_id}) 발행 → FMS로 전달")


def main(args=None):
    rclpy.init(args=args)
    node = WarejetControllerNode()

    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()