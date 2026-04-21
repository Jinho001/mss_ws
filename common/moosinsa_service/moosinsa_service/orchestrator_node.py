#!/usr/bin/env python3
"""
Moosinsa Orchestrator Node
==========================
Main PC에서 실행.

역할:
  1. POST /fitting-request HTTP 수신 (FastAPI)
     { "product_id": "...", "seat_id": "..." }
  2. 전체 시나리오 순차 실행:
     ① SShopy → FrontJet 이동 (Nav2 Action)
     ② FrontJet에 /frontjet/trigger_work 발행 → /frontjet/work_complete 대기
     ③ FMS가 해당 SShopy로 /load_complete 발행
     ④ SShopy → WareJet 이동 (Nav2 Action)
     ⑤ WareJet에 /warejet/trigger_work 발행 → /warejet/work_complete 대기
     ⑥ FMS가 해당 SShopy로 /warejet_unload_complete 발행
     ⑦ SShopy → 홈(피팅룸) 복귀 (Nav2 Action)

브릿지 토픽 매핑 (domain_bridge_config 참조):
  /frontjet/trigger_work  (D0) ──▶ /trigger_work          (D14)
  /work_complete          (D14) ──▶ /frontjet/work_complete (D0)
  /warejet/trigger_work  (D0) ──▶ /trigger_work          (D15)
  /work_complete          (D15) ──▶ /warejet/work_complete  (D0)
  /sshopyN/load_complete  (D0) ──▶ /load_complete          (D1N)
  /sshopyN/warejet_unload_complete (D0) ──▶ /warejet_unload_complete (D1N)
"""

import asyncio
import queue
import threading
from contextlib import asynccontextmanager
from dataclasses import dataclass

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool, String

import uvicorn
from fastapi import FastAPI
from pydantic import BaseModel


# ── 시나리오 상태 ─────────────────────────────────────────────────────────────
class ScenarioState:
    IDLE        = "IDLE"
    IN_PROGRESS = "IN_PROGRESS"


# ── HTTP 요청 모델 ────────────────────────────────────────────────────────────
class FittingRequest(BaseModel):
    product_id: str
    seat_id: str


# ── 위치 정보 ─────────────────────────────────────────────────────────────────
# TODO(2차): DB 또는 파라미터 서버에서 동적으로 읽어오도록 교체
SSHOPY_LOCATIONS = {
    "frontjet": {
        "x": 1.047697012206532,
        "y": 0.4737226911736648,
        "z": -0.715750014555285,
        "w": 0.6983565827455981,
    },
    "warejet": {
        # TODO: 실물 맵 티칭 후 좌표 업데이트
        "x": 0.0,
        "y": 0.0,
        "z": 0.0,
        "w": 1.0,
    },
    "home": {
        # TODO: 피팅룸 복귀 좌표 업데이트
        "x": 0.0,
        "y": 0.0,
        "z": 0.0,
        "w": 1.0,
    },
}

# 암 로봇 작업 완료 대기 타임아웃 (초)
ARM_WORK_TIMEOUT_SEC = 120.0


# ── Orchestrator ROS2 Node ────────────────────────────────────────────────────
class OrchestratorNode(Node):

    def __init__(self, request_queue: queue.Queue):
        super().__init__("moosinsa_orchestrator_node")

        self._cb_group = ReentrantCallbackGroup()
        self._request_queue = request_queue
        self._state = ScenarioState.IDLE
        self._state_lock = threading.Lock()

        # ── 파라미터 ──────────────────────────────────────────────────────────
        self.declare_parameter("sshopy_id", "sshopy1")
        self._sshopy_id: str = self.get_parameter("sshopy_id").value

        # ── Action Client: /{sshopy_id}/move ──────────────────────────────────
        self._sshopy_client = ActionClient(
            self,
            NavigateToPose,
            f"/{self._sshopy_id}/move",
            callback_group=self._cb_group,
        )

        # ── FrontJet 트리거 Publisher ──────────────────────────────────────────
        # Bridge: (D0) /frontjet/trigger_work → (D14) /trigger_work
        self._frontjet_trigger_pub = self.create_publisher(
            String, "/frontjet/trigger_work", 10
        )

        # ── WareJet 트리거 Publisher ───────────────────────────────────────────
        # Bridge: (D0) /warejet/trigger_work → (D15) /trigger_work
        self._warejet_trigger_pub = self.create_publisher(
            String, "/warejet/trigger_work", 10
        )

        # ── FrontJet 완료 구독 ─────────────────────────────────────────────────
        # Bridge: (D14) /work_complete → (D0) /frontjet/work_complete
        self._frontjet_complete_event = threading.Event()
        self.create_subscription(
            String,
            "/frontjet/work_complete",
            self._on_frontjet_work_complete,
            10,
            callback_group=self._cb_group,
        )

        # ── WareJet 완료 구독 ──────────────────────────────────────────────────
        # Bridge: (D15) /work_complete → (D0) /warejet/work_complete
        self._warejet_complete_event = threading.Event()
        self.create_subscription(
            String,
            "/warejet/work_complete",
            self._on_warejet_work_complete,
            10,
            callback_group=self._cb_group,
        )

        # ── SShopy 완료 신호 Publisher ─────────────────────────────────────────
        # Bridge: (D0) /sshopyN/load_complete → (D1N) /load_complete
        self._load_complete_pub = self.create_publisher(
            Bool, f"/{self._sshopy_id}/load_complete", 10
        )
        # Bridge: (D0) /sshopyN/warejet_unload_complete → (D1N) /warejet_unload_complete
        self._warejet_unload_pub = self.create_publisher(
            Bool, f"/{self._sshopy_id}/warejet_unload_complete", 10
        )

        # ── 요청 처리 타이머 (100ms 주기로 큐 확인) ───────────────────────────
        self._timer = self.create_timer(
            0.1,
            self._process_queue,
            callback_group=self._cb_group,
        )

        self.get_logger().info("Moosinsa Orchestrator 노드 시작")
        self.get_logger().info(f"  sshopy_id: {self._sshopy_id}")
        self.get_logger().info(f"  Action: /{self._sshopy_id}/move")
        self.get_logger().info("  POST /fitting-request 대기 중 (port=8080)")

    # ── 콜백: 암 로봇 완료 ───────────────────────────────────────────────────

    def _on_frontjet_work_complete(self, msg: String):
        self.get_logger().info(f"/frontjet/work_complete 수신 (sshopy_id={msg.data})")
        self._frontjet_complete_event.set()

    def _on_warejet_work_complete(self, msg: String):
        self.get_logger().info(f"/warejet/work_complete 수신 (sshopy_id={msg.data})")
        self._warejet_complete_event.set()

    # ── 큐에서 요청 꺼내 시나리오 실행 ──────────────────────────────────────

    def _process_queue(self):
        try:
            request: FittingRequest = self._request_queue.get_nowait()
        except Exception:
            return

        with self._state_lock:
            if self._state == ScenarioState.IN_PROGRESS:
                self.get_logger().warn(
                    f"시나리오 진행 중 — 요청 무시 (product_id={request.product_id})"
                )
                return
            self._state = ScenarioState.IN_PROGRESS

        self.get_logger().info(
            f"시착 시나리오 시작 | product_id={request.product_id} seat_id={request.seat_id}"
        )

        thread = threading.Thread(
            target=self._run_scenario,
            args=(request,),
            daemon=True,
        )
        thread.start()

    # ── 시나리오 메인 흐름 ────────────────────────────────────────────────────

    def _run_scenario(self, request: FittingRequest):
        try:
            # ① SShopy → FrontJet
            self.get_logger().info("① SShopy → FrontJet 이동")
            if not self._send_sshopy_move("frontjet"):
                raise RuntimeError("SShopy → FrontJet 이동 실패")

            # ② FrontJet 작업 트리거
            self.get_logger().info("② FrontJet Pick & Place 트리거")
            self._frontjet_complete_event.clear()
            self._publish_trigger(self._frontjet_trigger_pub)

            # ③ FrontJet 완료 대기
            if not self._frontjet_complete_event.wait(timeout=ARM_WORK_TIMEOUT_SEC):
                raise RuntimeError("FrontJet 작업 타임아웃")
            self.get_logger().info("③ FrontJet 완료 — SShopy에 load_complete 발행")
            self._publish_bool(self._load_complete_pub)

            # ④ SShopy → WareJet
            self.get_logger().info("④ SShopy → WareJet 이동")
            if not self._send_sshopy_move("warejet"):
                raise RuntimeError("SShopy → WareJet 이동 실패")

            # ⑤ WareJet 작업 트리거
            self.get_logger().info("⑤ WareJet Pick & Unload 트리거")
            self._warejet_complete_event.clear()
            self._publish_trigger(self._warejet_trigger_pub)

            # ⑥ WareJet 완료 대기
            if not self._warejet_complete_event.wait(timeout=ARM_WORK_TIMEOUT_SEC):
                raise RuntimeError("WareJet 작업 타임아웃")
            self.get_logger().info("⑥ WareJet 완료 — SShopy에 warejet_unload_complete 발행")
            self._publish_bool(self._warejet_unload_pub)

            # ⑦ SShopy → 홈(피팅룸) 복귀
            self.get_logger().info("⑦ SShopy → 홈 복귀")
            if not self._send_sshopy_move("home"):
                raise RuntimeError("SShopy 홈 복귀 실패")

            self.get_logger().info(
                f"시착 시나리오 완료 | product_id={request.product_id} seat_id={request.seat_id}"
            )

        except Exception as e:
            self.get_logger().error(f"시나리오 실행 중 오류: {e}")
        finally:
            with self._state_lock:
                self._state = ScenarioState.IDLE

    # ── 헬퍼 ─────────────────────────────────────────────────────────────────

    def _publish_trigger(self, publisher):
        msg = String()
        msg.data = self._sshopy_id
        publisher.publish(msg)

    def _publish_bool(self, publisher):
        msg = Bool()
        msg.data = True
        publisher.publish(msg)

    def _send_sshopy_move(self, target: str) -> bool:
        if target not in SSHOPY_LOCATIONS:
            self.get_logger().error(f"알 수 없는 위치: {target}")
            return False

        self.get_logger().info(f"SShopy 이동 요청 → {target}")

        if not self._sshopy_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error(f"/{self._sshopy_id}/move 서버 연결 실패 (timeout)")
            return False

        loc = SSHOPY_LOCATIONS[target]
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.frame_id = "map"
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = loc["x"]
        goal_msg.pose.pose.position.y = loc["y"]
        goal_msg.pose.pose.orientation.z = loc["z"]
        goal_msg.pose.pose.orientation.w = loc["w"]

        future = self._sshopy_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)

        goal_handle = future.result()
        if not goal_handle or not goal_handle.accepted:
            self.get_logger().error("SShopy Goal 거절됨")
            return False

        self.get_logger().info(f"SShopy Goal 수락됨 ({target}) — 완료 대기 중...")

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=120.0)

        result = result_future.result()
        # status 4 = SUCCEEDED (nav2 기준)
        if result and result.status == 4:
            self.get_logger().info(f"SShopy 이동 완료 (SUCCEEDED) → {target}")
            return True

        self.get_logger().error(
            f"SShopy 이동 실패 → {target} (status={result.status if result else 'None'})"
        )
        return False


# ── FastAPI 앱 ────────────────────────────────────────────────────────────────

def build_app(request_queue: queue.Queue) -> FastAPI:

    @asynccontextmanager
    async def lifespan(app: FastAPI):
        yield

    app = FastAPI(title="Moosinsa Service", lifespan=lifespan)

    @app.post("/fitting-request")
    async def fitting_request(body: FittingRequest):
        request_queue.put_nowait(body)
        return {"status": "accepted", "product_id": body.product_id}

    @app.get("/health")
    async def health():
        return {"status": "ok"}

    return app


# ── 진입점 ────────────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)

    request_queue: queue.Queue = queue.Queue()
    node = OrchestratorNode(request_queue)

    app = build_app(request_queue)

    def run_http():
        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        uvicorn.run(app, host="0.0.0.0", port=8080, log_level="info")

    http_thread = threading.Thread(target=run_http, daemon=True)
    http_thread.start()

    node.get_logger().info("HTTP 서버 시작 (port=8080)")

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
