#!/usr/bin/env python3
"""
Moosinsa Orchestrator Node
==========================
Main PC에서 실행.

역할:
  1. POST /fitting-request HTTP 수신 (FastAPI)
     { "product_id": "...", "seat_id": "..." }
  2. /sshopy/move Action Goal 전송 (nav2_msgs/NavigateToPose)
  3. SShopy Result 수신 = 시착 전달 완료

흐름:
  HTTP 요청 → asyncio Queue → ROS2 executor → /sshopy/move Goal 전송
  → SShopy 내부에서 FrontJet 신호 처리 → Result 수신 → 완료 로그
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

import uvicorn
from fastapi import FastAPI, HTTPException
from pydantic import BaseModel


# ── 시나리오 상태 ─────────────────────────────────────────────────────────────
class ScenarioState:
    IDLE       = "IDLE"
    IN_PROGRESS = "IN_PROGRESS"


# ── HTTP 요청 모델 ────────────────────────────────────────────────────────────
class FittingRequest(BaseModel):
    product_id: str
    seat_id: str


# ── SShopy 위치 정보 (robot_nodes.py 기존 좌표 그대로 사용) ──────────────────
# TODO(2차): DB 또는 파라미터 서버에서 동적으로 읽어오도록 교체
SSHOPY_LOCATIONS = {
    "frontjet": {
        "x": 1.047697012206532,
        "y": 0.4737226911736648,
        "z": -0.715750014555285,   # orientation.z
        "w": 0.6983565827455981,   # orientation.w
    }
}


# ── Orchestrator ROS2 Node ────────────────────────────────────────────────────
class OrchestratorNode(Node):

    def __init__(self, request_queue: queue.Queue):
        super().__init__("moosinsa_orchestrator_node")

        self._cb_group = ReentrantCallbackGroup()
        self._request_queue = request_queue
        self._state = ScenarioState.IDLE
        self._state_lock = threading.Lock()

        # ── Action Client: /sshopy/move ────────────────────────────────────
        self._sshopy_client = ActionClient(
            self,
            NavigateToPose,
            "/sshopy/move",
            callback_group=self._cb_group,
        )

        # ── 요청 처리 타이머 (100ms 주기로 큐 확인) ───────────────────────
        self._timer = self.create_timer(
            0.1,
            self._process_queue,
            callback_group=self._cb_group,
        )

        self.get_logger().info("Moosinsa Orchestrator 노드 시작")
        self.get_logger().info("  POST /fitting-request 대기 중")
        self.get_logger().info("  /sshopy/move Action Client 준비")

    # ── 큐에서 요청 꺼내 시나리오 실행 ───────────────────────────────────────

    def _process_queue(self):
        try:
            request: FittingRequest = self._request_queue.get_nowait()
        except Exception:
            return  # 큐 비어있음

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
            success = self._send_sshopy_move("frontjet")
            if success:
                self.get_logger().info(
                    f"시착 전달 완료 | product_id={request.product_id} seat_id={request.seat_id}"
                )
            else:
                self.get_logger().error(
                    f"시착 전달 실패 | product_id={request.product_id}"
                )
        except Exception as e:
            self.get_logger().error(f"시나리오 실행 중 오류: {e}")
        finally:
            with self._state_lock:
                self._state = ScenarioState.IDLE

    def _send_sshopy_move(self, target: str) -> bool:
        """SShopy에 이동 Goal 전송 후 Result 대기"""
        if target not in SSHOPY_LOCATIONS:
            self.get_logger().error(f"알 수 없는 위치: {target}")
            return False

        self.get_logger().info(f"SShopy 이동 요청 → {target}")

        if not self._sshopy_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("/sshopy/move 서버 연결 실패 (timeout)")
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

        # 동기식 전송 (별도 스레드에서 실행되므로 블로킹 허용)
        future = self._sshopy_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)

        goal_handle = future.result()
        if not goal_handle or not goal_handle.accepted:
            self.get_logger().error("SShopy Goal 거절됨")
            return False

        self.get_logger().info("SShopy Goal 수락됨 — 완료 대기 중...")

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=120.0)

        result = result_future.result()
        # status 4 = SUCCEEDED (nav2 기준)
        if result and result.status == 4:
            self.get_logger().info("SShopy 이동 완료 (SUCCEEDED)")
            return True

        self.get_logger().error(f"SShopy 이동 실패 (status={result.status if result else 'None'})")
        return False


# ── FastAPI 앱 ────────────────────────────────────────────────────────────────

def build_app(request_queue: asyncio.Queue) -> FastAPI:

    @asynccontextmanager
    async def lifespan(app: FastAPI):
        yield  # 시작/종료 훅 (필요 시 확장)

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

    # ROS2 ↔ FastAPI 간 공유 큐 (thread-safe)
    request_queue: queue.Queue = queue.Queue()

    node = OrchestratorNode(request_queue)

    # FastAPI를 별도 스레드에서 실행
    app = build_app(request_queue)

    def run_http():
        # 새 이벤트 루프를 스레드 안에서 생성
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
