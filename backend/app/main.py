"""C-1 관제 웹 백엔드 (읽기 전용, 노션 N5 /paving_web).

ROS 2 노드로 /paving/status, /paving/cmd, /dsr01/joint_states 를 받아 브라우저에 전달한다.
화면 파일은 frontend/src 에 있고, 이 서버가 그대로 내려 준다. 명령을 보내는 경로는 없다.

  GET /, /app.js, /style.css  화면 (frontend/src)
  GET /api/snapshot          지금 상태 JSON (W1)
  GET /events                실시간 갱신 SSE (W2 대체: websockets 미설치). 끊기면 브라우저가 다시 연결
  GET /api/results           마지막으로 끝난 작업의 칸별 단차·판정 CSV (?format=json 이면 JSON) (W3)
  GET /api/alarms            알람·사용자 선택 이력 JSON

실행 (ws_cobot1 을 빌드하고 source 한 뒤, paving_hmi.protocol 을 쓴다):
  python3 backend/app/main.py                       # http://<노트북 IP>:8000
  python3 backend/app/main.py --ros-args -p port:=8077 -p host:=127.0.0.1
웹이 끊겨도 작업은 계속된다 (E15).
"""
import csv
import io
import json
import os
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from paving_hmi import protocol as P

LINK_TIMEOUT = 1.0
DEFAULT_STATIC = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "frontend", "src"))
STATIC = {"/": ("index.html", "text/html; charset=utf-8"),
          "/index.html": ("index.html", "text/html; charset=utf-8"),
          "/app.js": ("app.js", "text/javascript; charset=utf-8"),
          "/style.css": ("style.css", "text/css; charset=utf-8")}


class DashNode(Node):
    def __init__(self):
        super().__init__("paving_web")
        self.host = str(self.declare_parameter("host", "0.0.0.0").value)
        self.port = int(self.declare_parameter("port", 8000).value)
        self.static_dir = str(self.declare_parameter("static_dir", DEFAULT_STATIC).value)
        self.create_subscription(String, P.STATUS_TOPIC, self.on_status, 10)
        self.create_subscription(String, P.CMD_TOPIC, self.on_cmd, 10)
        self.create_subscription(JointState, P.JOINT_TOPIC, self.on_joint, 10)
        self.create_subscription(String, P.STOCK_TOPIC, self.on_stock,       # 재고 측정 결과
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.stock_meas, self.stock_time, self.stock_seen = None, 0.0, None
        self.lock = threading.Lock()
        self.status, self.status_time, self.joint_time = None, 0.0, 0.0
        self.events = deque(maxlen=300)      # 알람·상태·사용자 선택 이력
        self.last_alarm_id = None
        self.last_state = None
        self.last_result = None              # 마지막으로 끝난(DONE) 작업 결과
        self.result_time = None

    # ------------------------------------------------------------------ ROS
    def add_event(self, level, text, by_user=False):
        self.events.append({"t": time.strftime("%H:%M:%S"), "level": level, "text": text, "by_user": by_user})

    def on_stock(self, msg):
        try:
            m = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self.lock:
            self.stock_meas, self.stock_time = m, time.time()
            key = (m.get("seq"), m.get("state"))
            if key != self.stock_seen and m.get("seq", 0) > 0:
                self.stock_seen = key
                if m.get("state") == "measuring":
                    self.add_event("INFO", "재고 측정 시작")
                elif m.get("state") == "done":
                    txt = " · ".join(f"{i + 1}번 {'실패' if f else f'{c}개'}"
                                     for i, (c, f) in enumerate(zip(m["counts"], m["failed"])))
                    self.add_event("WARN" if any(m["failed"]) else "INFO",
                                   f"재고 측정 결과: {txt} · 합계 {m['total']}개")

    def on_joint(self, _):
        self.joint_time = time.time()

    def on_cmd(self, msg):
        try:
            c = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        cmd = c.get("cmd")
        if cmd == "heartbeat":
            return
        text = {"action": f"알람 처리: {P.ACTIONS.get(c.get('name'), c.get('name'))}",
                "control": f"수동/속도: {c.get('command')} {c.get('value') or ''}".strip(),
                "plan": f"계획 적용 요청: {P.AREAS.get(c.get('area'), c.get('area'))} {c.get('rows')}x{c.get('cols')}",
                }.get(cmd, cmd)
        with self.lock:
            auto = ("guard_stop", "robot_fault", "robot_error", "robot_disconnected")
            if cmd in auto:
                text = {"guard_stop": "UI 사전 정지", "robot_fault": "두산 안전 정지", "robot_error": "[E08] 두산 오류",
                        "robot_disconnected": "[E09] 로봇 연결 끊김"}[cmd] + (f": {c['msg']}" if c.get("msg") else "")
            self.add_event("ERROR" if cmd in auto[1:] else "WARN" if cmd in ("estop", "action", "guard_stop") else "INFO",
                           text, by_user=cmd not in auto)

    def on_status(self, msg):
        try:
            s = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self.lock:
            self.status, self.status_time = s, time.time()
            a = s.get("alarm")
            if a and a.get("id", a.get("code")) != self.last_alarm_id:
                self.last_alarm_id = a.get("id", a.get("code"))
                e = P.ALARM_E.get(a["code"])
                cell = f" {a['cell']}번 칸" if a.get("cell") and f"{a['cell']}번 칸" not in a["msg"] else ""
                self.add_event("ERROR", f"[{e + ' ' if e else ''}{a['code']}]{cell} {a['msg']}")
            if s["state"] != self.last_state:
                self.last_state = s["state"]
                self.add_event("ERROR" if s["state"] == P.ESTOP else "INFO",
                               f"상태: {P.STATE_TEXT.get(s['state'], s['state'])}")
                if s["state"] == P.DONE:
                    self.last_result = self.results_from(s)
                    self.result_time = time.strftime("%Y-%m-%d %H:%M:%S")

    # ------------------------------------------------------------------ 데이터
    @staticmethod
    def results_from(s):
        plan = s.get("plan")
        if not plan:
            return []
        rows, cols = plan["rows"], plan["cols"]
        areas = P.plan_areas(plan)
        out = []
        for k, idx in enumerate(P.plan_order(plan)):
            a, rest = divmod(idx, rows * cols)
            r, c = divmod(rest, cols)
            j = s["inspect"]["judge"][idx]
            inst = s["place"]["cells"][idx]
            if j == P.J_NONE and inst == P.CELL_SKIP:
                j = P.J_NOT_INST
            out.append({"cell": k + 1, "area": P.AREAS[areas[a]], "row": r + 1, "col": c + 1,
                        "install": ["대기", "작업 중", "완료", "실패", "건너뜀"][inst],
                        "dz_mm": s["inspect"]["dz"][idx], "judge": P.JUDGE_TEXT.get(j, "-"),
                        "by_user": j == P.J_ACCEPT})
        return out

    def snapshot(self):
        with self.lock:
            now = time.time()
            return {"time": time.strftime("%H:%M:%S"), "task_ok": now - self.status_time < LINK_TIMEOUT,
                    "robot_ok": now - self.joint_time < LINK_TIMEOUT, "status": self.status,
                    "hint": P.STATE_HINT.get(self.status["state"], "") if self.status else "",
                    "alarm_e": P.ALARM_E, "events": list(self.events)[-60:],
                    "result_time": self.result_time, "has_result": bool(self.last_result),
                    "stock_meas": self.stock_meas if self.stock_meas and self.stock_meas.get("seq", 0) > 0 else None,
                    "stock_ok": now - self.stock_time < P.STOCK_LINK_TIMEOUT}

    def result_rows(self):
        with self.lock:
            if self.last_result:
                return self.last_result, self.result_time
            return (self.results_from(self.status) if self.status else []), None


def make_handler(node):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *_):
            pass

        def send_body(self, code, ctype, body, extra=None):
            data = body.encode("utf-8") if isinstance(body, str) else body
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            path, _, query = self.path.partition("?")
            if path in STATIC:
                name, ctype = STATIC[path]
                try:
                    with open(os.path.join(node.static_dir, name), "rb") as f:
                        self.send_body(200, ctype, f.read())
                except OSError:
                    self.send_body(404, "text/plain; charset=utf-8", f"화면 파일 없음: {name}")
            elif path == "/api/snapshot":
                self.send_body(200, "application/json; charset=utf-8",
                               json.dumps(node.snapshot(), ensure_ascii=False))
            elif path == "/api/alarms":
                with node.lock:
                    ev = list(node.events)
                self.send_body(200, "application/json; charset=utf-8", json.dumps(ev, ensure_ascii=False))
            elif path == "/api/results":
                rows, t = node.result_rows()
                if "format=json" in query:
                    self.send_body(200, "application/json; charset=utf-8",
                                   json.dumps({"time": t, "rows": rows}, ensure_ascii=False))
                    return
                buf = io.StringIO()
                w = csv.writer(buf)
                w.writerow(["cell", "area", "row", "col", "install", "dz_mm", "judge", "by_user"])
                for r in rows:
                    w.writerow([r["cell"], r["area"], r["row"], r["col"], r["install"],
                                "" if r["dz_mm"] is None else r["dz_mm"], r["judge"], int(r["by_user"])])
                name = "paving_result_" + (t or "live").replace(" ", "_").replace(":", "") + ".csv"
                self.send_body(200, "text/csv; charset=utf-8", "﻿" + buf.getvalue(),
                               {"Content-Disposition": f'attachment; filename="{name}"'})
            elif path == "/events":
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Connection", "keep-alive")
                self.end_headers()
                try:
                    while rclpy.ok():
                        data = json.dumps(node.snapshot(), ensure_ascii=False)
                        self.wfile.write(f"data: {data}\n\n".encode("utf-8"))
                        self.wfile.flush()
                        time.sleep(0.2)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                self.close_connection = True
            else:
                self.send_body(404, "text/plain; charset=utf-8", "없음")

        def do_POST(self):          # 읽기 전용: 명령 경로 없음
            self.send_body(405, "text/plain; charset=utf-8", "읽기 전용 대시보드입니다")

        do_PUT = do_DELETE = do_POST

    return Handler


def main(args=None):
    rclpy.init(args=args)
    node = DashNode()
    httpd = ThreadingHTTPServer((node.host, node.port), make_handler(node))
    httpd.daemon_threads = True
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    node.get_logger().info(f"웹 대시보드: http://{node.host}:{node.port} (읽기 전용), 화면 파일 {node.static_dir}")
    if not os.path.isfile(os.path.join(node.static_dir, "index.html")):
        node.get_logger().error(f"화면 파일(index.html)이 없습니다: {node.static_dir}  (-p static_dir:=<frontend/src 경로>)")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        httpd.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
