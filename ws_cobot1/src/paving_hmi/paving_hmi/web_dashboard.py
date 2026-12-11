"""보도블럭 시공 웹 대시보드 (읽기 전용, 팀 문서 01. HMI 화면 구성 N5).

/paving/status, /paving/cmd 를 받아 브라우저로 보여 준다. 명령을 보내는 경로는 없다.
  GET /              화면 (U-W1 상태·진행, U-W2 칸 맵·적재 기둥, U-W3 알람·이력, U-W4 결과)
  GET /api/snapshot  지금 상태 JSON (W1)
  GET /events        실시간 갱신 (SSE, 끊기면 브라우저가 알아서 다시 연결) (W2 대체: websockets 미설치)
                     SSE 가 막히는 환경이면 http://<IP>:8000/?poll=1 (0.5초마다 다시 받아오기)
  GET /api/results   마지막으로 끝난 작업의 칸별 단차·판정 CSV (?format=json 이면 JSON) (W3)
  GET /api/alarms    알람·사용자 선택 이력 JSON

웹이 끊겨도 작업은 계속된다 (E15). 파라미터: port (기본 8000), host (기본 0.0.0.0)
"""
import csv
import io
import json
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from paving_hmi import protocol as P

LINK_TIMEOUT = 1.0


class DashNode(Node):
    def __init__(self):
        super().__init__("paving_web")
        self.host = str(self.declare_parameter("host", "0.0.0.0").value)
        self.port = int(self.declare_parameter("port", 8000).value)
        self.create_subscription(String, P.STATUS_TOPIC, self.on_status, 10)
        self.create_subscription(String, P.CMD_TOPIC, self.on_cmd, 10)
        self.create_subscription(JointState, P.JOINT_TOPIC, self.on_joint, 10)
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
                    "result_time": self.result_time, "has_result": bool(self.last_result)}

    def result_rows(self):
        with self.lock:
            if self.last_result:
                return self.last_result, self.result_time
            return (self.results_from(self.status) if self.status else []), None


PAGE = r"""<!DOCTYPE html>
<html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>보도블럭 시공 대시보드</title>
<style>
:root{--g:#28b463;--o:#e67e22;--r:#c0392b;--gr:#d5d8dc;--t:#17202a;--m:#5d6d7e}
*{box-sizing:border-box}body{margin:0;font-family:"Noto Sans CJK KR","Malgun Gothic",sans-serif;background:#eef1f3;color:var(--t)}
header{display:flex;align-items:center;gap:14px;padding:10px 18px;background:#fff;border-bottom:1px solid #d5d8dc;flex-wrap:wrap}
h1{font-size:20px;margin:0}#state{padding:6px 16px;border-radius:8px;font-weight:700;font-size:17px;color:#fff}
.led{display:inline-flex;align-items:center;gap:5px;font-size:13px}.led i{width:12px;height:12px;border-radius:50%;background:#aaa;display:inline-block}
.ro{margin-left:auto;font-size:12px;color:var(--m)}
main{display:grid;grid-template-columns:2fr 1fr;gap:12px;padding:12px}
section{background:#fff;border-radius:10px;padding:12px 14px;box-shadow:0 1px 2px #0001}
h2{font-size:15px;margin:0 0 8px}.hint{color:var(--m);font-size:13px;margin:4px 0 0}
.stages{display:flex;gap:6px;margin:8px 0}.stages div{flex:1;text-align:center;padding:6px 0;border-radius:6px;font-size:13px;font-weight:700}
.bar{height:16px;background:#eaecee;border-radius:8px;overflow:hidden}.bar b{display:block;height:100%;background:var(--g)}
.area{font-size:12px;color:var(--m);margin:8px 0 4px;font-weight:700}
.grid{display:grid;gap:5px}.cell{border:1px solid #909497;border-radius:5px;padding:6px 2px;text-align:center;font-size:12px;min-height:40px;line-height:1.25}
.cell.cur{outline:3px solid #1b4f72}.shift{margin-left:calc(50% / var(--cols))}
.robot{text-align:center;font-size:12px;color:var(--m);margin-top:6px}
.pillars{display:flex;gap:14px;align-items:flex-end;min-height:120px}.pillar{flex:1;text-align:center;font-size:12px}
.stack{display:flex;flex-direction:column-reverse;gap:3px;min-height:80px;justify-content:flex-start;border-bottom:5px solid #aab7b8;padding:0 6px}
.stack span{height:18px;background:var(--g);border-radius:3px}.pillar.cur .stack{outline:2px solid #1b4f72}
#alarm{padding:10px;border-radius:8px;font-size:14px}.ok{background:#d5f5e3;color:#1e8449}.bad{background:#fadbd8;color:#922b21}
#events{max-height:260px;overflow:auto;font-size:12px;font-family:monospace}#events div{padding:1px 0}
.ERROR{color:var(--r)}.WARN{color:#b9770e}
table{border-collapse:collapse;width:100%;font-size:12px}th,td{border-bottom:1px solid #eaecee;padding:3px 4px;text-align:center}
a.btn{display:inline-block;padding:4px 10px;background:#2e86c1;color:#fff;border-radius:6px;text-decoration:none;font-size:13px}
.lg{display:flex;flex-wrap:wrap;gap:4px;font-size:11px;margin-top:6px}.lg span{padding:1px 6px;border-radius:4px}
@media(max-width:900px){main{grid-template-columns:1fr}}
</style></head><body>
<header><h1>보도블럭 자동 시공</h1><span id="state">-</span>
<span class="led"><i id="l_web"></i>웹 연결</span><span class="led"><i id="l_task"></i>작업 노드</span><span class="led"><i id="l_robot"></i>로봇</span>
<span class="ro">읽기 전용 · 갱신 <b id="upd">-</b></span></header>
<main>
<div>
 <section><h2>진행 (U-W1)</h2>
  <div id="action" style="font-weight:700">-</div><p class="hint" id="hint"></p>
  <div class="stages" id="stages"></div>
  <div class="bar"><b id="bar" style="width:0"></b></div>
  <div class="hint" id="prog">-</div>
 </section>
 <section style="margin-top:12px"><h2>칸 맵 (U-W2)</h2>
  <div id="map"><p class="hint">시공 계획 없음</p></div>
  <div class="lg" id="legend"></div>
  <h2 style="margin-top:14px">적재 기둥</h2><div class="pillars" id="pillars"></div><div class="hint" id="stockinfo"></div>
 </section>
 <section style="margin-top:12px"><h2>결과 (U-W4) <a class="btn" href="/api/results" download>CSV 받기</a></h2>
  <div class="hint" id="restime"></div>
  <table><thead><tr><th>칸</th><th>구역</th><th>줄</th><th>열</th><th>설치</th><th>단차 dz (mm)</th><th>판정</th></tr></thead><tbody id="res"></tbody></table>
 </section>
</div>
<div>
 <section><h2>현재 알람 (U-W3)</h2><div id="alarm" class="ok">알람 없음</div></section>
 <section style="margin-top:12px"><h2>로봇</h2><div id="robot" style="font-size:13px;line-height:1.7">-</div></section>
 <section style="margin-top:12px"><h2>알람 · 이벤트 이력</h2><div id="events"></div></section>
</div>
</main>
<script>
const SC={IDLE:["#d5d8dc","#17202a"],READY:["#2e86c1","#fff"],CALIB:["#8e44ad","#fff"],RUNNING:["#28b463","#fff"],
PAUSED:["#d4ac0d","#fff"],ALARM:["#e67e22","#fff"],STOPPED:["#7f8c8d","#fff"],ESTOP:["#c0392b","#fff"],DONE:["#1e8449","#fff"]};
const ST={IDLE:"대기",READY:"준비 완료",CALIB:"기준 측정 중",RUNNING:"자동 운전 중",PAUSED:"일시정지",ALARM:"알람",STOPPED:"정지",ESTOP:"비상정지",DONE:"완료"};
const STAGES=["적재대 확인","바닥 평탄화","블록 설치","단차 검사"];
const STG=[["#eaecee","#5d6d7e"],["#28b463","#fff"],["#abebc6","#1e8449"],["#e67e22","#fff"]];
const CELLC=["#eaecee","#f9e79f","#58d68d","#ec7063","#aab7b8"], CELLT=["대기","작업 중","완료","실패","건너뜀"];
const JC={1:"#58d68d",2:"#ec7063",3:"#d2b4de",4:"#f5cba7",5:"#566573"};
const AREAS={upper:"위쪽 인도",lower:"아래쪽 인도",both:"양쪽 인도"};
const ACT={retry:"재시도",skip:"건너뛰기",stop:"정지",remeasure:"보충 후 재측정",repress:"다시 눌러 넣기",replace:"재설치",accept:"그대로 통과",redo:"재측정",use:"그대로 사용"};
const $=id=>document.getElementById(id), esc=t=>String(t??"").replace(/[&<>]/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;"})[c]);
let live=false,lastMsg=0,lastRes="";
function order(rows,cols,na){const o=[];for(let a=0;a<na;a++)for(let r=0;r<rows;r++){const cs=[...Array(cols).keys()];if(r%2)cs.reverse();cs.forEach(c=>o.push(a*rows*cols+r*cols+c));}return o;}
function led(id,on){$(id).style.background=on?"#28b463":"#c0392b";}
function render(d){
 lastMsg=Date.now(); $("upd").textContent=d.time; led("l_task",d.task_ok); led("l_robot",d.robot_ok);
 const s=d.status;
 if(!s||!d.task_ok){$("state").textContent="작업 노드 연결 없음";$("state").style.background="#7f8c8d";}
 if(!s)return;
 const [bg,fg]=SC[s.state]||["#7f8c8d","#fff"]; $("state").textContent=ST[s.state]||s.state; $("state").style.background=d.task_ok?bg:"#7f8c8d"; $("state").style.color=d.task_ok?fg:"#fff";
 $("action").textContent=s.action||"-"; $("hint").textContent=d.hint||"";
 $("stages").innerHTML=STAGES.map((n,i)=>{const[b,f]=STG[s.stage_st[i]];return `<div style="background:${b};color:${f}">${"①②③④"[i]} ${n}</div>`}).join("")
  +`<div style="background:${s.state=="DONE"?"#1e8449":"#eaecee"};color:${s.state=="DONE"?"#fff":"#5d6d7e"}">완료</div>`;
 const p=s.plan, n=p?s.place.cells.length:0, done=s.ok+s.skip;
 $("bar").style.width=(n?100*done/n:0)+"%";
 $("prog").textContent=p?`${done} / ${n} 칸 · 완료 ${s.ok} · 실패 시도 ${s.fail} · 건너뜀 ${s.skip}`+(s.resume?` · 이어서: ${STAGES[s.resume.stage]}${s.resume.cell?" "+s.resume.cell+"번 칸":""}`:""):"시공 계획 없음";
 // 칸 맵
 if(p){
  const areas=p.area=="both"?["upper","lower"]:[p.area||"upper"], rc=p.rows*p.cols, no={};
  order(p.rows,p.cols,areas.length).forEach((idx,k)=>no[idx]=k+1);
  const insp=s.stage>=3||s.state=="DONE"||s.inspect.judge.some(j=>j>0);
  let h="";
  areas.forEach((a,ai)=>{h+=`<div class="area">${AREAS[a]}</div>`;
   for(let r=0;r<p.rows;r++){h+=`<div class="grid ${p.pattern=="running"&&r%2?"shift":""}" style="--cols:${p.cols};grid-template-columns:repeat(${p.cols},1fr);margin-bottom:5px">`;
    for(let c=0;c<p.cols;c++){const i=ai*rc+r*p.cols+c, st=s.place.cells[i], j=s.inspect.judge[i], dz=s.inspect.dz[i];
     let col=CELLC[st], txt=`${no[i]}<br><small>${CELLT[st]}</small>`;
     if(insp&&j>0){col=JC[j]; txt=`${no[i]}<br><small>${j==5?"미설치":j==4?"측정 실패":(dz==null?"-":(dz>0?"+":"")+dz.toFixed(2))+(j==3?" 통과":"")}</small>`;}
     const cur=i==s.place.current||i==s.inspect.current;
     h+=`<div class="cell ${cur?"cur":""}" style="background:${col};${j==5&&insp?"color:#fff":""}">${txt}</div>`;}
    h+="</div>";}});
  $("map").innerHTML=h+`<div class="robot">▼ 로봇 쪽</div>`;
  $("legend").innerHTML=(insp?[["#58d68d","합격"],["#ec7063","불합격"],["#d2b4de","통과(작업자)"],["#f5cba7","측정 실패"],["#566573","미설치"]]
   :CELLC.map((c,i)=>[c,CELLT[i]])).map(([c,t])=>`<span style="background:${c};${c=="#566573"?"color:#fff":""}">${t}</span>`).join("");
 }else{$("map").innerHTML='<p class="hint">시공 계획 없음</p>';$("legend").innerHTML="";}
 // 적재 기둥
 const k=s.stock; let ph="";
 k.counts.forEach((c,i)=>{const f=(k.failed||[])[i];
  ph+=`<div class="pillar ${i==k.current?"cur":""}"><b>기둥 ${i+1}${i===k.next?" ◀ 다음":""}</b><div class="stack">${"<span></span>".repeat(c||0)}</div>
  <div style="color:${f?"#c0392b":c==null?"#7f8c8d":"#17202a"}">${f?"측정 실패":c==null?"측정 전":c+"개 · "+k.heights[i].toFixed(1)+" mm"}</div></div>`;});
 $("pillars").innerHTML=ph;
 const have=k.counts.reduce((a,c)=>a+(c||0),0), meas=k.counts.some(c=>c!=null);
 $("stockinfo").textContent=meas?`적재 ${have}개 / 필요 ${k.need}개${have<k.need?" ⚠ 부족":""}`:`필요 ${k.need}개 (측정 전)`;
 // 알람
 const a=s.alarm||(s.config_error?{code:"CONFIG_INVALID",msg:s.config_error+" → 파일을 고친 뒤 작업 노드를 다시 실행",actions:[]}:null);
 if(a){const e=d.alarm_e[a.code]; let t=`[${e?e+" ":""}${a.code}]`+(a.cell?` ${a.cell}번 칸`:"");
  if(a.value!=null&&a.limit!=null)t+=a.unit=="개"?` · 보유 ${a.value}개 / 필요 ${a.limit}개`:a.unit=="mm"?` · ${a.value>0?"+":""}${a.value} mm (허용 ±${a.limit} mm)`:` · ${a.value} ${a.unit} (한계 ${a.limit} ${a.unit})`;
  $("alarm").className="bad"; $("alarm").innerHTML=`<b>${esc(t)}</b><br>${esc(a.msg)}<br><small>선택지 (HMI 에서 처리): ${(a.actions||[]).map(x=>ACT[x]||x).join(" · ")}</small>`;}
 else{$("alarm").className="ok";$("alarm").textContent="알람 없음";}
 $("robot").innerHTML=`상태 <b>${esc(s.robot_state)}</b><br>그리퍼 <b>${s.gripper_closed?"닫힘":"열림"}</b> · 속도 <b>${s.speed_pct??"-"} %</b><br>`+
  `힘 <b>${s.force.toFixed(1)} N</b> (경고 ${s.force_warn} / 정지 ${s.force_limit} N) · 툴 높이 ${s.height.toFixed(1)} mm`+
  (s.calib?`<br>바닥 Z ${s.calib.floor_z.toFixed(2)} mm · 블록 두께 ${s.calib.block_t.toFixed(2)} mm`:"<br>기준 미측정");
 $("events").innerHTML=d.events.slice().reverse().map(e=>`<div class="${e.level}">${e.t} ${e.by_user?"[사용자] ":""}${esc(e.text)}</div>`).join("");
 // 결과 (끝났을 때와 처음 한 번만 다시 받음)
 const rk=d.result_time||"live"; if(rk!=lastRes||!d.result_time&&s.state!="IDLE"&&Math.random()<0.1){lastRes=rk;loadResults();}
}
function loadResults(){fetch("/api/results?format=json").then(r=>r.json()).then(r=>{
 $("restime").textContent=r.time?`마지막 완료 작업: ${r.time}`:"아직 끝난 작업 없음 (지금 진행 중인 값)";
 $("res").innerHTML=r.rows.map(x=>`<tr><td>${x.cell}</td><td>${x.area}</td><td>${x.row}</td><td>${x.col}</td><td>${x.install}</td>
 <td>${x.dz_mm==null?"-":x.dz_mm.toFixed(2)}</td><td style="${x.by_user?"font-weight:700;color:#7d3c98":""}">${x.judge}${x.by_user?" ★":""}</td></tr>`).join("");}).catch(()=>{});}
function connect(){const es=new EventSource("/events");
 es.onopen=()=>{live=true};es.onmessage=e=>render(JSON.parse(e.data));es.onerror=()=>{live=false};}
function poll(){fetch("/api/snapshot").then(r=>r.json()).then(d=>{live=true;render(d);}).catch(()=>{live=false;}).finally(()=>setTimeout(poll,500));}
setInterval(()=>led("l_web",live&&Date.now()-lastMsg<2000),500);
// 기본은 SSE(서버가 밀어줌, 끊기면 자동 재연결). 주소 끝에 ?poll=1 이면 0.5초마다 다시 받아오기
if(location.search.includes("poll"))poll();else{fetch("/api/snapshot").then(r=>r.json()).then(render).catch(()=>{});connect();}
</script></body></html>"""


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
            if path == "/":
                self.send_body(200, "text/html; charset=utf-8", PAGE)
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
    node.get_logger().info(f"웹 대시보드: http://{node.host}:{node.port} (읽기 전용)")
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
