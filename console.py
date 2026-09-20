#!/usr/bin/env python3
"""G1 모션 콘솔 — 정책을 골라 Isaac / MuJoCo / 실기에서 재생한다.

색채는 g1_isaac_nav_ws/bridge/desktop/lab_gui.py 와 같은 계열을 쓴다.
어떤 python 으로 띄워도 한글이 나온다 (폰트가 없으면 시스템 python3 로 스스로 재실행).

실행 대상 네 가지 — 무엇이 다른가:
  Isaac Lab   학습했던 그 환경에서 재생한다. 영상이 남는다. 로봇과 무관.
  MuJoCo      실기와 똑같은 코드 경로(관측 조립·관절 재정렬·PD)를 다른 물리엔진에서 돌린다.
              여기서 넘어지면 실기도 넘어진다. 로봇과 무관.
  실기 연결확인 실기 스크립트를 그대로 돌리되 DDS 발행만 하지 않는다. 로봇은 움직이지 않는다.
  실기 발행    로봇이 실제로 움직인다.

안전 설계 (전부 실측 근거):
  * 실기 발행은 두 번 묻는다. 고수준 컨트롤러를 내리면 로봇은 스스로 서지 못한다
    (정책 없이 PD 만으로 4초 유지 → 골반 0.866 → 0.06~0.09 m).
  * 세기 기본 30%. 기본 자세에서 켜면 첫 1초에 토크 한계의 75%·616°/s.
  * 보간 진입을 넣지 않는다(--enter_sec 0). 그 구간은 정책이 꺼져 있어 오히려 넘어진다.
  * 관측 160차원 정책은 실기를 막는다 — world 위치를 요구해 실기에서 만들 수 없다.
  * 정지는 SIGINT(3초 복귀) → 안 죽으면 프로세스 그룹 SIGKILL.
  * 최후 수단은 로봇 전원 차단이다. 이 창이 그걸 대신하지 못한다.
"""
import json
import os
import queue
import signal
import subprocess
import sys
import threading
import time
import tkinter as tk
import pathlib
from pathlib import Path
from tkinter import messagebox

HERE = Path(__file__).resolve().parent
DEPLOY = HERE / "deploy_g1_tracking.py"
WBT = Path.home() / "whole_body_tracking"
LOGS = WBT / "logs/rsl_rl/g1_flat"
ISAACLAB = Path.home() / "IsaacLab/isaaclab.sh"
PY_RT = Path.home() / "miniconda3/envs/g1deploy/bin/python"
PY_ALT = Path.home() / "miniconda3/envs/isaaclab/bin/python"


def ensure_korean_font():
    import tkinter.font as tf
    probe = tk.Tk(); probe.withdraw()
    fams = set(tf.families()); probe.destroy()
    ui = next((c for c in ("Noto Sans CJK KR", "NanumGothic", "Noto Sans KR",
                           "NanumBarunGothic", "Malgun Gothic") if c in fams), None)
    if ui:
        mono = next((c for c in ("Noto Sans Mono CJK KR", "NanumGothicCoding",
                                 "DejaVu Sans Mono") if c in fams), ui)
        return ui, mono
    sysp = "/usr/bin/python3"
    if os.path.realpath(sys.executable) != os.path.realpath(sysp) and os.path.exists(sysp):
        os.execv(sysp, [sysp, os.path.abspath(__file__)] + sys.argv[1:])
    return "Sans", "Sans"


# ── 색 (lab_gui.py 계열) ───────────────────────────────────────────────────
BG     = "#12141a"
SUNK   = "#0e1017"
PANEL  = "#1a1d26"
BTN    = "#212530"
LINE   = "#2e3342"
LINE_H = "#48506a"
FG     = "#e6e9f0"
FG2    = "#9aa3b5"
FG3    = "#5b6376"
BLUE   = "#5aa9ff"
GREEN  = "#48c78e"
AMBER  = "#f5a623"
RED    = "#f14668"
ESTOP  = "#d3123c"


# Jetson 주소를 하드코딩하지 않는다 — 무선은 DHCP 라 재부팅마다 바뀐다
# (2026-09-20 실측: 192.168.50.119 → .118). 마지막으로 성공한 주소를 캐시에 남기고,
# 안 되면 서브넷에서 찾는다. 내부망 인터페이스 이름도 바뀌므로(eth0 → eth1)
# deploy 쪽은 --iface auto 로 주소를 보고 직접 찾는다.
JETSON_USER = "unitree"
JETSON_CACHE = pathlib.Path.home() / ".g1_jetson_ip"
JETSON_HINTS = ["192.168.50.118", "192.168.50.119"]
_SSH_Q = ["-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=no"]


def _ssh_alive(ip, timeout=4):
    """그 주소가 우리 Jetson 인지 키 인증으로 확인한다."""
    try:
        r = subprocess.run(["ssh", *_SSH_Q, "-o", f"ConnectTimeout={timeout}",
                            f"{JETSON_USER}@{ip}", "uname -m"],
                           capture_output=True, text=True, timeout=timeout + 4)
        return r.returncode == 0 and "aarch64" in r.stdout
    except Exception:
        return False


def _subnet_candidates():
    """ARP 캐시에 있는 같은 서브넷 주소들 — ping sweep 보다 훨씬 빠르다."""
    out = []
    try:
        own = subprocess.run(["ip", "-4", "-o", "addr"], capture_output=True,
                             text=True, timeout=4).stdout
        pres = {ln.split()[3].rsplit(".", 1)[0] + "."
                for ln in own.splitlines()
                if len(ln.split()) >= 4 and ln.split()[2] == "inet"
                and not ln.split()[3].startswith("127.")}
        nb = subprocess.run(["ip", "neigh"], capture_output=True,
                            text=True, timeout=4).stdout
        for ln in nb.splitlines():
            f = ln.split()
            if not f or "FAILED" in ln or "INCOMPLETE" in ln:
                continue
            if any(f[0].startswith(pp) for pp in pres):
                out.append(f[0])
    except Exception:
        pass
    return out


_JETSON_IP = None


def jetson_host(rescan=False):
    """Jetson 의 ssh 대상 문자열. 못 찾으면 RuntimeError."""
    global _JETSON_IP
    if _JETSON_IP and not rescan:
        return f"{JETSON_USER}@{_JETSON_IP}"
    cands = []
    try:
        c = JETSON_CACHE.read_text().strip()
        if c:
            cands.append(c)
    except Exception:
        pass
    cands += [h for h in JETSON_HINTS if h not in cands]
    cands += [c for c in _subnet_candidates() if c not in cands]
    for ip in cands:
        if _ssh_alive(ip):
            _JETSON_IP = ip
            try:
                JETSON_CACHE.write_text(ip + "\n")
            except Exception:
                pass
            return f"{JETSON_USER}@{ip}"
    return f"{JETSON_USER}@{cands[0] if cands else JETSON_HINTS[0]}"


# 탐색 실패 시 예외로 GUI 를 깨지 않는다 — 기본 주소를 돌려주고 기존 SSH 실패
# 경로를 타게 한다. 그쪽이 이미 사용자에게 보여줄 메시지를 갖고 있다.
JDIR = "/home/unitree/g1_deploy"      # 실기 실행 파일을 올려둘 원격 디렉토리

# 실기에 필요한 것만 올린다. MuJoCo·torch 는 쓰지 않으므로 Jetson 에 추가 설치가 없다
# (정책은 numpy 로 돌고, torso 회전은 허리 3관절로 직접 계산한다).
SYNC_FILES = ["deploy_g1_tracking.py", "g1_tracking_policy_meta.json"]


def jetson_sync(extra):
    """실기 실행 파일을 Jetson 으로 올린다. 올릴 목록 = 공통 + 선택된 정책·모션."""
    files = [str(HERE / f) for f in SYNC_FILES] + [str(x) for x in extra]
    subprocess.run(["ssh", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=no",
                    "-o", "ConnectTimeout=6", jetson_host(), f"mkdir -p {JDIR}"],
                   capture_output=True, text=True, timeout=25, check=True)
    r = subprocess.run(["scp", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=no",
                        "-o", "ConnectTimeout=6", *files, f"{jetson_host()}:{JDIR}/"],
                       capture_output=True, text=True, timeout=180)
    if r.returncode != 0:
        raise RuntimeError((r.stderr or r.stdout or "scp 실패").strip()[:300])
    return [pathlib.Path(f).name for f in files]

# Jetson 에서 실행할 스크립트. scp 로 남기지 않고 ssh stdin 으로 넘긴다.
G1CTL = r"""
import json, os, signal, sys, time
sys.path.insert(0, "/home/unitree/unitree_sdk2_python")
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
cmd = sys.argv[1] if len(sys.argv) > 1 else "status"
# 인터페이스 이름을 박아두면 안 된다 - 재부팅 때 eth0 에서 eth1 로 옮겨 갔다(실측).
# 로봇 내부망 주소(192.168.123.x)를 가진 인터페이스를 직접 찾는다.
import subprocess as _sp
def _iface():
    try:
        out = _sp.run(["ip", "-4", "-o", "addr"], capture_output=True,
                      text=True, timeout=5).stdout
    except Exception as e:
        print(json.dumps({"error": "ip 명령 실패: %s" % e})); sys.exit(1)
    for ln in out.splitlines():
        f = ln.split()
        if len(f) >= 4 and f[2] == "inet" and f[3].startswith("192.168.123."):
            return f[1]
    print(json.dumps({"error": "로봇 내부망(192.168.123.x) 인터페이스를 찾지 못했다"}))
    sys.exit(1)
_IF = _iface()
ChannelFactoryInitialize(0, _IF)
out = {"cmd": cmd, "iface": _IF}
try:
    msc = MotionSwitcherClient(); msc.SetTimeout(5.0); msc.Init()
    st, res = msc.CheckMode()
    out["mode_name"] = (res or {}).get("name", "") if isinstance(res, dict) else ""
    out["mode_form"] = (res or {}).get("form", "") if isinstance(res, dict) else ""
except Exception as e:
    out["mode_err"] = "%s: %s" % (type(e).__name__, e)
box = {"m": None, "ts": []}
try:
    sub = ChannelSubscriber("rt/lowstate", LowState_)
    sub.Init(lambda m: (box.__setitem__("m", m), box["ts"].append(time.time())), 10)
    t0 = time.time()
    while box["m"] is None and time.time() - t0 < 3.0:
        time.sleep(0.02)
    time.sleep(0.5)
except Exception as e:
    out["state_err"] = "%s: %s" % (type(e).__name__, e)
m = box["m"]
if m is None:
    out["connected"] = False
else:
    ts = box["ts"]; out["connected"] = True
    out["hz"] = round((len(ts)-1)/(ts[-1]-ts[0]), 1) if len(ts) > 1 else 0
    out["mode_machine"] = int(m.mode_machine); out["mode_pr"] = int(m.mode_pr)
    q = [m.motor_state[i].q for i in range(29)]
    tau = [abs(m.motor_state[i].tau_est) for i in range(29)]
    dq = [abs(m.motor_state[i].dq) for i in range(29)]
    out["tau_sum"] = round(sum(tau), 2); out["tau_max"] = round(max(tau), 2)
    out["dq_max"] = round(max(dq), 3)
    out["knee"] = [round(q[3], 3), round(q[9], 3)]
    out["waist_yaw"] = round(q[12], 3)
    out["imu_rpy"] = [round(x, 4) for x in m.imu_state.rpy]
    out["limp"] = bool(out["tau_sum"] < 15.0 and out["dq_max"] < 0.2)
if cmd == "damp":
    try:
        from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
        c = LocoClient(); c.SetTimeout(5.0); c.Init(); c.Damp()
        out["acted"] = "damp"
    except Exception as e:
        out["act_err"] = "%s: %s" % (type(e).__name__, e)
elif cmd.startswith("select:"):
    want = cmd.split(":", 1)[1]
    try:
        code, _ = msc.SelectMode(want)
        out["select_code"] = code
        time.sleep(2.0)
        st, res = msc.CheckMode()
        out["acted"] = "select " + want
        out["mode_after"] = (res or {}).get("name", "") if isinstance(res, dict) else ""
    except Exception as e:
        out["act_err"] = "%s: %s" % (type(e).__name__, e)
elif cmd.startswith("waisttest"):
    # 가장 안전한 저수준 시험: waist_yaw 만 +-3도, 다리·팔은 댐핑(kp=0,kd=2)으로 둔다.
    # 세 가지를 한 번에 본다 — (1) lowcmd 가 먹나 (2) IMU 가 pelvis 인가 torso 인가
    # (3) 발행을 끊으면 로봇이 어떻게 되나(SDK 에 워치독이 없어 미확인이던 것)
    import math
    SECS = float(cmd.split(":")[1]) if ":" in cmd else 3.0
    DEADLINE = SECS + 6.0        # 통신이 끊겨도 이 시간 뒤엔 스스로 풀고 죽는다 (자체 워치독)
    try:
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_
        from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
        from unitree_sdk2py.core.channel import ChannelPublisher
        from unitree_sdk2py.utils.crc import CRC
        if m is None:
            raise RuntimeError("lowstate 가 없어 시작할 수 없다")
        pub = ChannelPublisher("rt/lowcmd", LowCmd_); pub.Init()
        c = unitree_hg_msg_dds__LowCmd_(); crc = CRC()
        WY = 12                                  # SDK 순서의 waist_yaw
        q0 = [m.motor_state[i].q for i in range(29)]
        amp = math.radians(3.0)
        rec = []
        BORN = time.time()
        # 비상정지가 별도 SSH 로 이 PID 에 SIGTERM 을 보낼 수 있게 남긴다.
        # (SSH 를 끊는 것만으로는 원격이 안 죽는다 — pty 가 없으므로 SIGHUP 이 안 온다)
        try:
            open("/tmp/g1ctl.pid", "w").write(str(os.getpid()))
        except Exception:
            pass

        def summarize(rec):
            # 중단되든 완주하든 그때까지 모은 기록으로 같은 지표를 만든다
            if len(rec) < 30:
                return {"n_rec": len(rec)}
            import statistics as st
            tg = [r[0] for r in rec]; ac = [r[1] for r in rec]
            iy = [r[2] for r in rec]; ip = [r[3] for r in rec]
            def A(v): return round(max(v) - min(v), 5)
            def C(a, b):
                ma, mb = st.mean(a), st.mean(b)
                va = sum((x-ma)**2 for x in a) ** 0.5
                vb = sum((x-mb)**2 for x in b) ** 0.5
                if va*vb == 0: return 0.0
                return round(sum((x-ma)*(y-mb) for x, y in zip(a, b))/(va*vb), 3)
            o = {"n_rec": len(rec), "cmd_amp": A(tg), "act_amp": A(ac),
                 "imu_yaw_amp": A(iy), "imu_pitch_amp": A(ip), "corr_yaw": C(ac, iy)}
            o["follow"] = round(A(ac)/A(tg), 3) if A(tg) else 0
            o["lowcmd_works"] = bool(A(ac) > math.radians(0.8))
            o["imu_frame_guess"] = ("torso" if (A(iy) > math.radians(0.8)
                                                and abs(C(ac, iy)) > 0.6) else "pelvis")
            return o

        def damp_out(tag):
            # 관절을 풀고 즉시 죽는다. 시그널·데드라인 어느 경로로도 여기로 온다.
            try:
                for _ in range(30):
                    for i in range(29):
                        mc = c.motor_cmd[i]
                        mc.mode = 1; mc.q = 0.0; mc.dq = 0.0
                        mc.tau = 0.0; mc.kp = 0.0; mc.kd = 2.0
                    c.mode_pr = int(m.mode_pr); c.mode_machine = int(m.mode_machine)
                    c.crc = crc.Crc(c); pub.Write(c)
                    time.sleep(0.002)
            except Exception:
                pass
            o = {"cmd": cmd, "acted": tag, "bailed": True,
                 "connected": True, "mode_name": out.get("mode_name", ""),
                 "mode_machine": out.get("mode_machine"), "mode_pr": out.get("mode_pr"),
                 "hz": out.get("hz"), "tau_sum": out.get("tau_sum"),
                 "knee": out.get("knee"), "waist_yaw": out.get("waist_yaw"),
                 "imu_rpy": out.get("imu_rpy"), "limp": out.get("limp")}
            o.update(summarize(rec))
            print("G1CTL " + json.dumps(o))
            sys.stdout.flush()
            os._exit(0)

        # SSH 가 끊기면 SIGHUP 이 온다 (ssh -tt 로 pty 를 잡아두기 때문).
        # 콘솔의 비상정지는 SSH 를 죽여서 이 경로를 타게 한다.
        for sg in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
            signal.signal(sg, lambda *_: damp_out("estop_damp"))
        def frame(kp_wy, q_wy, kd_all=2.0):
            c.mode_pr = int(m.mode_pr)
            c.mode_machine = int(m.mode_machine)
            for i in range(29):
                mc = c.motor_cmd[i]
                mc.mode = 1; mc.dq = 0.0; mc.tau = 0.0
                if i == WY:
                    mc.q = q_wy; mc.kp = kp_wy; mc.kd = 1.0
                else:
                    mc.q = q0[i]; mc.kp = 0.0; mc.kd = kd_all
            c.crc = crc.Crc(c)
            pub.Write(c)
        # 단계 1: 흔들기 (기본 3초, 콘솔에서 10초로 부른다)
        t0 = time.time()
        while time.time() - t0 < SECS:
            if time.time() - BORN > DEADLINE:
                damp_out("deadline")
            t = time.time() - t0
            tgt = q0[WY] + amp * math.sin(2*math.pi*0.5*t)
            frame(40.0, tgt)
            cur = box["m"]
            if cur is not None:
                rec.append((round(tgt, 5), round(cur.motor_state[WY].q, 5),
                            round(cur.imu_state.rpy[2], 5), round(cur.imu_state.rpy[1], 5)))
            time.sleep(0.002)
        out.update(summarize(rec))
        # 단계 2: 발행 중단 1.5초 — 워치독이 없을 때 실제 거동
        time.sleep(1.5)
        cur = box["m"]
        if cur is not None:
            out["after_stop_tau_sum"] = round(sum(abs(cur.motor_state[i].tau_est) for i in range(29)), 2)
            out["after_stop_waist"] = round(cur.motor_state[WY].q, 5)
            out["after_stop_dq_max"] = round(max(abs(cur.motor_state[i].dq) for i in range(29)), 3)
        # 단계 3: 전체 댐핑으로 마무리
        for _ in range(25):
            for i in range(29):
                mc = c.motor_cmd[i]
                mc.mode = 1; mc.q = 0.0; mc.dq = 0.0; mc.tau = 0.0; mc.kp = 0.0; mc.kd = 2.0
            c.mode_pr = int(m.mode_pr); c.mode_machine = int(m.mode_machine)
            c.crc = crc.Crc(c); pub.Write(c)
            time.sleep(0.002)
        time.sleep(0.3)
        cur = box["m"]
        if cur is not None:
            out["after_damp_tau_sum"] = round(sum(abs(cur.motor_state[i].tau_est) for i in range(29)), 2)
        out["acted"] = "waisttest"
    except Exception as e:
        out["act_err"] = "%s: %s" % (type(e).__name__, e)
elif cmd == "release":
    try:
        msc.ReleaseMode(); time.sleep(1.0)
        st, res = msc.CheckMode()
        out["acted"] = "release"
        out["mode_after"] = (res or {}).get("name", "") if isinstance(res, dict) else ""
    except Exception as e:
        out["act_err"] = "%s: %s" % (type(e).__name__, e)
print("G1CTL " + json.dumps(out))
"""


def jetson_call(sub, timeout=30, hold=None):
    """Jetson 에서 g1ctl 을 돌리고 JSON 을 받는다. 스크립트는 stdin 으로만 넘어간다.

    hold: 콜러가 주는 dict — 여기에 Popen 핸들을 넣어두면 비상정지가 그걸 죽일 수 있다.
    비상정지는 (1) 이 SSH 를 끊고 (2) 별도 SSH 로 원격 PID 에 SIGTERM 을 보낸다.
    원격 스크립트는 SIGTERM 을 받으면 관절을 풀고(kp=0, kd=2) 죽는다."""
    # -tt(pty) 를 주면 안 된다. python3 - 가 대화형 REPL 로 바뀌어 입력이 에코되고
    # 스크립트가 한 줄씩 실행돼 함수 정의·들여쓰기 블록이 깨진다 (실측).
    cmdline = ["ssh", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=no",
               "-o", "ConnectTimeout=6", jetson_host(), f"python3 - {sub}"]
    pr = subprocess.Popen(cmdline, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                          stderr=subprocess.PIPE, text=True)
    if hold is not None:
        hold["proc"] = pr
    try:
        so, se = pr.communicate(input=G1CTL, timeout=timeout)
    except subprocess.TimeoutExpired:
        pr.kill()
        so, se = pr.communicate()
        se = (se or "") + "\n[타임아웃]"
    finally:
        if hold is not None:
            hold["proc"] = None
    for ln in (so or "").splitlines():
        ln = ln.strip()
        if ln.startswith("G1CTL "):
            return json.loads(ln[6:]), se
    return None, (se or so or "응답 없음")


def rrect(cv, x1, y1, x2, y2, r, **kw):
    pts = [x1+r, y1, x2-r, y1, x2, y1, x2, y1+r, x2, y2-r, x2, y2, x2-r, y2,
           x1+r, y2, x1, y2, x1, y2-r, x1, y1+r, x1, y1]
    return cv.create_polygon(pts, smooth=True, **kw)


class Btn(tk.Canvas):
    # 캔버스는 넘치는 글자를 줄이지 않고 **양쪽을 잘라낸다**. 폭을 손으로 적으면
    # 글자를 고칠 때마다 잘린다(실측: "고수준 복귀 (ai → 댐핑)" 과
    # "저수준 안전 시험 (허리 ±3°, 10초)" 가 잘려 있었다).
    # 그래서 적어 준 w 를 최소값으로만 쓰고 실제 글자 폭에 맞춰 늘린다.
    PAD = 30

    def __init__(self, parent, text, cmd, w=220, h=48, size=15, fill=BTN, fg=FG,
                 outline=LINE, bold=True, bg=None, fu="Sans", radius=8):
        self._font = (fu, size, "bold" if bold else "normal")
        self._h, self._radius = h, radius
        w = max(w, self._text_w(text) + self.PAD)
        super().__init__(parent, width=w, height=h, bg=bg or parent["bg"],
                         highlightthickness=0, cursor="hand2")
        self.cmd, self.fill, self.fg, self.outline = cmd, fill, fg, outline
        self.on = True
        self._sh = rrect(self, 1, 1, w-1, h-1, radius, fill=fill, outline=outline, width=1)
        self._tx = self.create_text(w//2, h//2, text=text, fill=fg, font=self._font)
        self.bind("<Button-1>", lambda e: self.cmd() if self.on and self.cmd else None)
        self.bind("<Enter>", lambda e: self.itemconfig(self._sh, outline=LINE_H) if self.on else None)
        self.bind("<Leave>", lambda e: self.itemconfig(self._sh, outline=self.outline) if self.on else None)

    def enable(self, on):
        self.on = on
        self.itemconfig(self._sh, fill=self.fill if on else BTN,
                        outline=self.outline if on else LINE)
        self.itemconfig(self._tx, fill=self.fg if on else FG3)
        self.configure(cursor="hand2" if on else "arrow")

    def _text_w(self, t):
        try:
            import tkinter.font as tkfont
            return tkfont.Font(family=self._font[0], size=self._font[1],
                               weight=self._font[2]).measure(t)
        except Exception:
            # 폰트를 못 재면 글자 수로 어림잡는다 — 한글은 폭이 두 배다.
            n = sum(2 if ord(c) > 0x2000 else 1 for c in t)
            return int(n * self._font[1] * 0.62)

    def set_text(self, t):
        # 글자가 길어지면 캔버스도 넓혀야 한다 — 안 그러면 조용히 잘린다.
        need = self._text_w(t) + self.PAD
        if need > int(self["width"]):
            self.configure(width=need)
            self.coords(self._tx, need // 2, self._h // 2)
            self.delete(self._sh)
            self._sh = rrect(self, 1, 1, need - 1, self._h - 1, self._radius,
                             fill=self.fill, outline=self.outline, width=1)
            self.tag_lower(self._sh, self._tx)
        self.itemconfig(self._tx, text=t)

    def set_fill(self, c, fg=None):
        self.fill = c
        self.itemconfig(self._sh, fill=c)
        if fg:
            self.fg = fg
            self.itemconfig(self._tx, fill=fg)


class Card(tk.Frame):
    """정책·모션을 고르는 칸. 선택되면 왼쪽에 파란 띠가 생긴다."""
    # 제목이 길면 두 줄로 접히면서 아래 설명을 카드 밖으로 밀어낸다(실측:
    # "dance1_subject1" 의 설명이 다음 카드와 겹쳤다). 제목은 한 줄로 줄인다 —
    # 전체 이름은 어차피 catalog.json 에 있다.
    # **글자 수로 자르면 안 된다** — 한글은 폭이 두 배고, 15자 제한은
    # 정확히 15자인 "dance1_subject1" 을 비껴갔다. 실제 렌더 폭으로 판단한다.
    @staticmethod
    def _need_h(title, lines, fu, fm, w):
        try:
            import tkinter.font as tkfont
            ft = tkfont.Font(family=fu, size=13, weight="bold")
            fs = tkfont.Font(family=fm, size=9)
            wrap = w - 34
            nvis = 0
            for ln in lines:
                mw = fs.measure(ln)
                nvis += max(1, -(-mw // wrap))      # 올림 나눗셈 = 접힌 줄 수
            return (9 + ft.metrics("linespace") + 2
                    + nvis * fs.metrics("linespace") + 14)
        except Exception:
            return 58 + 34 * max(1, len(lines))

    @staticmethod
    def _fit(title, font, maxw):
        try:
            import tkinter.font as tkfont
            f = tkfont.Font(family=font[0], size=font[1], weight=font[2])
            if f.measure(title) <= maxw:
                return title
            t = title
            while len(t) > 4 and f.measure(t + "…") > maxw:
                t = t[:-1]
            return t + "…"
        except Exception:
            return title if len(title) <= 14 else title[:13] + "…"

    def __init__(self, parent, title, lines, on_pick, bad=False, fu="Sans", fm="Sans", w=250):
        # 높이를 고정하면 마지막 줄이 조용히 잘린다. 줄 수만 세도 부족하다 —
        # 긴 줄은 wraplength 에서 **접혀서** 실제 줄 수가 늘어난다
        # (실측: "보상 32.8 · body 0.0548" 이 두 줄이 되어 잘렸다).
        # 그래서 폰트 메트릭으로 접힌 뒤의 줄 수와 줄 높이를 직접 잰다.
        h = self._need_h(title, lines, fu, fm, w)
        super().__init__(parent, bg=PANEL, highlightbackground=LINE, highlightthickness=1,
                         cursor="hand2", width=w, height=h)
        self.on_pick, self.bad = on_pick, bad
        self.full_title = title
        title = self._fit(title, (fu, 13, "bold"), w - 34)
        self.bar = tk.Frame(self, bg=PANEL, width=4)
        self.bar.pack(side="left", fill="y")
        body = tk.Frame(self, bg=PANEL); body.pack(side="left", fill="both", expand=True)
        self.body = body
        self.t = tk.Label(body, text=title, bg=PANEL, fg=FG, font=(fu, 13, "bold"),
                          anchor="w", justify="left", wraplength=w-30)
        self.t.pack(anchor="w", padx=11, pady=(9, 2))
        self.subs = []
        for ln in lines:
            l = tk.Label(body, text=ln, bg=PANEL, fg=RED if bad else FG2, font=(fm, 9),
                         anchor="w", justify="left", wraplength=w-30)
            l.pack(anchor="w", padx=11)
            self.subs.append(l)
        tk.Frame(body, bg=PANEL, height=9).pack()
        for wdg in [self, body, self.t] + self.subs:
            wdg.bind("<Button-1>", lambda e: self.on_pick())

    def select(self, on):
        self.bar.configure(bg=BLUE if on else PANEL)
        self.configure(highlightbackground=BLUE if on else LINE, highlightthickness=2 if on else 1)
        self.t.configure(fg=FG if on else FG2)


CATALOG = HERE / "catalog.json"


def load_catalog():
    try:
        return json.loads(CATALOG.read_text())
    except Exception:
        return {"policies": {}, "motions": {}}


def motion_fingerprint(p):
    """파일명이 달라도 같은 모션인지 알아내려고 내용으로 지문을 만든다.
    배포용은 motion_final.npz 로 복사돼 있고 카탈로그에는 원본 이름(zerotwo_twist2.npz)이 적힌다."""
    try:
        import numpy as np
        m = np.load(p)
        j = m["joint_pos"]
        return (int(j.shape[0]), int(j.shape[1]),
                round(float(j[0].sum()), 5), round(float(j[-1].sum()), 5))
    except Exception:
        return None


def _obs_dim_npz(p):
    import numpy as np
    return int(np.load(p)["obs_mean"].shape[0])


def _obs_dim_pt(p):
    """체크포인트에서 관측 차원만 읽는다 — torch 없이 zip 안의 shape 을 뒤지지 않고
    isaaclab python 으로 물어본다(있을 때만)."""
    try:
        r = subprocess.run([str(PY_ALT), "-c",
            "import torch,sys;sd=torch.load(sys.argv[1],map_location='cpu',weights_only=False)"
            "['actor_state_dict'];print(sd['obs_normalizer._mean'].reshape(-1).shape[0])",
            str(p)], capture_output=True, text=True, timeout=90)
        return int(r.stdout.strip())
    except Exception:
        return None


def scan_policies():
    cat = load_catalog().get("policies", {})
    out = []
    for p in sorted(HERE.glob("policy*.npz")):
        d = {"path": p, "kind": "npz", "name": p.name, "dim": None, "bad": False,
             "lines": [], "run": None, "ck": None}
        try:
            d["dim"] = _obs_dim_npz(p)
        except Exception as e:
            d["lines"].append(f"읽기 실패: {e}"); d["bad"] = True
        d["lines"].insert(0, {154: "154차원 · 실기 가능", 160: "160차원 · 실기 불가"}
                          .get(d["dim"], "차원 미확인"))
        if d["dim"] == 160:
            d["bad"] = True
        c = cat.get(p.name, {})
        d["title"] = c.get("title") or p.stem.replace("policy_", "")
        d["cat"] = c
        d["pair"] = c.get("motion")
        if c:
            d["lines"] = [f"{c.get('obs', d['dim'])}차원 · "
                          + ("실기 가능" if c.get("obs", d["dim"]) == 154 else "실기 불가")]
            if c.get("delay"):
                d["lines"].append(f"지연 랜덤화 0~{(c.get('delay_steps') or 0)*20}ms")
            else:
                d["lines"].append("지연 랜덤화 없음")
            bits = []
            if "reward" in c:
                bits.append(f"보상 {c['reward']:.1f}")
            if "body_err" in c:
                bits.append(f"body {c['body_err']:.4f}")
            if bits:
                d["lines"].append(" · ".join(bits))
            if c.get("run"):
                d["lines"].append(c["run"][5:])
        out.append(d)
    # 학습 체크포인트 (Isaac 재생용)
    if LOGS.is_dir():
        for run in sorted(LOGS.iterdir(), reverse=True)[:6]:
            cks = sorted(run.glob("model_*.pt"), key=lambda f: int(f.stem.split("_")[1]))
            if not cks:
                continue
            ck = cks[-1]
            short = run.name[5:].replace("-", "").replace("_", " ")   # 09-20_10-34-53 → 0920 103453
            out.append({"path": ck, "kind": "pt", "pair": None, "cat": {},
                        "name": f"{run.name}/{ck.name}",
                        "title": f"{short}", "dim": None, "bad": False,
                        "run": run.name, "ck": ck.name,
                        "lines": [f"체크포인트 {ck.stem.split('_')[1]}",
                                  f"{ck.stat().st_size/1e6:.0f} MB · Isaac 재생용"]})
    # 좋은 것부터: 실기 가능(154) → 지연 랜덤화 있음 → 최신 run → npz 먼저
    def rank(d):
        c = d.get("cat", {})
        return (0 if d.get("dim") == 154 else 1,
                0 if c.get("delay") else 1,
                -(int(str(c.get("run", "0")).replace("-", "").replace("_", "")[:12] or 0)
                  if c.get("run") else 0),
                0 if d["kind"] == "npz" else 1)
    out.sort(key=rank)
    if out:
        out[0]["recommended"] = True
        out[0]["lines"] = ["★ 권장 — 이걸 쓰세요"] + out[0]["lines"]
    return out


def scan_motions():
    out, meta = [], None
    try:
        meta = json.load(open(HERE / "g1_tracking_policy_meta.json"))
    except Exception:
        pass
    seen = set()
    for p in list(HERE.glob("*.npz")) + list((WBT / "motions").glob("*.npz")):
        if p.name.startswith("policy") or p.name in seen:
            continue
        seen.add(p.name)
        _t = p.stem.replace("motion_", "")
        d = {"path": p, "name": p.name,
             "title": _t if len(_t) <= 18 else _t[:17] + "…", "lines": []}
        try:
            import numpy as np
            m = np.load(p)
            n = m["joint_pos"].shape[0]; fps = int(np.atleast_1d(m["fps"])[0])
            d["lines"].append(f"{n/fps:.1f}s · {n}프레임 · {fps}fps")
            if meta:
                iy = meta["joint_names"].index("waist_yaw_joint")
                ir = meta["joint_names"].index("waist_roll_joint")
                d["lines"].append(f"허리 yaw {np.degrees(np.ptp(m['joint_pos'][:, iy])):.0f}°"
                                  f" · roll {np.degrees(np.ptp(m['joint_pos'][:, ir])):.0f}°")
        except Exception:
            d["lines"].append("(메타 읽기 실패)")
        out.append(d)
    # 이 디렉토리(실기 배포용)를 먼저 보여준다. 학습 모션 디렉토리에는 131초짜리 등
    # 이 정책과 무관한 파일이 섞여 있어 알파벳 순으로 두면 엉뚱한 게 1번이 된다.
    return sorted(out, key=lambda d: (0 if d["path"].parent == HERE else 1, d["name"]))


TARGETS = [
    ("isaac",  "ISAAC LAB",   "학습했던 환경 · 영상 남음 · 로봇 무관"),
    ("mujoco", "MUJOCO",      "실기와 같은 코드 경로 · 물리 검증 · 로봇 무관"),
    ("dry",    "실기 연결확인", "Jetson 에서 실행 · DDS 발행 안 함 · 제어주기 실측"),
    ("real",   "실기 발행",    "로봇이 실제로 움직인다"),
]


class App:
    def __init__(self, root, fu, fm):
        self.root, self.FU, self.FM = root, fu, fm
        self.proc, self.q = None, queue.Queue()
        self.rhold = {"proc": None}      # 진행 중인 Jetson SSH 프로세스
        self.pol_i = self.mot_i = 0
        self.target = "mujoco"
        self.robot = {}

        root.title("G1 모션 콘솔")
        root.configure(bg=BG)
        root.geometry("1760x900+40+40")
        root.minsize(1600, 840)

        self.pols, self.mots = scan_policies(), scan_motions()
        for m in self.mots:
            m["fp"] = motion_fingerprint(m["path"])
        self.fps_by_name = {}
        for src in [WBT / "motions", HERE]:
            if src.is_dir():
                for f in src.glob("*.npz"):
                    if not f.name.startswith("policy"):
                        self.fps_by_name.setdefault(f.name, motion_fingerprint(f))

        pad = tk.Frame(root, bg=BG, padx=20, pady=14); pad.pack(fill="both", expand=True)

        # ── 머리
        top = tk.Frame(pad, bg=BG); top.pack(fill="x")
        tk.Label(top, text="G1 모션 콘솔", bg=BG, fg=FG,
                 font=(fu, 21, "bold")).pack(side="left")
        tk.Label(top, text="   실기는 하네스·매트 위에서만 · 비상정지가 전원 차단을 대신하지 못한다",
                 bg=BG, fg=FG3, font=(fu, 10)).pack(side="left")
        self.pill = tk.Label(top, text="  대기  ", bg=PANEL, fg=FG2,
                             font=(fm, 11, "bold"), padx=12, pady=4)
        self.pill.pack(side="right")
        self.sel = tk.Label(top, text="", bg=BG, fg=BLUE, font=(fm, 11, "bold"))
        self.sel.pack(side="right", padx=12)

        # ── 3열
        main = tk.Frame(pad, bg=BG); main.pack(fill="both", expand=True, pady=(12, 10))
        for c, w in ((0, 300), (1, 300), (2, 380)):
            main.grid_columnconfigure(c, minsize=w, weight=0)
        main.grid_columnconfigure(3, weight=1)
        main.grid_rowconfigure(0, weight=1)

        # 정책
        c0 = self._col(main, 0, "정책", "npz = 실기용 · pt = Isaac 재생")
        self.pol_cards = []
        for idx, pol in enumerate(self.pols[:3]):
            card = Card(c0, pol.get("title", pol["name"]), pol["lines"],
                        lambda idx=idx: self.pick_pol(idx), pol["bad"], fu, fm, w=286)
            card.pack(fill="x", pady=(0, 7)); card.pack_propagate(False)
            self.pol_cards.append(card)

        # 모션
        c1 = self._col(main, 1, "모션", "정책을 고르면 짝이 자동 선택된다")
        self.mot_cards = []
        for idx, mo in enumerate(self.mots[:3]):
            card = Card(c1, mo.get("title", mo["name"]), mo["lines"],
                        lambda idx=idx: self.pick_mot(idx), False, fu, fm, w=286)
            card.pack(fill="x", pady=(0, 7)); card.pack_propagate(False)
            self.mot_cards.append(card)

        # 로봇
        c2 = self._col(main, 2, "로봇", f"{JETSON_USER}@자동탐색")
        box = tk.Frame(c2, bg=PANEL, highlightbackground=LINE, highlightthickness=1)
        box.pack(fill="x")
        self.rlab = {}
        for key, name in (("conn", "연결"), ("mode", "고수준 모드"),
                          ("mm", "mode_machine"), ("pr", "발목 모드"),
                          ("tau", "토크 합"), ("pose", "무릎 / 허리"),
                          ("imu", "IMU rpy")):
            r = tk.Frame(box, bg=PANEL); r.pack(fill="x", padx=12, pady=2)
            tk.Label(r, text=name, bg=PANEL, fg=FG3, font=(fu, 10),
                     width=14, anchor="w").pack(side="left")
            v = tk.Label(r, text="—", bg=PANEL, fg=FG2, font=(fm, 10, "bold"), anchor="w")
            v.pack(side="left")
            self.rlab[key] = v
        tk.Frame(box, bg=PANEL, height=6).pack()

        rb = tk.Frame(c2, bg=BG); rb.pack(fill="x", pady=(8, 0))
        self.b_probe = Btn(rb, "상태 읽기", self.robot_status, w=116, h=46, size=12,
                           fill=BTN, bg=BG, fu=fu)
        self.b_probe.pack(side="left", padx=(0, 5))
        self.b_damp = Btn(rb, "댐핑", self.robot_damp, w=112, h=46, size=13,
                          fill=GREEN, fg="#04231a", outline=GREEN, bg=BG, fu=fu)
        self.b_damp.pack(side="left", padx=(0, 5))
        self.b_rd = Btn(rb, "R&D 진입", self.robot_release, w=132, h=46, size=12,
                        fill=BTN, fg=RED, outline=RED, bg=BG, fu=fu)
        self.b_rd.pack(side="left")

        rb2 = tk.Frame(c2, bg=BG); rb2.pack(fill="x", pady=(5, 0))
        self.b_up = Btn(rb2, "고수준 복귀 (ai → 댐핑)", self.robot_restore, w=240, h=46,
                        size=12, fill=BTN, fg=BLUE, outline=BLUE, bg=BG, fu=fu)
        self.b_up.pack(side="left", padx=(0, 5))
        self.b_reboot_hint = Btn(rb2, "안 되면?", self.reboot_hint, w=113, h=46, size=11,
                                 fill=BTN, bg=BG, fu=fu)
        self.b_reboot_hint.pack(side="left")
        rb3 = tk.Frame(c2, bg=BG); rb3.pack(fill="x", pady=(5, 0))
        self.b_wt = Btn(rb3, "저수준 안전 시험 (허리 ±3°, 10초)", self.robot_waisttest,
                        w=358, h=46, size=12, fill=BTN, fg=AMBER, outline=AMBER, bg=BG, fu=fu)
        self.b_wt.pack(side="left")

        tk.Label(c2, text="R&D 진입 = 고수준 해제. 그 상태에서는 Damp 가 안 먹으므로\n"
                          "댐핑으로 돌아가려면 '고수준 복귀' 를 써야 한다.",
                 bg=BG, fg=FG3, font=(fu, 9), wraplength=370,
                 justify="left").pack(anchor="w", pady=(6, 0))

        # ── 실행 조건 (전폭)
        mid = tk.Frame(pad, bg=PANEL, highlightbackground=LINE, highlightthickness=1)
        mid.pack(fill="x")
        tr = tk.Frame(mid, bg=PANEL); tr.pack(fill="x", padx=12, pady=(10, 4))
        tk.Label(tr, text="어디서", bg=PANEL, fg=FG2, font=(fu, 12, "bold"),
                 width=7, anchor="w").pack(side="left")
        self.tbtn = {}
        for key, name, desc in TARGETS:
            col = tk.Frame(tr, bg=PANEL); col.pack(side="left", padx=(0, 8))
            b = Btn(col, name, lambda k=key: self.pick_target(k), w=232, h=44, size=13,
                    fill=BTN, bg=PANEL, fu=fu)
            b.pack()
            tk.Label(col, text=desc, bg=PANEL, fg=FG3, font=(fu, 9),
                     wraplength=232, justify="left", anchor="w").pack(anchor="w")
            self.tbtn[key] = b

        og = tk.Frame(mid, bg=PANEL); og.pack(fill="x", padx=12, pady=(6, 10))
        tk.Label(og, text="동작 세기", bg=PANEL, fg=FG2, font=(fu, 12, "bold"),
                 width=9, anchor="w").pack(side="left")
        # 참조 모션의 진폭을 줄인다 (--motion_scale). 정책 액션 배율(--gain_ramp)은
        # 1.0 에 고정한다 — 그쪽을 낮추면 균형 보정까지 깎여 0.2~0.5 에서 전부 주저앉는다
        # (sim2sim 실측, 시작 자세 무관).
        # 기본값은 1.00 이다. 참조를 줄이면 넘어지지는 않지만 정책이 학습 분포 밖 자세를
        # 만들려 애쓰면서 유지 구간 토크가 15% → 41%(최대 84%)로 오른다. 5분 유지에서
        # 과열 위험이 생기므로 "약하게 시작"은 이 정책에 성립하지 않는다.
        # 0.00 은 "춤 없이 제자리 서 있기" 시험용이다(유지 토크 34%, 오래 두지 말 것).
        self.gain = tk.DoubleVar(value=1.00)
        tk.Scale(og, from_=0.0, to=1.0, resolution=0.05, orient="horizontal",
                 variable=self.gain, bg=PANEL, fg=FG, troughcolor=SUNK,
                 highlightthickness=0, length=400, width=15, sliderlength=36,
                 font=(fm, 10), activebackground=BLUE, borderwidth=0).pack(side="left")
        tk.Label(og, text="1.00 권장 (원본) · 0 은 제자리 서기\n낮추면 유지 토크가 오른다",
                 bg=PANEL, fg=FG3, font=(fu, 9), justify="left").pack(side="left", padx=10)
        tk.Label(og, text="IMU", bg=PANEL, fg=FG2, font=(fu, 12, "bold")).pack(side="left", padx=(24, 4))
        self.imu = tk.StringVar(value="pelvis")
        for v in ("pelvis", "torso"):
            tk.Radiobutton(og, text=v, variable=self.imu, value=v, bg=PANEL, fg=FG,
                           selectcolor=SUNK, activebackground=PANEL, activeforeground=FG,
                           font=(fm, 11)).pack(side="left", padx=3)
        tk.Label(og, text="허리만 돌려 IMU yaw 가 변하면 torso", bg=PANEL, fg=FG3,
                 font=(fu, 9)).pack(side="left", padx=8)
        self.show = tk.BooleanVar(value=True)
        tk.Checkbutton(og, text="화면 보기", variable=self.show, bg=PANEL, fg=FG,
                       selectcolor=SUNK, activebackground=PANEL, activeforeground=FG,
                       font=(fu, 11, "bold")).pack(side="right")

        # ── 실행 버튼 + 로그 (좌우)
        bot = tk.Frame(pad, bg=BG); bot.pack(fill="both", expand=True, pady=(10, 0))
        left = tk.Frame(bot, bg=BG); left.pack(side="left", fill="y")
        self.b_play = Btn(left, "▶  재생", self.run, w=300, h=64, size=19,
                          fill=BLUE, fg="#07203c", outline=BLUE, bg=BG, fu=fu, radius=9)
        self.b_play.pack(pady=(0, 7))
        r2 = tk.Frame(left, bg=BG); r2.pack()
        self.b_stop = Btn(r2, "■ 정지", self.stop, w=142, h=56, size=15,
                          fill=AMBER, fg="#2a1c00", outline=AMBER, bg=BG, fu=fu, radius=9)
        self.b_stop.pack(side="left", padx=(0, 8)); self.b_stop.enable(False)
        self.b_clean = Btn(r2, "정리", self.cleanup, w=142, h=56, size=14,
                           fill=BTN, bg=BG, fu=fu, radius=9)
        self.b_clean.pack(side="left")
        self.b_estop = Btn(left, "비 상 정 지", self.estop, w=300, h=62, size=18,
                           fill=ESTOP, fg="#ffffff", outline=ESTOP, bg=BG, fu=fu, radius=9)
        self.b_estop.pack(pady=(8, 0))

        self.txt = tk.Text(bot, bg=SUNK, fg=FG2, font=(fm, 9), relief="flat", wrap="word",
                           highlightbackground=LINE, highlightthickness=1,
                           padx=10, pady=8, insertbackground=FG)
        self.txt.pack(side="left", fill="both", expand=True, padx=(14, 0))

        self.pick_pol(0); self.pick_mot(0); self.pick_target("mujoco")
        root.bind("<Escape>", lambda e: self.estop())
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        root.after(120, self._drain)

    def _col(self, parent, c, title, note):
        f = tk.Frame(parent, bg=BG)
        f.grid(row=0, column=c, sticky="nsew", padx=(0, 14))
        h = tk.Frame(f, bg=BG); h.pack(fill="x", pady=(0, 6))
        tk.Label(h, text=title, bg=BG, fg=FG, font=(self.FU, 14, "bold")).pack(side="left")
        tk.Label(h, text="  " + note, bg=BG, fg=FG3,
                 font=(self.FU, 9), wraplength=210, justify="left").pack(side="left")
        return f

    # ── 로봇
    def _robot_busy(self, on):
        for b in (self.b_probe, self.b_damp, self.b_rd, self.b_up, self.b_wt):
            b.enable(not on)

    def _robot_run(self, sub, after=None):
        self._robot_busy(True)
        self.log(f"[로봇] {sub} …")
        def work():
            try:
                d, err = jetson_call(sub, timeout=45, hold=self.rhold)
            except Exception as e:
                d, err = None, f"{type(e).__name__}: {e}"
            self.root.after(0, lambda: self._robot_done(d, err, after))
        threading.Thread(target=work, daemon=True).start()

    def _robot_done(self, d, err, after):
        self._robot_busy(False)
        if d is None:
            self.log(f"[로봇] 실패: {(err or '').strip()[:300]}")
            self.rlab["conn"].configure(text="응답 없음", fg=RED)
            return
        self.robot = d
        conn = d.get("connected")
        if d.get("bailed"):
            self.rlab["conn"].configure(text=f"중단됨  {d.get('hz','?')} Hz", fg=AMBER)
        else:
            self.rlab["conn"].configure(text=f"{'OK' if conn else '끊김'}  {d.get('hz','?')} Hz",
                                        fg=GREEN if conn else RED)
        mn = d.get("mode_name", "")
        self.rlab["mode"].configure(
            text=(mn or "(비어 있음 = R&D)") + f"  form {d.get('mode_form','?')}",
            fg=AMBER if mn else GREEN)
        self.rlab["mm"].configure(text=str(d.get("mode_machine", "—")), fg=FG2)
        pr = d.get("mode_pr")
        self.rlab["pr"].configure(
            text=("PR (정책과 일치)" if pr == 0 else f"AB ({pr}) — 정책과 다름") if pr is not None else "—",
            fg=GREEN if pr == 0 else RED if pr is not None else FG2)
        ts = d.get("tau_sum")
        self.rlab["tau"].configure(
            text=f"{ts} Nm  " + ("늘어짐" if d.get("limp") else "힘 쓰는 중") if ts is not None else "—",
            fg=GREEN if d.get("limp") else AMBER)
        kn = d.get("knee"); wy = d.get("waist_yaw")
        self.rlab["pose"].configure(
            text=f"{kn[0]:+.2f} {kn[1]:+.2f}  /  {wy:+.3f}" if kn else "—", fg=FG2)
        rpy = d.get("imu_rpy")
        self.rlab["imu"].configure(
            text=" ".join(f"{x:+.3f}" for x in rpy) if rpy else "—", fg=FG2)
        if d.get("acted"):
            self.log(f"[로봇] {d['acted']} 전송됨" +
                     (f" → 모드 {d.get('mode_after','?')!r}" if "mode_after" in d else ""))
        if d.get("act_err"):
            self.log(f"[로봇] 명령 실패: {d['act_err']}")
        if after:
            after(d)

    def robot_status(self):
        self._robot_run("status")

    def robot_damp(self):
        if not messagebox.askyesno("댐핑 모드",
                "로봇을 댐핑 모드(FSM 1)로 보낸다.\n\n"
                "관절이 점성 감쇠만 걸린 부드러운 상태가 된다.\n"
                "서 있는 상태라면 주저앉을 수 있다 — 매달려 있거나 받쳐져 있는지 확인하라.\n\n"
                "보낼까?"):
            return
        self._robot_run("damp")

    def robot_restore(self):
        """R&D 에서 빠져나온다. SelectMode 로 loco 를 되살린 뒤 Damp 로 부드럽게 만든다.
        SelectMode 는 로봇이 자세를 잡으려 움찔할 수 있는 명령이다."""
        if not messagebox.askyesno("고수준 복귀",
                "고수준 모드(ai)를 되살린 뒤 댐핑으로 보낸다.\n\n"
                "loco 가 올라오는 순간 로봇이 자세를 잡으려 움찔할 수 있다.\n"
                "매달려 있거나 받쳐져 있는지 확인하라.\n\n"
                "ai → normal → advanced 를 순서대로 시도하고,\n"
                "올라오면 곧바로 Damp 를 보낸다.\n\n진행할까?"):
            return
        self._robot_busy(True)
        self.log("[로봇] 고수준 복귀 시도 …")
        def work():
            msgs = []
            got = None
            for nm in ("ai", "normal", "advanced"):
                try:
                    d, err = jetson_call(f"select:{nm}", timeout=40)
                except Exception as e:
                    d, err = None, f"{type(e).__name__}: {e}"
                if d is None:
                    msgs.append(f"  {nm}: 통신 실패 {(err or '').strip()[:120]}")
                    continue
                msgs.append(f"  {nm}: code={d.get('select_code')} → 모드 {d.get('mode_after','')!r}")
                if d.get("mode_after"):
                    got = d
                    break
            if got is not None:
                try:
                    d2, _ = jetson_call("damp", timeout=40)
                    msgs.append(f"  damp → {d2.get('acted') if d2 else '실패'}")
                    got = d2 or got
                except Exception as e:
                    msgs.append(f"  damp 실패: {e}")
            else:
                msgs.append("  세 이름 모두 실패 — 로봇 전원 재부팅이 필요할 수 있다")
            self.root.after(0, lambda: (self.log("\n".join(msgs)),
                                        self._robot_done(got, None, None) if got
                                        else self._robot_busy(False)))
        threading.Thread(target=work, daemon=True).start()

    def robot_waisttest(self):
        """저수준 발행이 실제로 먹는지 + IMU 프레임 + 발행 중단 시 거동을 한 번에 본다.
        허리 한 관절만 ±3°, 다리·팔은 kp=0·kd=2(댐핑)으로 둔다. 매달린 상태에서 가장 안전한 시험."""
        r = self.robot
        if r.get("mode_name"):
            messagebox.showwarning("먼저 R&D 진입",
                f"지금 고수준 모드({r['mode_name']})다.\n\n"
                "저수준 명령이 먹지 않으므로 먼저 'R&D 진입' 을 해야 한다.\n"
                "'상태 읽기' 로 name 이 비었는지 확인하라.")
            return
        if not messagebox.askyesno("저수준 안전 시험",
                "로봇에 실제로 저수준 명령을 보낸다.\n\n"
                "· 허리(waist_yaw) 한 관절만 ±3° 로 3초간 흔든다\n"
                "· 다리·팔은 kp=0, kd=2 (댐핑) 으로 둬서 힘을 쓰지 않는다\n"
                "· 그 뒤 발행을 1.5초 끊어 로봇이 어떻게 되는지 관찰한다\n"
                "· 마지막에 전체 댐핑으로 풀고 끝낸다\n\n"
                "매달려 있는지 확인했는가?"):
            return
        self._robot_run("waisttest:10", after=self._waist_report)

    def _waist_report(self, d):
        self.log("── 저수준 안전 시험 결과 ──")
        if d.get("act_err"):
            self.log(f"  실패: {d['act_err']}")
            return
        if d.get("bailed"):
            self.log(f"  (비상정지로 중단됨 — 그때까지 모은 {d.get('n_rec', 0)}표본으로 계산)")
        if d.get("n_rec", 0) < 30:
            self.log(f"  표본 {d.get('n_rec', 0)}개 — 너무 적어 판정 불가. "
                     f"비상정지를 누르지 말고 10초를 완주시켜야 한다")
            return
        works = d.get("lowcmd_works")
        self.log(f"  lowcmd 먹힘      {'예' if works else '아니오'}   "
                 f"명령 {d.get('cmd_amp')} rad → 실제 {d.get('act_amp')} rad "
                 f"(추종 {d.get('follow')})")
        self.log(f"  IMU yaw 진폭     {d.get('imu_yaw_amp')} rad   상관 {d.get('corr_yaw')}")
        self.log(f"  → IMU 프레임 추정  {d.get('imu_frame_guess')}   "
                 f"(허리를 돌렸을 때 IMU yaw 가 따라 움직이면 torso)")
        self.log(f"  발행 중단 1.5초 후: 토크합 {d.get('after_stop_tau_sum')} Nm  "
                 f"허리 {d.get('after_stop_waist')} rad  속도최대 {d.get('after_stop_dq_max')}")
        self.log(f"  전체 댐핑 후:      토크합 {d.get('after_damp_tau_sum')} Nm")
        g = d.get("imu_frame_guess")
        if g:
            self.imu.set(g)
            self.log(f"  IMU 설정을 '{g}' 로 맞췄다")

    def reboot_hint(self):
        messagebox.showinfo("고수준 모드가 안 올라올 때",
            "순서대로 해보라.\n\n"
            "1. '상태 읽기' 로 지금 모드를 확인한다\n"
            "   name 이 비어 있으면 R&D, 값이 있으면 고수준이 살아 있다\n\n"
            "2. '고수준 복귀' 를 누른다 (ai → normal → advanced 순서로 시도)\n\n"
            "3. 그래도 안 되면 로봇 전원을 껐다 켠다.\n"
            "   제어보드의 loco 서비스가 죽은 경우 SelectMode 로는 되살지 않는다.\n"
            "   매달려 있으면 재부팅이 가장 확실하고 안전하다.\n\n"
            "참고: form 값은 모드와 무관하게 '0' 으로 관측됐다.\n"
            "개발/R&D 여부는 name 이 비었는지로 판정한다.")

    def robot_release(self):
        if not messagebox.askyesno("R&D 진입 — 1/2",
                "고수준 컨트롤러를 내린다 (ReleaseMode).\n\n"
                "이 순간부터 로봇은 스스로 서지 못한다.\n"
                "정책을 켜기 전까지 붙잡아주는 것이 아무것도 없다.\n\n"
                "하네스로 매달려 있는가?"):
            return
        if not messagebox.askyesno("R&D 진입 — 2/2",
                "정말 진행할까?\n\n되돌리려면 '댐핑 모드' 를 누르면 된다."):
            return
        self._robot_run("release")


    # ── 선택
    def pick_pol(self, i):
        if self.proc or not self.pol_cards:
            return
        self.pol_i = i
        for k, c in enumerate(self.pol_cards):
            c.select(k == i)
        # 카탈로그에 적힌 짝 모션을 자동으로 고른다 (파일명이 달라도 내용 지문으로 찾는다)
        pair = self.pols[i].get("pair")
        if pair:
            want = self.fps_by_name.get(pair)
            for k, m in enumerate(self.mots):
                if k >= len(self.mot_cards):
                    break
                if m["name"] == pair or (want and m.get("fp") == want):
                    self.pick_mot(k)
                    break
        self._sync()

    def pick_mot(self, i):
        if self.proc or not self.mot_cards:
            return
        self.mot_i = i
        for k, c in enumerate(self.mot_cards):
            c.select(k == i)

    def pick_target(self, k):
        if self.proc:
            return
        self.target = k
        for key, b in self.tbtn.items():
            sel = key == k
            if key == "real":
                b.set_fill(RED if sel else BTN, "#ffffff" if sel else FG)
            else:
                b.set_fill(BLUE if sel else BTN, "#07203c" if sel else FG)
            b.outline = (RED if key == "real" else BLUE) if sel else LINE
            b.itemconfig(b._sh, outline=b.outline)
        self._sync()

    def _sync(self):
        """정책 종류와 실행 대상이 맞물리는지 표시."""
        p = self.pols[self.pol_i] if self.pols else None
        if not p:
            return
        ok = True
        why = ""
        self.show_note = getattr(self, "show_note", None)
        if self.target == "isaac" and p["kind"] != "pt":
            ok, why = False, "Isaac 재생은 학습 체크포인트(pt)가 필요하다"
        if self.target in ("dry", "real") and p["dim"] == 160:
            ok, why = False, "160차원 정책은 실기 불가 (world 위치 요구)"
        m = self.mots[self.mot_i] if self.mots else None
        self.sel.configure(text=f"{p.get('title', p['name'])}  ◂▸  {m.get('title', m['name']) if m else '-'}")
        # 학습에 쓴 모션과 다른 걸 고르면 알려준다 — 정책은 그 모션에 특화돼 있다
        pair = p.get("pair")
        if ok and pair and m is not None:
            want = self.fps_by_name.get(pair)
            if not (m["name"] == pair or (want and m.get("fp") == want)):
                why = f"이 정책은 {pair} 로 학습했다 — 다른 모션은 잘 안 될 수 있다"
        self.b_play.enable(ok)
        self.b_play.set_text("▶  재생" if ok else "재생 불가")
        if why:
            self.pill.configure(text=f"  {why}  ", fg=AMBER)
        else:
            self.pill.configure(text="  대기  ", fg=FG2)

    def log(self, s):
        self.txt.insert("end", s + "\n"); self.txt.see("end")

    def _drain(self):
        try:
            while True:
                ln = self.q.get_nowait()
                self.log(ln)
                # deploy 가 유지 모드에 들어가면 알려준다 — 로봇이 서 있는 상태다
                if ln.startswith("유지 —"):
                    self.pill.configure(text="  유지 중 (서 있음)  ", fg=GREEN)
                elif ln.startswith("관절을 풀었다"):
                    self.pill.configure(text="  풀림 — 주저앉음  ", fg=AMBER)
        except queue.Empty:
            pass
        if self.proc and self.proc.poll() is not None:
            self.log(f"[끝] 종료 코드 {self.proc.returncode}")
            self.proc = None
            self._running(False)
        self.root.after(120, self._drain)

    def _running(self, on):
        self.b_stop.enable(on)
        if on:
            self.b_play.enable(False)
            self.pill.configure(text="  재생 중  ", fg=GREEN)
        else:
            self.pill.configure(text="  대기  ", fg=FG2)
            self._sync()

    # ── 실행
    def run(self):
        if self.proc or not self.pols or not self.mots:
            return
        pol, mot = self.pols[self.pol_i], self.mots[self.mot_i]
        t = self.target

        if t == "real":
            if not messagebox.askyesno("실기 발행 — 1/2",
                    "로봇이 실제로 움직인다.\n\n"
                    "· 하네스로 매달려 있는가\n· 매트가 깔려 있는가\n"
                    "· 주변 2 m 에 사람·물건이 없는가\n· 전원 차단 스위치가 손에 닿는가\n\n"
                    "고수준 컨트롤러를 내리면 로봇은 스스로 서지 못한다.\n계속할까?"):
                return
            if not messagebox.askyesno("실기 발행 — 2/2",
                    f"동작 세기 {self.gain.get():.0%} (참조 진폭) · IMU {self.imu.get()}\n"
                    f"{pol['name']}\n{mot['name']}\n\n"
                    "IMU 프레임이 틀리면 관측이 통째로 어긋난다.\n정말 발행할까?"):
                return

        if t == "isaac":
            task = ("Tracking-Flat-G1-v0" if pol["dim"] == 160
                    else "Tracking-Flat-G1-Wo-State-Estimation-v0")
            cmd = [str(ISAACLAB), "-p", "scripts/rsl_rl/play.py", f"--task={task}",
                   "--motion_file", str(mot["path"]), "--load_run", pol["run"],
                   "--checkpoint", pol["ck"], "--num_envs", "2",
                   "--video", "--video_length", "700"]
            if not self.show.get():
                cmd.append("--headless")     # 화면 없이 계산만 — 영상 파일은 그대로 남는다
            cwd = str(WBT)
        elif t in ("real", "dry"):
            # 실기와 연결확인 둘 다 Jetson 에서 돌아야 한다. 데스크탑은 로봇 내부망(192.168.123.x)에
            # 없어서 DDS 가 닿지 않는다. 파일을 올리고 원격에서 실행한다.
            try:
                self.log("[동기화] Jetson 으로 파일 전송 중 …")
                names = jetson_sync([pol["path"], mot["path"]])
                self.log("[동기화] 완료: " + ", ".join(names))
            except Exception as e:
                messagebox.showerror("Jetson 동기화 실패",
                    f"{e}\n\nSSH 키 인증과 네트워크를 확인하라 "
                    f"(탐색된 주소: {_JETSON_IP or '없음'}).")
                return
            base = (f"python3 deploy_g1_tracking.py"
                    f" --policy {pathlib.Path(pol['path']).name}"
                    f" --motion {pathlib.Path(mot['path']).name}"
                    f" --meta g1_tracking_policy_meta.json"
                    f" --iface auto"     # 이름은 재부팅 때 바뀐다 (eth0 → eth1 실측)
                    f" --motion_scale {self.gain.get():.2f}"
                    f" --imu_frame {self.imu.get()}"
                    f" --enter_sec 0")
            if t == "real":
                # 시계열 로그를 Jetson 에 남긴다 — 요약만으로는 사후 분석이 안 된다.
                remote = (f"cd {JDIR} && {base} --arm"
                          f" --log_csv /home/unitree/g1_deploy/run_$(date +%Y%m%d_%H%M%S).csv")
            else:
                # 연결확인은 두 단계다. dry-run 은 DDS 를 아예 열지 않으므로 인터페이스가
                # 맞는지·lowstate 가 오는지를 검증하지 못한다 — probe 가 그걸 본다.
                # probe 가 실패하면 && 가 끊어서 dry-run 으로 넘어가지 않는다.
                remote = (f"cd {JDIR} && {base} --probe 5"
                          f" && echo && echo '--- 이어서 추론 경로(dry-run) ---'"
                          f" && {base} --hold_sec 0")
            cmd = ["ssh", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=no",
                   "-o", "ConnectTimeout=6", jetson_host(), remote]
            cwd = str(HERE)
        else:
            py = PY_RT if pol["kind"] == "npz" else PY_ALT
            cmd = [str(py), str(DEPLOY), "--policy", str(pol["path"]),
                   "--motion", str(mot["path"]), "--motion_scale", f"{self.gain.get():.2f}",
                   "--imu_frame", self.imu.get(), "--enter_sec", "0"]
            if t == "mujoco":
                cmd += ["--backend", "mujoco", "--start_pose", "default"]
                if self.show.get():
                    cmd.append("--viewer")   # MuJoCo 실시간 뷰어 창
            cwd = str(HERE)

        env = dict(os.environ)
        for k in ("PYTHONPATH", "CONDA_PREFIX", "CONDA_DEFAULT_ENV", "AMENT_PREFIX_PATH",
                  "COLCON_PREFIX_PATH", "LD_LIBRARY_PATH"):
            env.pop(k, None)
        self.txt.delete("1.0", "end")
        self.log(f"$ {' '.join(cmd)}\n")
        try:
            self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                         text=True, bufsize=1, cwd=cwd, env=env,
                                         start_new_session=True)
        except Exception as e:
            messagebox.showerror("실행 실패", str(e)); return
        self._running(True)
        threading.Thread(target=self._pump, args=(self.proc,), daemon=True).start()

    def _pump(self, proc):
        for line in proc.stdout:
            self.q.put(line.rstrip())

    def _remote_kill(self, sig, pidfile, what):
        """원격 프로세스에 시그널을 보낸다. SSH 를 끊는 것만으로는 원격이 안 죽는다."""
        def work():
            try:
                r = subprocess.run(
                    ["ssh", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=no",
                     "-o", "ConnectTimeout=4", jetson_host(),
                     f"kill -{sig} $(cat {pidfile} 2>/dev/null) 2>/dev/null; echo SENT"],
                    capture_output=True, text=True, timeout=12)
                self.q.put(f"[{what}] 원격에 {sig} 전송"
                           if "SENT" in (r.stdout or "") else
                           f"[{what}] 원격 전송 실패: {(r.stderr or '').strip()[:120]}")
            except Exception as e:
                self.q.put(f"[{what}] 원격 전송 실패: {type(e).__name__}: {e}")
        threading.Thread(target=work, daemon=True).start()

    def stop(self):
        if not self.proc:
            return
        if self.target == "real":
            # 원격 deploy 에 SIGINT → 유지 모드를 끝내고 관절을 풀고 나간다
            self.log("[정지] 원격에 정지 신호 — 관절을 풀고 끝낸다")
            self._remote_kill("INT", "/tmp/g1_deploy.pid", "정지")
            return
        self.log("[정지] 기본 자세로 복귀 중 (3초)")
        try:
            os.killpg(os.getpgid(self.proc.pid), signal.SIGINT)
        except Exception as e:
            self.log(f"[정지] 실패: {e}")

    def estop(self):
        self.pill.configure(text="  비상 정지  ", fg=RED)
        # 로봇에 직접 발행 중인 Jetson 작업이 있으면 그것도 끊는다.
        # ssh -tt 로 띄웠으므로 SSH 를 죽이면 원격 스크립트가 SIGHUP 을 받아
        # 관절을 풀고(kp=0, kd=2) 죽는다 — 발행만 끊기는 게 아니다.
        # 실기 발행 중이면 원격 deploy 에 SIGTERM (즉시 kp=0·kd=2 로 풀고 종료)
        if self.proc is not None and self.proc.poll() is None and self.target == "real":
            self._remote_kill("TERM", "/tmp/g1_deploy.pid", "비상")
        rp = self.rhold.get("proc")
        if rp is not None and rp.poll() is None:
            def kill_remote():
                # 원격 PID 에 SIGTERM → 스크립트가 관절을 풀고(kp=0, kd=2) 죽는다.
                # SSH 를 끊는 것만으로는 원격이 계속 돌 수 있어서 이 경로가 필요하다.
                try:
                    r = subprocess.run(
                        ["ssh", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=no",
                         "-o", "ConnectTimeout=4", jetson_host(),
                         "kill -TERM $(cat /tmp/g1ctl.pid 2>/dev/null) 2>/dev/null; echo KILLED"],
                        capture_output=True, text=True, timeout=12)
                    self.q.put("[비상] 원격에 정지 신호 전송"
                               if "KILLED" in (r.stdout or "") else
                               f"[비상] 원격 정지 실패: {(r.stderr or '').strip()[:120]}")
                except Exception as e:
                    self.q.put(f"[비상] 원격 정지 실패: {type(e).__name__}: {e}")
                try:
                    rp.terminate()
                except Exception:
                    pass
            threading.Thread(target=kill_remote, daemon=True).start()
            self.log("[비상] Jetson 작업 중단 중 — 원격이 관절을 풀고 죽는다")
        if self.proc:
            try:
                pgid = os.getpgid(self.proc.pid)
                # SIGTERM = deploy 가 즉시 kp=0·kd=2 로 관절을 풀고 나간다.
                # 그냥 죽이면 발행만 끊기는데, SDK 에 lowcmd 워치독이 없어서
                # 그 뒤 로봇 거동이 펌웨어 의존(미확인)이다 → 능동적으로 풀게 한다.
                os.killpg(pgid, signal.SIGTERM)
                self.log("[비상] 즉시 댐핑 요청 (kp=0, kd=2)")
            except Exception:
                pgid = None
            def hard():
                time.sleep(1.5)
                if self.proc and self.proc.poll() is None and pgid:
                    try:
                        os.killpg(pgid, signal.SIGKILL)
                        self.q.put("[비상] 댐핑이 안 끝나 강제 종료했다")
                        self.q.put("[비상] 발행이 끊긴 뒤 거동은 펌웨어 의존이다 — 전원을 차단하라")
                    except Exception:
                        pass
            threading.Thread(target=hard, daemon=True).start()
        else:
            self.log("[비상] 재생 중인 것이 없다")
        self.cleanup(quiet=True)

    def cleanup(self, quiet=False):
        """남은 deploy/play 프로세스와 GPU 점유만 정리한다.
        경로 전체로 매칭한다 — pkill -f 로 느슨하게 잡으면 자기 셸까지 죽는다."""
        killed, me = [], os.getpid()
        mine = self.proc.pid if self.proc else -1
        pats = (str(DEPLOY), "scripts/rsl_rl/play.py")
        try:
            for ln in subprocess.run(["ps", "-eo", "pid,args"], capture_output=True,
                                     text=True).stdout.splitlines()[1:]:
                pr = ln.strip().split(None, 1)
                if len(pr) != 2:
                    continue
                pid, args = int(pr[0]), pr[1]
                if pid in (me, mine) or "console.py" in args:
                    continue
                if any(s in args for s in pats):
                    os.kill(pid, signal.SIGKILL); killed.append(str(pid))
        except Exception as e:
            self.log(f"[정리] 실패: {e}")
        try:
            r = subprocess.run(["nvidia-smi", "--query-compute-apps=pid",
                                "--format=csv,noheader"], capture_output=True, text=True)
            for s in r.stdout.split():
                p = int(s.strip().rstrip(","))
                if p not in (me, mine):
                    os.kill(p, signal.SIGKILL); killed.append(f"gpu:{p}")
        except Exception:
            pass
        if killed:
            self.log(f"[정리] 종료: {', '.join(killed)}")
        elif not quiet:
            self.log("[정리] 남은 것이 없다")

    def on_close(self):
        if self.proc:
            if not messagebox.askyesno("닫기", "재생 중이다. 정지하고 닫을까?"):
                return
            self.estop(); time.sleep(0.4)
        self.root.destroy()


if __name__ == "__main__":
    if not DEPLOY.exists():
        sys.exit(f"deploy 스크립트가 없다: {DEPLOY}")
    ui, mono = ensure_korean_font()
    print(f"폰트: {ui} / {mono}")
    r = tk.Tk()
    App(r, ui, mono)
    r.mainloop()
