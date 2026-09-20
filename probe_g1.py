"""G1 상태 읽기 전용 점검. 구독만 한다 — lowcmd 발행도, 모드 변경도 하지 않는다."""
import sys, time
sys.path.insert(0, "/home/unitree/unitree_sdk2_python")
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_

import subprocess as _sp
def _iface():
    out = _sp.run(["ip", "-4", "-o", "addr"], capture_output=True, text=True, timeout=5).stdout
    for ln in out.splitlines():
        f = ln.split()
        if len(f) >= 4 and f[2] == "inet" and f[3].startswith("192.168.123."):
            return f[1]
    raise SystemExit("로봇 내부망 인터페이스를 찾지 못했다")
ChannelFactoryInitialize(0, _iface())
box = {"n": 0, "m": None, "ts": []}
def cb(msg):
    box["n"] += 1
    box["m"] = msg
    box["ts"].append(time.time())

sub = ChannelSubscriber("rt/lowstate", LowState_)
sub.Init(cb, 10)

t0 = time.time()
while time.time() - t0 < 4.0:
    time.sleep(0.02)

if box["m"] is None:
    print("lowstate 수신 없음 — 저수준 토픽이 발행되지 않는다")
    sys.exit(0)

m = box["m"]
ts = box["ts"]
hz = (len(ts) - 1) / (ts[-1] - ts[0]) if len(ts) > 1 else 0
gaps = [(ts[i+1] - ts[i]) * 1000 for i in range(len(ts) - 1)]
gaps.sort()
print(f"lowstate 수신 O   {len(ts)}개 / 4초   {hz:.0f} Hz")
if gaps:
    print(f"  수신 간격  중앙 {gaps[len(gaps)//2]:.1f} ms   p99 {gaps[int(len(gaps)*0.99)]:.1f} ms   최대 {gaps[-1]:.1f} ms")
print(f"  mode_machine = {m.mode_machine}    mode_pr = {m.mode_pr}")

q = [m.motor_state[i].q for i in range(29)]
dq = [m.motor_state[i].dq for i in range(29)]
tau = [m.motor_state[i].tau_est for i in range(29)]
print(f"  관절각   최소 {min(q):+.3f}  최대 {max(q):+.3f} rad")
print(f"  관절속도 최대 |{max(abs(v) for v in dq):.3f}| rad/s")
print(f"  추정토크 최대 |{max(abs(t) for t in tau):.2f}| Nm   합 {sum(abs(t) for t in tau):.1f}")
print(f"  IMU quat {[round(x,4) for x in m.imu_state.quaternion]}")
print(f"  IMU rpy  {[round(x,4) for x in m.imu_state.rpy]}  (rad)")
print(f"  IMU gyro {[round(x,4) for x in m.imu_state.gyroscope]}")

NAMES = ["L_hip_pitch","L_hip_roll","L_hip_yaw","L_knee","L_ank_pitch","L_ank_roll",
         "R_hip_pitch","R_hip_roll","R_hip_yaw","R_knee","R_ank_pitch","R_ank_roll",
         "waist_yaw","waist_roll","waist_pitch"]
print("  주요 관절 (SDK 순서):")
for i, n in enumerate(NAMES):
    print(f"    {i:2d} {n:12s} q {q[i]:+.3f}  tau {tau[i]:+7.2f}")
