# Unitree G1 — 접속부터 모드 전환까지

이 문서 하나로 **로봇에 접속하고, 지금 어떤 모드인지 읽고, 모드를 바꾸는 것**까지 된다.
정책 실행·학습은 범위 밖이다.

작성 2026-09-20. 이 문서의 모든 수치·주소는 실제 로봇에서 읽은 값이다.

---

## 0. 먼저 읽을 안전 수칙

**개발(R&D) 모드에서 로봇은 스스로 서지 못한다.** 고수준 컨트롤러가 내려가 있어
관절을 붙잡아주는 것이 아무것도 없다. 실측으로 확인한 것:

- 정책 없이 위치제어(PD)만으로 자세를 4초 유지 → 골반 높이 **0.866 m → 0.06~0.09 m** (무너짐)
- 즉 **개발 모드로 바꾸기 전에 하네스에 매달거나 받쳐야 한다**

그리고 **비상정지가 전원 차단을 대신하지 못한다.** Unitree SDK 에는 `lowcmd` 워치독이 없다
(`unitree_sdk2py`/`unitree_sdk2` 전체 grep 0건). 저수준 명령 발행을 멈춰도 로봇이 어떻게 되는지는
**펌웨어 동작이고 확인되지 않았다.** 손이 닿는 곳에 전원 차단 수단을 두고 시작하라.

- 매달려 있으면 안전하다. 실측: 그 상태의 추정토크 합 **2.9 Nm**, 관절속도 0.027 rad/s (거의 무토크)
- 서 있는 상태에서 개발 모드로 바꾸면 주저앉는다

---

## 1. 네트워크 구조

```
[내 PC]  ──와이파이 192.168.50.x──>  [Jetson]  ──로봇 내부망 192.168.123.x──>  [G1 본체]
                                      wlan1: 192.168.50.119                   192.168.123.161
                                      eth0 : 192.168.123.174
```

**내 PC 에서 로봇으로 직접 DDS 통신은 안 된다.** 서브넷이 다르다.
로봇 명령은 전부 **Jetson 에서** 실행해야 한다.

실측 주소 (2026-09-20):

| 대상 | 인터페이스 | 주소 |
|---|---|---|
| Jetson (사용자 공유기) | `wlan1` | **192.168.50.119** ← SSH 로 여기 붙는다 |
| Jetson (로봇 내부망) | `eth0` | 192.168.123.174/16 |
| Jetson (학교망) | `wlan0` | 10.97.249.204 (ESSID `INU-guest`) |
| **G1 본체** | — | **192.168.123.161** |

Jetson 기본 경로는 `wlan1`(metric 601)이다.

---

## 2. SSH 접속

```bash
ssh unitree@192.168.50.119
```

- 계정은 **`unitree`** 다 (`ubuntu` 는 안 된다)
- 키 인증이 걸려 있으면 비밀번호 없이 들어간다
- 확인: `uname -m` → `aarch64`, `hostname` → `ubuntu`

접속되면 로봇 본체가 보이는지 확인한다.

```bash
ping -c2 192.168.123.161
```

### Jetson 에 이미 있는 것 (추가 설치 불필요)

```
python 3.8.10
numpy 1.24.4
cyclonedds 0.10.2
~/unitree_sdk2_python     ← sys.path 에 넣어서 쓴다 (pip 설치 안 돼 있어도 된다)
```

모드 전환·상태 읽기는 위 구성만으로 충분하다. **아무것도 깔 필요 없다.**

---

## 3. 지금 어떤 모드인지 읽기

`MotionSwitcherClient.CheckMode()` 하나로 판정한다. **읽기 전용이라 안전하다.**

```bash
python3 -c "
import sys; sys.path.insert(0, '/home/unitree/unitree_sdk2_python')
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
ChannelFactoryInitialize(0, 'eth0')
m = MotionSwitcherClient(); m.SetTimeout(5.0); m.Init()
print(m.CheckMode())
"
```

판정:

| 출력 | 의미 |
|---|---|
| `{'form': '0', 'name': 'ai'}` | **고수준 모드** — 보행·FSM 명령이 먹는다 |
| `{'form': '0', 'name': ''}` | **개발(R&D) 모드** — 저수준 제어만. 로봇이 스스로 못 선다 |

**`form` 값은 모드와 무관하다.** 두 상태에서 모두 `'0'` 으로 관측됐다
(로봇 형태 코드로 보인다). **판정은 `name` 이 비었는지로만 한다.**

`ChannelFactoryInitialize(0, 'eth0')` 의 `0` 은 DDS 도메인, `'eth0'` 은 로봇 내부망 인터페이스다.
Jetson 에서 실행하므로 `eth0` 이 맞다.

---

## 4. 로봇 상태 읽기 (선택)

관절·IMU·토크를 읽으면 로봇이 지금 힘을 쓰는지 늘어져 있는지 알 수 있다.

```bash
python3 -c "
import sys, time; sys.path.insert(0, '/home/unitree/unitree_sdk2_python')
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
ChannelFactoryInitialize(0, 'eth0')
b = {}
s = ChannelSubscriber('rt/lowstate', LowState_); s.Init(lambda m: b.__setitem__('m', m), 10)
t0 = time.time()
while 'm' not in b and time.time()-t0 < 3: time.sleep(0.02)
m = b['m']
tau = [abs(m.motor_state[i].tau_est) for i in range(29)]
dq  = [abs(m.motor_state[i].dq) for i in range(29)]
print('mode_machine', m.mode_machine, ' mode_pr', m.mode_pr)
print('토크 합 %.2f Nm   관절속도 최대 %.3f rad/s' % (sum(tau), max(dq)))
print('IMU rpy', [round(x,4) for x in m.imu_state.rpy])
print('무릎 L/R %.3f %.3f   waist_yaw %.3f' % (m.motor_state[3].q, m.motor_state[9].q, m.motor_state[12].q))
"
```

읽는 법:

- **토크 합 15 Nm 미만 + 관절속도 0.2 rad/s 미만** → 늘어진 상태(매달림). 안전
- 토크 합이 그보다 크면 로봇이 자세를 잡으려 힘을 쓰는 중이다
- `mode_machine` — 저수준 명령을 보낼 때 이 값을 같이 실어야 한다 (실측 `5`)
- `mode_pr` — `0` 이면 발목이 pitch/roll 직렬 제어(PR), `1` 이면 A/B 병렬(AB)

`rt/lowstate` 는 **어느 모드에서나 발행된다.** 이게 온다고 개발 모드인 것이 아니다.
(실측 수신률 1052 Hz, 간격 p99 1.2 ms — Jetson 온보드 기준)

---

## 5. 모드 전환

### 5-1. 고수준 → 개발(R&D) 모드

```bash
python3 -c "
import sys, time; sys.path.insert(0, '/home/unitree/unitree_sdk2_python')
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
ChannelFactoryInitialize(0, 'eth0')
m = MotionSwitcherClient(); m.SetTimeout(5.0); m.Init()
m.ReleaseMode(); time.sleep(1.0)
print('이후:', m.CheckMode())
"
```

**이 명령을 넣는 순간부터 로봇은 스스로 서지 못한다.** 하네스 없이는 하지 말 것.
성공하면 `name` 이 빈 값이 된다.

### 5-2. 개발 → 고수준 모드 (되돌리기)

```bash
python3 -c "
import sys, time; sys.path.insert(0, '/home/unitree/unitree_sdk2_python')
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
ChannelFactoryInitialize(0, 'eth0')
m = MotionSwitcherClient(); m.SetTimeout(5.0); m.Init()
for n in ('ai', 'normal', 'advanced'):
    code, _ = m.SelectMode(n); time.sleep(2.0)
    st, res = m.CheckMode(); print(n, 'code', code, res)
    if isinstance(res, dict) and res.get('name'):
        c = LocoClient(); c.SetTimeout(5.0); c.Init(); c.Damp()
        print('→ 올라왔고 댐핑까지 보냈다'); break
else:
    print('세 이름 모두 실패 — 전원 재부팅이 필요할 수 있다')
"
```

- `SelectMode` 가 받는 이름: **`ai` / `normal` / `advanced`** (바퀴형은 `ai-w`)
- `loco` 가 올라오는 순간 **로봇이 자세를 잡으려 움찔할 수 있다.** 매달린 상태에서 하라
- 올라온 뒤 곧바로 `Damp()` 를 보내 부드럽게 만든다

### 5-3. 댐핑 모드 (FSM 1)

```bash
python3 -c "
import sys; sys.path.insert(0, '/home/unitree/unitree_sdk2_python')
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
ChannelFactoryInitialize(0, 'eth0')
c = LocoClient(); c.SetTimeout(5.0); c.Init()
c.Damp()
"
```

**개발 모드에서는 이게 안 먹는다.** `Damp()` 는 `loco` 서비스가 처리하는데 개발 모드에서는
그게 내려가 있다. 먼저 5-2 로 고수준을 올린 뒤에 써야 한다.

### FSM ID 표

| ID | 이름 | 설명 |
|---:|---|---|
| 0 | Zero Torque | 모터 끔. 중력으로 늘어진다 |
| **1** | **Damp** | 점성 감쇠만. 관절이 부드럽다 (기본 대기 상태) |
| 2 | Squat | 낮게 앉은 정적 자세 |
| 3 | Sit | 개처럼 앉기 |
| 4 | Stand-up | 공칭 높이까지 일어서기 |
| 200 | Start | 균형·보행 컨트롤러 (걷기 가능) |
| 702 | Lie-to-Stand | 누운 상태에서 일어서기 |
| 706 | Squat-to-Stand | 깊은 스쿼트에서 부드럽게 일어서기 |

`LocoClient.SetFsmId(n)` 으로 보낸다. `Damp()`·`Start()`·`Sit()`·`ZeroTorque()` 같은
편의 메서드도 있다.

---

## 5-4. 저수준 발행이 실제로 먹는지 시험 (개발 모드에서)

개발 모드로 바꿨다고 `rt/lowcmd` 가 먹는다는 보장은 없다. 확인하는 가장 안전한 방법은
**허리 한 관절만 아주 작게 흔들어 보는 것**이다. 다리는 건드리지 않으므로 매달린 상태에서
위험이 거의 없고, 한 번에 세 가지를 알 수 있다.

1. `lowcmd` 가 먹나 — 명령한 각도만큼 실제로 움직이나
2. **IMU 가 pelvis 것인가 torso 것인가** — 허리를 돌렸을 때 IMU yaw 가 따라 변하면 torso
3. **발행을 끊으면 로봇이 어떻게 되나** — SDK 에 워치독이 없어 확인되지 않은 항목

시험 구성 (콘솔 GUI 의 `저수준 안전 시험 (허리만 ±3°)` 버튼이 이대로 한다):

| 단계 | 내용 |
|---|---|
| 1 (**10초**) | `waist_yaw` 만 현재값 ±3° 로 0.5 Hz sin. 나머지 28개는 `kp=0, kd=2`(댐핑) |
| 2 (1.5초) | **발행 완전 중단.** 관절이 그대로 유지되는지, 토크가 남는지 관찰 |
| 3 (0.5초) | 전체 `kp=0, kd=2` 로 풀고 종료 |

**단계 1 이 10초인 이유**: 그 동안 `비상 정지` 를 눌러 실제로 즉시 풀리는지 확인할 수 있다.
비상정지를 누르면 콘솔이 Jetson SSH 를 끊고, 원격 스크립트가 `SIGHUP` 을 받아
**관절을 풀고(kp=0, kd=2, 30프레임) 죽는다.** 발행만 끊기는 것과 다르다.

**자체 워치독**: 원격 스크립트는 시작 후 `흔들기 시간 + 6초` 가 지나면 통신 상태와 무관하게
스스로 관절을 풀고 죽는다. 와이파이가 끊겨 SSH 가 먹통이 되어도 로봇이 계속 흔들리지 않는다.
Unitree SDK 에 `lowcmd` 워치독이 없으므로 이걸 우리가 넣었다.

단계 2 가 핵심이다. 발행을 끊었을 때

- **토크가 0 에 가까워지고 관절이 늘어지면** → 펌웨어가 안전측으로 떨어뜨린다. 발행 중단만으로도 안전
- **토크가 남고 마지막 자세를 유지하면** → 발행 중단은 안전 조치가 아니다.
  반드시 `kp=0, kd=2` 를 몇 프레임 보내 풀어준 뒤 나가야 한다

우리 실행 스크립트는 후자를 가정해 만들어져 있다. 비상정지(SIGTERM)를 받으면
복귀 보간을 건너뛰고 **즉시 `kp=0, kd=2` 로 25프레임(0.5초) 발행한 뒤** 종료한다.
그냥 프로세스를 죽이면(SIGKILL) 발행만 끊기므로 최후 수단으로만 쓴다.

**판정 기준**: 단계 1 에서 실제 진폭이 명령 진폭의 30% 이상이면 `lowcmd` 가 먹는 것이다.
0 에 가까우면 개발 모드가 아니거나 `mode_machine`/`mode_pr` 이 틀렸다.

## 5-5. 시작 자세와 종료 자세

### 시작 — 어떤 자세든 된다

정책을 켜는 순간의 자세는 **무관하다.** 시뮬 실측:

| 시작 자세 | 결과 |
|---|---|
| 정책 기준자세 | 완주 (토크 66%, 속도 15.0 rad/s) |
| **zero 자세**(SDK 공식 절차) | 완주 |
| 매달려 늘어진 실측 자세 | 완주 |
| 골반 3 / 6 / 10 / 15 cm 들림 | 완주 |
| 골반 25 cm 들림 | 완주 (토크 71%, 속도 17.5 rad/s — 여유가 줄기 시작) |
| 바닥 기울기 2° / 5° | 완주 |

**보간 진입을 넣지 말 것.** 정책을 끈 채 자세를 옮기는 구간은 균형을 잡는 주체가 없어
오히려 넘어진다. 실측: `enter_sec` 0 → 서 있음 / 1초 → 넘어짐 / 4초 → 넘어짐.
발이 살짝 닿거나 5 cm 이내로 매달아 두고 정책을 바로 켜는 게 가장 안전하다.

### 종료 — 정책을 끄면 무조건 주저앉는다

**이게 이 문서에서 가장 주의할 부분이다.** 모션이 끝난 뒤 어떤 마무리 방식을 써도
서 있지 못한다. 시뮬 실측(골반 높이, 3초 관찰):

| 마무리 방식 | 종료 직후 | 3초 후 |
|---|---|---|
| 마지막 자세를 PD 로 유지 | 0.781 m | **0.089 m** ← 버티려다 더 나쁘게 넘어진다 |
| 기본자세로 보간 | 0.781 m | 0.096 m |
| **댐핑 (kp=0, kd=2)** | 0.781 m | **0.170 m** ← 그중 가장 부드럽다 |
| 발행 중단 | 0.781 m | 0.162 m |

PD 로 버티게 하면 오히려 더 나쁘다. **댐핑이 가장 낫다.**

### 해결 — 모션이 끝나도 정책을 끄지 않는다

마지막 프레임을 계속 먹이면 정책이 균형을 계속 잡는다. 실측:

| 유지 시간 | 골반 높이 | 판정 | 토크 |
|---|---|---|---|
| 1 / 3 / 5 / 10 / 20초 | 0.781 m 유지 | **서 있음** | 최대 **19%** |

토크를 19% 밖에 쓰지 않아 사실상 무한히 버틴다. 그래서 실행 스크립트는
**모션이 끝나면 자동으로 유지 모드**에 들어간다(`--hold_sec`, 기본 60초).
콘솔 상태 표시가 `유지 중 (서 있음)` 으로 바뀐다.

**권장 종료 절차**

1. 모션 완주 → 스크립트가 자동으로 **유지 모드** (로봇이 서 있다)
2. 그 사이에 하네스를 조이거나 사람이 몸통을 받친다
3. `정지` 를 누른다 → 관절을 풀고(kp=0, kd=2) 끝난다
4. 로봇이 천천히 주저앉는다. 댐핑 직후 0.5초는 골반 0.718 m 로 거의 그대로이므로
   받칠 시간이 있다

**하네스는 시작보다 종료 때문에 필요하다.** 시작은 정책이 알아서 잡지만,
종료는 결국 주저앉는다.

## 6. 문제 해결

### 고수준 모드가 안 올라온다

1. `CheckMode()` 로 현재 상태 확인 — `name` 이 비어 있으면 개발 모드다
2. 5-2 를 실행한다 (`ai` → `normal` → `advanced` 순서로 시도)
3. 셋 다 실패하면 **로봇 전원을 껐다 켠다.**
   제어보드의 `loco` 서비스가 죽은 경우 `SelectMode` 로는 되살지 않는다.
   매달려 있으면 재부팅이 가장 확실하고 안전하다

### Jetson `ps` 에 `loco` 가 안 보인다 — 개발 모드인가?

**아니다.** G1 은 제어보드와 Jetson(PC4)이 별개다. `loco` 는 제어보드에서 돌고
**Jetson 에는 원래 안 보인다.** Jetson 에서 보이는 것은 이것뿐이다:

```
/unitree/module/master_service/master_service
/unitree/module/video_hub_pc4/videohub_pc4        (카메라)
/unitree/module/video_hub_pc4/videohub_pc4_chest
/unitree/ota/pipe/ota_pipe_service
```

모드 판정은 `CheckMode()` 로만 하라.

### `rt/lowstate` 가 안 온다

- Jetson 에서 실행했는지 확인 (`eth0` 인터페이스가 필요하다)
- `ChannelFactoryInitialize(0, 'eth0')` 의 인터페이스 이름 확인
- 로봇 본체 ping: `ping -c2 192.168.123.161`

### SSH 가 안 된다

- 계정이 `unitree` 인지 확인 (`ubuntu` 아님)
- Jetson 이 같은 와이파이(192.168.50.x)에 붙어 있는지. Jetson 에는 무선 어댑터가 둘 있고
  `wlan1` 이 사용자 공유기, `wlan0` 이 학교망이다

---

## 7. 참고 — 저수준 제어를 직접 할 때

이 문서 범위는 아니지만, 개발 모드에서 `rt/lowcmd` 를 쓸 사람을 위해 알아둘 것:

- `rt/arm_sdk` 로는 **팔만** 움직인다. 전신은 `rt/lowcmd` 가 필요하다
- `lowcmd` 에 **`mode_machine`**(lowstate 에서 읽은 값)을 실어야 명령이 먹는다
- **`mode_pr`** 을 상태와 맞춰야 한다. `0`=PR(pitch/roll), `1`=AB(A/B 병렬).
  발목 관절 표현이 달라서 틀리면 발목이 엉뚱하게 움직인다
- `CRC` 를 계산해 넣어야 한다 (`unitree_sdk2py.utils.crc.CRC`)
- 관절 순서는 **`G1JointIndex`** (0-5 왼다리, 6-11 오른다리, 12-14 허리, 15-21 왼팔, 22-28 오른팔)
- SDK 공식 예제(`example/g1/low_level/g1_low_level_example.py`)는 3초에 걸쳐
  현재 자세에서 **zero 자세**로 보간한 뒤 제어를 시작한다
- 발행을 그냥 멈추지 말고 **`kp=0`, `kd=2` 정도로 몇 프레임 발행해 관절을 풀고** 나가라.
  워치독이 없어 발행만 끊었을 때의 거동이 확인되지 않았다
