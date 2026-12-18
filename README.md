# G1 Dance Deploy

유튜브 영상 13초에서 사람 자세를 복원해 Unitree G1(29 DoF)의 관절로 옮기고, 그 궤적을
추종하는 정책을 강화학습으로 얻어 **실기에서 완주시킨** 배포 스택.

2026-09-20, G1 이 하네스에 매달린 채 발로 서서 제로투 춤을 췄다.

## 실기 영상 — ATEEZ BAD (2026-12-17)

[![G1 BAD 실기](media/bad_g1_real.jpg)](media/bad_g1_real.mp4)

연구실 실기 G1 이 BAD 안무 정책을 온보드로 추종하는 영상(음원 포함, 40초). 이미지를 누르면 재생된다.

```
GVHMR (영상→사람)  →  GMR (리타게팅)  →  BeyondMimic / Isaac Lab (PPO)
                                              ↓
                          npz 가중치  →  Jetson Orin NX 온보드 50 Hz  →  rt/lowcmd
```

## 이 저장소가 담고 있는 것

정책을 **실기에 올리는 부분**이다. 학습 자체는 [BeyondMimic](https://github.com/HybridRobotics/whole_body_tracking)
을 쓴다.

- **런타임에 torch·MuJoCo 가 필요 없다.** 가중치를 npz 로 빼서 numpy 만으로 돌리고
  (torch 대비 출력 차이 5.72e-06), torso 회전은 허리 3관절로 직접 계산한다
  (MuJoCo FK 와 400표본 대조 최대 오차 7.49e-16). → Jetson 추가 설치 **0**.
- **발행 전 관문이 둘이다.** `--probe`(DDS 를 열어 lowstate 만 받는다 — 발행자를 아예
  만들지 않는다)와 dry-run(관측 조립·추론 경로·제어주기). 둘 다 통과해야 발행한다.
- **안전장치**: 토크 폭주 가드(1초창 평균 50%), 비상정지(실측 0.26초),
  유지 모드(토크 15~17% 로 무한 대기), 만료 5초 카운트다운.
- **통합 GUI** — 정책 선택, 모드 전환, 시뮬/실기 4개 타겟, 비상정지.

## 실측 요약

| 항목 | 값 |
|---|---|
| 제어주기 (Jetson) | 목표 20 ms → 중앙 20.0 · **p99 20.2** · 최대 32.9 ms |
| `rt/lowstate` 수신 | 1052 Hz (p99 간격 1.2 ms) |
| 지연 여유 (지연 랜덤화 후) | **60 ms** (없으면 20 ms) |
| 유지 구간 토크 | 중앙 **15%** / 최대 18% |
| 비상정지 반응 | SSH 0.25 s + 코드 5 ms ≈ **0.26 s** |
| sim2sim body 오차 | 0.0570 m (Isaac 학습값 0.0447 대비 +27%) |

## 시작하기

```bash
# 데스크탑: 로봇 없이 전체 경로 검증 (MuJoCo 물리에 붙는다)
python3 deploy_g1_tracking.py --policy policy_final.npz --motion motion_final.npz \
    --meta g1_tracking_policy_meta.json --backend mujoco --enter_sec 0

# Jetson: 발행 없이 상태만 확인
python3 deploy_g1_tracking.py ... --probe 5

# Jetson: 실제 발행 (하네스·매트 필수)
python3 deploy_g1_tracking.py ... --arm --log_csv run.csv

# GUI
python3 console.py
```

의존: `numpy`, `cyclonedds`, `unitree_sdk2_python`. 시뮬 검증에만 `mujoco`.

## 문서

| 문서 | 읽는 사람 |
|---|---|
| **[POLICY_DEPLOY_PLAYBOOK.md](POLICY_DEPLOY_PLAYBOOK.md)** | **정책을 올리는 사람 — 모드 체계·함정·판정 기준 전부** |
| [G1_ROBOT_GUIDE.md](G1_ROBOT_GUIDE.md) | 처음 G1 을 만지는 동료 — SSH 접속부터 모드 전환까지 |
| [RUNBOOK.md](RUNBOOK.md) | 실행 절차와 옵션 |

플레이북을 먼저 읽는 것을 권한다. 특히:

- **관절 순서** — 이 프로젝트에서 세 번 틀렸고, 세 번째는 실기에서 로봇을 발작시켰다
- **dry-run 이 못 잡는 결함 계층** — 발행 경로에서만 실행되는 줄이 넷이었다
- **"약하게 시작"이 성립하지 않는 이유** — 진폭 배율을 낮추면 넘어진다
- **하네스를 조이면 발버둥친다** — 정책은 발 접촉을 관측하지 않는다

## 라이선스

연구용. 학습 프레임워크는 각 상류 저장소의 라이선스를 따른다.
