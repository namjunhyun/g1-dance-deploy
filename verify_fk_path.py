"""배포 코드의 IMU→FK→torso 회전 경로 검증.
로봇이 참조 자세와 정확히 같다면 motion_anchor_ori_b 는 단위행렬의 6D 표현
[1,0,0,1,0,0] 이 되어야 한다. 어긋나면 FK 경로나 좌표계 규약이 틀린 것이다."""
import json
import os, numpy as np, mujoco as mj

meta = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                            "g1_tracking_policy_meta.json")))
I_JOINTS = meta["joint_names"]; ANCHOR = meta["anchor_body_name"]
M = np.load(os.environ.get("G1_MOTION_NPZ",
            os.path.join(os.path.dirname(os.path.abspath(__file__)), "motion_final.npz")))
REF_Q, REF_BQ = M["joint_pos"], M["body_quat_w"]
B_ANCHOR = meta["body_names"].index(ANCHOR)
B_PELVIS = meta["body_names"].index("pelvis")

XML = os.environ["G1_MUJOCO_XML"]   # 대조용 — MuJoCo FK 와 맞는지 확인할 때만
m = mj.MjModel.from_xml_path(XML); d = mj.MjData(m)
QADR = np.array([m.jnt_qposadr[mj.mj_name2id(m, mj.mjtObj.mjOBJ_JOINT, n)] for n in I_JOINTS])
B_T = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, ANCHOR)

def quat_to_mat(q):
    w,x,y,z = q
    return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
                     [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
                     [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])

errs, ori_errs = [], []
for t in range(0, len(REF_Q), 10):
    # 로봇이 참조 자세와 동일한 상황: pelvis 자세도 관절각도 참조값
    d.qpos[:3] = 0.0
    d.qpos[3:7] = REF_BQ[t, B_PELVIS]      # IMU 가 pelvis 것이라고 가정
    d.qpos[QADR] = REF_Q[t]
    mj.mj_forward(m, d)
    R_fk = d.xmat[B_T].reshape(3,3)
    R_ref = quat_to_mat(REF_BQ[t, B_ANCHOR])
    errs.append(np.abs(R_fk - R_ref).max())                 # FK 가 참조 torso 회전을 재현하나
    ori_b = (R_fk.T @ R_ref)[:, :2].reshape(-1)
    ori_errs.append(np.abs(ori_b - np.array([1,0,0,1,0,0])).max())

errs = np.asarray(errs); ori_errs = np.asarray(ori_errs)
print(f"표본 {len(errs)} 프레임")
print(f"  FK torso 회전 vs 참조 torso 회전: 최대 성분오차 {errs.max():.2e}  (중앙 {np.median(errs):.2e})")
print(f"  motion_anchor_ori_b vs [1,0,0,1,0,0]: 최대 오차 {ori_errs.max():.2e}")
ok = errs.max() < 1e-3 and ori_errs.max() < 1e-3
print(f"\n  판정: {'PASS — FK 경로와 좌표계 규약이 정확하다' if ok else 'FAIL — 경로에 문제가 있다'}")
if not ok:
    k = int(np.argmax(errs))*10
    print(f"  최악 프레임 {k}: FK\n{d.xmat[B_T].reshape(3,3)}\n  참조\n{quat_to_mat(REF_BQ[k, B_ANCHOR])}")
