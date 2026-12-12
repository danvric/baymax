from pathlib import Path
"""站立平衡基线：踝-髋策略（ankle + hip strategy）位置伺服控制。
对照旧 stand_balance.py 的裸 P 反馈。输出量化站立指标。
前后俯仰绕 x 轴(倾 y)，左右侧倾绕 y 轴(倾 x)。
"""
import mujoco, numpy as np, sys

m = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name("baymax.xml")))
d = mujoco.MjData(m)

jnames = ["head_yaw","L_sh_pitch","L_sh_roll","L_elbow","R_sh_pitch","R_sh_roll","R_elbow",
          "L_hip_pitch","L_hip_roll","L_knee","L_ankle",
          "R_hip_pitch","R_hip_roll","R_knee","R_ankle"]
idx = {n: m.actuator(n+"_mj").id for n in jnames}
# 腿关节
L_HP,L_HR,L_KN,L_AK = "L_hip_pitch","L_hip_roll","L_knee","L_ankle"
R_HP,R_HR,R_KN,R_AK = "R_hip_pitch","R_hip_roll","R_knee","R_ankle"

# 增益（目标角反馈）：踝策略为主，髋策略为辅
K_pitch_ank, K_pitch_hip = float(sys.argv[1]) if len(sys.argv)>1 else 1.2, 0.6
K_roll_hip = float(sys.argv[2]) if len(sys.argv)>2 else 1.0
K_com = 0.4
PELVIS_Z = 0.72  # 足底贴地

mujoco.mj_resetData(m, d)
d.qpos[0:3] = [0, 0, PELVIS_Z]
mujoco.mj_forward(m, d)

N = 4000
log = {"com_z":[],"pitch":[],"roll":[],"com_x":[],"com_y":[]}

def body_tilt():
    w,x,y,z = d.qpos[3:7]
    pitch = np.arctan2(2*(w*y+x*z), 1-2*(y*y+z*z))  # 绕x, 倾y(前后)
    roll  = np.arctan2(2*(w*x+y*z), 1-2*(x*x+z*z))  # 绕y, 倾x(左右)
    return pitch, roll

for step in range(N):
    pitch, roll = body_tilt()
    com = d.subtree_com[1]
    target = {n:0.0 for n in jnames}

    # 前后(俯仰)：双踝同向 + 双髋同向补偿
    omega = d.qvel[3:6]
    fb_p = K_pitch_ank*pitch + 0.22*omega[1] + K_com*com[1]
    target[L_AK]=target[R_AK]= fb_p
    target[L_HP]=target[R_HP]= K_pitch_hip*pitch
    # 左右(侧倾)：髋 roll 补偿（模型无踝 roll）
    fb_r = K_roll_hip*roll + 0.22*omega[0] + K_com*com[0]
    target[L_HR]=target[R_HR]= fb_r
    # 膝保持微屈，吸收落地
    target[L_KN]=target[R_KN]= -0.05

    for n,t in target.items():
        d.ctrl[idx[n]] = t
    mujoco.mj_step(m, d)

    log["com_z"].append(com[2]); log["pitch"].append(pitch); log["roll"].append(roll)
    log["com_x"].append(com[0]); log["com_y"].append(com[1])

tail = slice(int(N*0.7), N)
fell = min(log["com_z"]) < 0.18
print("=== 踝-髋策略站立  gain ankle=%.1f hip=%.1f roll=%.1f ==="%(K_pitch_ank,K_pitch_hip,K_roll_hip))
print("倒地:", fell)
print("CoM z 初/末: %.3f / %.3f  最小 %.3f"%(log["com_z"][0],log["com_z"][-1],min(log["com_z"])))
print("末段 pitch 均值 %.1f deg, |pitch|max %.1f deg"%(np.degrees(np.mean(log["pitch"][tail])),np.degrees(np.max(np.abs(log["pitch"][tail])))))
print("末段 roll  均值 %.1f deg, |roll|max %.1f deg"%(np.degrees(np.mean(log["roll"][tail])),np.degrees(np.max(np.abs(log["roll"][tail])))))
print("末段 CoM x/y 均值: %.3f / %.3f"%(np.mean(log["com_x"][tail]),np.mean(log["com_y"][tail])))
