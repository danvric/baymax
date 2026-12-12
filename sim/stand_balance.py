from pathlib import Path
import mujoco, numpy as np

model = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name("baymax.xml")))
data = mujoco.MjData(model)

jnames = ["head_yaw","L_sh_pitch","L_sh_roll","L_elbow","R_sh_pitch","R_sh_roll","R_elbow",
          "L_hip_pitch","L_hip_roll","L_knee","L_ankle",
          "R_hip_pitch","R_hip_roll","R_knee","R_ankle"]
jidx = [model.joint(n).qposadr[0] for n in jnames]
# 腿关节索引
HIP_L, ROLL_L, KNEE_L, ANK_L = 7,8,9,10
HIP_R, ROLL_R, KNEE_R, ANK_R = 11,12,13,14

mujoco.mj_resetData(model, data)
data.qpos[0:3] = [0,0,0.72]

Kp_pitch, Kp_roll = 6.0, 6.0
N = 4000
log = {"com_z":[],"pitch":[],"roll":[]}

for step in range(N):
    q = data.qpos[3:7]
    w,x,y,z = q
    pitch = np.arctan2(2*(w*y+x*z), 1-2*(y*y+z*z))
    roll  = np.arctan2(2*(w*x+y*z), 1-2*(x*x+z*z))

    target = np.zeros(len(jnames))
    # 前后平衡：踝+髋 pitch 随前倾修正
    target[ANK_L] = -Kp_pitch*pitch
    target[ANK_R] = -Kp_pitch*pitch
    target[HIP_L] = -Kp_pitch*pitch
    target[HIP_R] = -Kp_pitch*pitch
    # 侧平衡：髋 roll 修正
    target[ROLL_L] = -Kp_roll*roll
    target[ROLL_R] = -Kp_roll*roll

    for k in range(len(jnames)):
        data.ctrl[k] = target[k]
    mujoco.mj_step(model, data)

    com=data.subtree_com[1]
    log["com_z"].append(com[2]); log["pitch"].append(pitch); log["roll"].append(roll)

tail=slice(int(N*0.7),N)
print("=== 平衡 P 反馈站立 ===")
print("倒地:", min(log["com_z"])<0.18)
print("CoM z 初/末: %.3f / %.3f  最小 %.3f"%(log["com_z"][0],log["com_z"][-1],min(log["com_z"])))
print("末段 pitch 均值: %.3f rad (%.1f deg)"%(np.mean(log["pitch"][tail]),np.degrees(np.mean(log["pitch"][tail]))))
print("末段 roll  均值: %.3f rad (%.1f deg)"%(np.mean(log["roll"][tail]),np.degrees(np.mean(log["roll"][tail]))))
print("末段 |pitch| max: %.1f deg, |roll| max: %.1f deg"%(
    np.degrees(np.max(np.abs(log["pitch"][tail]))),np.degrees(np.max(np.abs(log["roll"][tail])))))
