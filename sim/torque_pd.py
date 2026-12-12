from pathlib import Path
"""力矩执行器站立恢复原型：关节 PD + 浮动基姿态/角速度反馈。
这是简化双支撑仿真控制器，不是完整 WBC/MPC，也不是实体电机控制程序。
"""
import mujoco, numpy as np, sys

m = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name("baymax_torque.xml")))
d = mujoco.MjData(m)

jnames = ["head_yaw","L_sh_pitch","L_sh_roll","L_elbow","R_sh_pitch","R_sh_roll","R_elbow",
          "L_hip_pitch","L_hip_roll","L_knee","L_ankle",
          "R_hip_pitch","R_hip_roll","R_knee","R_ankle"]
adr  = [m.joint(n).qposadr[0] for n in jnames]
vadr = [m.joint(n).dofadr[0]  for n in jnames]
KNEE = jnames.index("L_knee"); KNEE_R = jnames.index("R_knee")
AIDX = {n: m.actuator(n + "_mj").id for n in jnames}

Kp = float(sys.argv[1]) if len(sys.argv)>1 else 60.0
Kd = float(sys.argv[2]) if len(sys.argv)>2 else 6.0
PELVIS_Z = 0.72

mujoco.mj_resetData(m, d)
d.qpos[0:3] = [0, 0, PELVIS_Z]
mujoco.mj_forward(m, d)

N = 3000
log = {"com_z":[],"pitch":[],"roll":[],"knee":[]}

def tilt():
    w,x,y,z = d.qpos[3:7]
    pitch=np.arctan2(2*(w*y+x*z),1-2*(y*y+z*z))
    roll =np.arctan2(2*(w*x+y*z),1-2*(x*x+z*z))
    return pitch,roll

for step in range(N):
    tau=np.zeros(m.nu)
    for i,n in enumerate(jnames):
        th=d.qpos[adr[i]]; thd=d.qvel[vadr[i]]
        des = -0.05 if i in (KNEE,KNEE_R) else 0.0
        tau[AIDX[n]]=Kp*(des-th)-Kd*thd
    # Floating-base attitude feedback: hip/ankle pitch and hip roll.
    pitch, roll = tilt()
    omega = d.qvel[3:6]
    pitch_feedback = 30.0 * pitch + 7.0 * omega[1]
    roll_feedback = 24.0 * roll + 6.0 * omega[0]
    for name in ("L_hip_pitch", "R_hip_pitch"):
        tau[AIDX[name]] += pitch_feedback
    for name in ("L_ankle", "R_ankle"):
        tau[AIDX[name]] += 0.35 * pitch_feedback
    for name in ("L_hip_roll", "R_hip_roll"):
        tau[AIDX[name]] += roll_feedback
    tau = np.clip(tau, m.actuator_ctrlrange[:, 0], m.actuator_ctrlrange[:, 1])
    d.ctrl[:]=tau
    mujoco.mj_step(m,d)

    pitch,roll=tilt(); com=d.subtree_com[1]
    log["com_z"].append(com[2]); log["pitch"].append(pitch); log["roll"].append(roll)
    log["knee"].append(d.qpos[adr[KNEE]])

tail=slice(int(N*0.7),N)
fell=min(log["com_z"])<0.18
print("=== 力矩 PD 持角  Kp=%.0f Kd=%.1f ==="%(Kp,Kd))
print("坍塌/倒地:",fell)
print("CoM z 初/末 %.3f/%.3f 最小 %.3f"%(log["com_z"][0],log["com_z"][-1],min(log["com_z"])))
print("末段 pitch %.1f deg |roll|max %.1f deg"%(np.degrees(np.mean(log["pitch"][tail])),np.degrees(np.max(np.abs(log["roll"][tail])))))
print("膝角末段均值 %.2f rad"%np.mean(log["knee"][tail]))
