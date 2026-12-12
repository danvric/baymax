from pathlib import Path
import mujoco, numpy as np

model = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name("baymax.xml")))
data = mujoco.MjData(model)

jnames = ["head_yaw","L_sh_pitch","L_sh_roll","L_elbow","R_sh_pitch","R_sh_roll","R_elbow",
          "L_hip_pitch","L_hip_roll","L_knee","L_ankle",
          "R_hip_pitch","R_hip_roll","R_knee","R_ankle"]
jidx = [model.joint(n).qposadr[0] for n in jnames]
target = np.zeros(len(jnames))
gain_save = model.actuator_gainprm.copy()

mujoco.mj_resetData(model, data)
data.qpos[0:3] = [0, 0, 0.72]
for adr, t in zip(jidx, target):
    data.qpos[adr] = t

# 落地段：关闭位置伺服增益，无控自然下落
model.actuator_gainprm[:] = 0
for _ in range(300):
    data.ctrl[:] = 0
    mujoco.mj_step(model, data)
model.actuator_gainprm[:] = gain_save

# 站立段：位置伺服维持直立
N = 3000
com_z, tilt = [], []
for step in range(N):
    for k in range(len(jnames)):
        data.ctrl[k] = target[k]
    mujoco.mj_step(model, data)
    com = data.subtree_com[1]
    com_z.append(com[2])
    q = data.qpos[3:7]
    tilt.append(np.degrees(2 * np.arccos(np.clip(abs(q[0]), 0.0, 1.0))))

print("=== 站立仿真结果 ===")
print("CoM 高度 初始/最终: %.3f / %.3f m  最小 %.3f" % (com_z[0], com_z[-1], min(com_z)))
print("躯干总倾角 最终: %.2f deg" % tilt[-1])
print("\n各关节伺服力矩 (Nm, 末段):")
af = data.actuator_force
for k, n in enumerate(jnames):
    print(f"  {n:14s} {af[k]:7.2f}")
