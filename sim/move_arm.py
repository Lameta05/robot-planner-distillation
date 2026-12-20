#load the library
import mujoco
import mujoco.viewer
import time

# build the blueprint from XML
model = mujoco.MjModel.from_xml_path("assets/franka_emika_panda/blocks_scene.xml")
# create the "current moment" for that model
data = mujoco.MjData(model)

# reset to the home pose (a natural ready position, defined in panda.xml)
mujoco.mj_resetDataKeyframe(model, data, 0)


# open passive viewer
with mujoco.viewer.launch_passive(model, data) as viewer:
    phase = 0
    while viewer.is_running():
        # 1. command the arm based on the phase
        if phase == 0:
            target = 1.0
        elif phase == 1:
            target = -1.0
        else: 
            target = 0
            data.ctrl[7] = 255

        data.ctrl[0] = target

        # 2. check if the joint arrived -> go to the next phase
        if phase < 2 and abs(data.qpos[0] - target) < 0.01:
            print("Reached phase", phase, "at", round(data.time, 2), "seconds")
            phase += 1
        mujoco.mj_step(model, data)
        viewer.sync()
        time.sleep(model.opt.timestep)
