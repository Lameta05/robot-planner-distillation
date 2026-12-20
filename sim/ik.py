#load the library
import mujoco
import numpy as np
import mujoco.viewer
import time

# build the blueprint from XML
model = mujoco.MjModel.from_xml_path("assets/franka_emika_panda/blocks_scene.xml")
# create the "current moment" for that model
data = mujoco.MjData(model)

# reset to the home pose (a natural ready position, defined in panda.xml)
mujoco.mj_resetDataKeyframe(model, data, 0)

# calculate all positions WITHOUT moving time forward
mujoco.mj_forward(model, data)

# where the gripper (hand) is right now
hand_position = data.body("hand").xpos.copy()
print(hand_position)

# target 10 cm above the red block
target = np.array([0.5, -0.15, 0.4])

# calculate the error and distance 
step_size = 0.5

for i in range(1000):
    # update positions
    mujoco.mj_forward(model, data)
    hand_position = data.body("hand").xpos.copy()
    error = target - hand_position
    distance = np.linalg.norm(error)

    # within 1 mm -> done
    if distance < 0.001:
        print("Reached target after", i, "iterations")
        break

    jacp = np.zeros((3, model.nv))
    jacr = np.zeros((3, model.nv))
    mujoco.mj_jacBody(model, data, jacp, jacr, model.body("hand").id)
    J = jacp[:, :7]

    joint_changes = step_size * J.T @ error
    data.qpos[:7] += joint_changes

print("Final distance:", distance)
print("Joint angles:", data.qpos[:7].round(3))

# save the answer into solution
solution = data.qpos[:7].copy()

# reset to the home pose (a natural ready position, defined in panda.xml)
mujoco.mj_resetDataKeyframe(model, data, 0)

# send the solution to the 7 arm motors, command all 7 at once 
data.ctrl[:7] = solution
data.ctrl[7] = 255

# open passive viewer
with mujoco.viewer.launch_passive(model, data) as viewer:
    while viewer.is_running():
        mujoco.mj_step(model, data)
        viewer.sync()
        time.sleep(model.opt.timestep)