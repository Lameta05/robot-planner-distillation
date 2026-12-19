#load the library
import mujoco
import mujoco.viewer
import time

# build the blueprint from XML
model = mujoco.MjModel.from_xml_path("assets/franka_emika_panda/blocks_scene.xml")
# create the "current moment" for that model
data = mujoco.MjData(model)

# call mj_steps enough times to simulate about 1 second
for i in range(500):
    # moves time for 0.002 seconds
    mujoco.mj_step(model, data)

# return a the blocks list with its position and block name
def get_scene(data):

    block_names = ["red_block", "green_block", "blue_block"]
    # start empty
    blocks = []

    # loop over the 3 block names, get each of its position and name and append
    # to dictionary
    for name in block_names:
        position = data.body(name).xpos.copy().round(3)
        block = {"name": name, "pos": position}
        blocks.append(block)

    return blocks

# print each block on its own line
scene = get_scene(data)
for block in scene:
    print(block)

print("Bodies in the scene:", model.nbody)

with mujoco.viewer.launch_passive(model, data) as viewer:
    while viewer.is_running():
        mujoco.mj_step(model, data)
        viewer.sync()
        time.sleep(model.opt.timestep)
