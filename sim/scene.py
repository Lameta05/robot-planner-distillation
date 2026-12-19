#load the library
import mujoco

# build the blueprint from XML
model = mujoco.MjModel.from_xml_path("assets/franka_emika_panda/blocks_scene.xml")
# create the "current moment" for that model
data = mujoco.MjData(model)

# call mj_steps enough times to simulate about 1 second
for i in range(500):
    # moves time for 0.002 seconds
    mujoco.mj_step(model, data)

def get_scene(data):
    # start empty
    block_names = ["red_block", "green_block", "blue_block"]
    blocks = []

    for name in block_names:
        position = data.body(name).xpos.copy().round(3)
        block = {"name": name, "pos": position}
        blocks.append(block)

    return blocks

scene = get_scene(data)
for block in scene:
    print(block)

print("Bodies in the scene:", model.nbody)
