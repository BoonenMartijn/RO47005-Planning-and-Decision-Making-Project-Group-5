import numpy as np
import pybullet
from mpscenes.obstacles.box_obstacle import BoxObstacle
from mpscenes.obstacles.dynamic_cylinder_obstacle import DynamicCylinderObstacle  # NEW (step 4)
from urdfenvs.robots.generic_urdf import GenericUrdfReacher
from urdfenvs.urdf_common.urdf_env import UrdfEnv

from big_robot import make_big_robot_urdf

# holonomic robot with 7 DOF arm
robot = GenericUrdfReacher(urdf=make_big_robot_urdf(), mode="vel")
env = UrdfEnv(robots=[robot], dt=0.01, render=True)

# position = centre of the box [x, y, z] in metres, size = [length_x, width_y, height_z].
def make_box(name, position, size, color):
    return BoxObstacle(name=name, content_dict={
        "type": "box",
        "movable": False,
        "geometry": {"position": position, "length": size[0], "width": size[1], "height": size[2]},
        "rgba": color,
    })

# a moving cylinder = a walking person. trajectory = [x(t), y(t), z(t)].
def make_person(name, trajectory, radius=0.25, height=1.7):
    return DynamicCylinderObstacle(name=name, content_dict={
        "type": "cylinder",
        "movable": False,
        "geometry": {"trajectory": trajectory, "radius": radius, "height": height},
        "rgba": [0.2, 0.4, 0.9, 1.0],  # blue
    })

WALL_T = 0.1   # wall thickness [m]
WALL_H = 1.0   # wall height [m]
wall_grey = [0.75, 0.75, 0.75, 1.0]
wall_count = 0

def add_wall(x0, y0, x1, y1):
    """Add one straight wall piece from (x0, y0) to (x1, y1)."""
    global wall_count
    if y0 == y1:   # horizontal wall (along x)
        size = [abs(x1 - x0), WALL_T, WALL_H]
    else:          # vertical wall (along y)
        size = [WALL_T, abs(y1 - y0), WALL_H]
    centre = [(x0 + x1) / 2, (y0 + y1) / 2, WALL_H / 2]
    env.add_obstacle(make_box(f"wall_{wall_count}", centre, size, wall_grey))
    wall_count += 1


def add_wall_with_doors(x0, y0, x1, y1, doors):
    """Same as add_wall, but leaves gaps (doors). doors = list of (start, end) along the wall."""
    horizontal = (y0 == y1)
    start, end = (x0, x1) if horizontal else (y0, y1)
    for door_start, door_end in sorted(doors):
        if horizontal:
            add_wall(start, y0, door_start, y0)
        else:
            add_wall(x0, start, x0, door_start)
        start = door_end
    if horizontal:
        add_wall(start, y0, end, y0)
    else:
        add_wall(x0, start, x0, end)
        
# ------------------------------------------------------------------ THE HOUSE
# outerWalls       
add_wall(0, 0, 15, 0)       # south
add_wall(0, 10, 15, 10)     # north
add_wall(0, 0, 0, 10)       # west
add_wall(15, 0, 15, 10)     # east

# inside walls, doors are 1.2 m wide
add_wall_with_doors(0, 6, 15, 6, doors=[(2.5, 3.7), (9.0, 10.2)])                 # hallway | kitchen, living room
add_wall_with_doors(0, 4, 15, 4, doors=[(3.0, 4.2), (8.4, 9.6), (12.4, 13.6)])    # hallway | bedroom, bathroom, storage
add_wall_with_doors(6, 6, 6, 10, doors=[(7.5, 8.7)])                              # kitchen | living room (open door)
add_wall(7, 0, 7, 4)                                                              # bedroom | bathroom
add_wall(11, 0, 11, 4)                                                            # bathroom | storage

# furniture: name, centre [x, y, z], size [x, y, z], colour.   z = height / 2
wood = [0.6, 0.4, 0.2, 1.0]
white = [0.95, 0.95, 0.95, 1.0]
fabric = [0.5, 0.3, 0.6, 1.0]
dark = [0.25, 0.25, 0.25, 1.0]
furniture = [
    # kitchen
    ("counter",      [2.5, 9.65, 0.45],  [4.0, 0.6, 0.9],  wood),
    ("fridge",       [5.4, 9.6, 0.9],    [0.7, 0.7, 1.8],  white),
    ("kitchen_table",[3.0, 7.8, 0.375],  [1.2, 0.8, 0.75], wood),
    # living room
    ("sofa",         [12.5, 9.5, 0.4],   [2.4, 0.9, 0.8],  fabric),
    ("coffee_table", [12.5, 8.2, 0.225], [1.2, 0.6, 0.45], wood),
    ("armchair",     [8.0, 9.4, 0.45],   [0.8, 0.8, 0.9],  fabric),
    ("tv_cabinet",   [14.65, 7.5, 0.3],  [0.5, 1.6, 0.6],  dark),
    # hallway: a small table at the far end
    ("hall_table",   [14.6, 5.0, 0.4],   [0.6, 0.6, 0.8],  wood),
    # bedroom
    ("bed",          [1.1, 2.0, 0.25],   [2.0, 1.6, 0.5],  white),
    ("wardrobe",     [5.5, 0.35, 1.0],   [2.0, 0.6, 2.0],  wood),
    # bathroom
    ("bath_cabinet", [9.0, 0.3, 0.45],   [1.0, 0.5, 0.9],  white),
    # storage
    ("shelf_1",      [13.0, 0.3, 0.9],   [3.0, 0.5, 1.8],  dark),
    ("shelf_2",      [14.65, 2.0, 0.9],  [0.5, 2.0, 1.8],  dark),
]
for name, centre, size, colour in furniture:
    env.add_obstacle(make_box(name, centre, size, colour))

# a person: pos x=6; pos y=5+MovingBackAndForward between 4.4 and 5.6m; pos z=0.85
env.add_obstacle(make_person("person", ["6.0", "5.0 + 0.6 * sp.sin(0.4 * t)", "0.85"]))

# floor: replace the big default ground plane (200 x 200 m) by a floor exactly under the house.
for body_id in range(pybullet.getNumBodies()):
    if pybullet.getBodyInfo(body_id)[1] == b"plane":
        pybullet.removeBody(body_id)
        break
floor_shape = pybullet.createVisualShape(pybullet.GEOM_BOX, halfExtents=[15.1 / 2, 10.1 / 2, 0.01], rgbaColor=[0.85, 0.75, 0.6, 1.0])
pybullet.createMultiBody(baseMass=0, baseVisualShapeIndex=floor_shape, basePosition=[7.5, 5.0, -0.01])
# ------------------------------------------------------------------ END OF THE HOUSE


# camera: Down overview of the house
pybullet.resetDebugVisualizerCamera(cameraDistance=13, cameraYaw=0, cameraPitch=-65, cameraTargetPosition=[7.5, 5.0, 0.0])

# start configuration, robot: [x, y, theta,  q1, q2, q3, q4, q5, q6, q7]
# robot starts at the west end of the hallway
start = np.array([1.0, 5.0, 0.0,   0.0, -0.6, 0.0, -2.2, 0.0, 1.6, 0.8])
ob, info = env.reset(pos=start)


# Sim. loop
step = 0
crashed = False
try:
    while True:
        action = np.zeros(10) # velocities: [vx, vy, ω, 7 arm joint speeds]
        if not crashed:
            action[0] = 0.5  # drive along the hallway in +x at 0.5 m/s
        ob, reward, terminated, truncated, info = env.step(action)

        if "Collision" in info and not crashed:
            crashed = True
            q = ob["robot_0"]["joint_state"]["position"] # the 10 positions [x, y, θ, q1..q7] of the robot
            print(f"COLLISION at t = {step * env.dt:.1f} s, base x = {q[0]:.2f} m -> stopping")
            print("  ", info["Collision"])

        step += 1
except pybullet.error:
    print("Window closed, bye.")
