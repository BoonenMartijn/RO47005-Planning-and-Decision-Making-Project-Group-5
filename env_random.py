"""Random test environment: default ground plane + random obstacles from a seed.

Everything stays inside x, y in [-5, 5] m (the original mobilePanda limits),
so the normal robot file is enough here (no big_robot.py needed).
"""

import argparse

import numpy as np
import pybullet
from mpscenes.obstacles.box_obstacle import BoxObstacle
from mpscenes.obstacles.dynamic_cylinder_obstacle import DynamicCylinderObstacle
from urdfenvs.robots.generic_urdf import GenericUrdfReacher
from urdfenvs.urdf_common.urdf_env import UrdfEnv

AREA = 4.5
ROBOT_CLEARANCE = 0.6 # keep obstacles at least this far from the start and the goal [m]
ARM_STOWED = [0.0, -0.6, 0.0, -2.2, 0.0, 1.6, 0.8] # starting pose arm
PERSON_RADIUS = 0.25
PERSON_MARGIN = 0.1 # extra space between the person and a box [m]


def distance_point_to_box(point, box):
    """Shortest distance (top view) from a point to the edge of a box. 0 if the point is inside."""
    half = box["size"] / 2
    outside = np.maximum(np.abs(point - box["centre"]) - half, 0.0)  # how far outside in x and in y
    return np.linalg.norm(outside)


def walking_line_is_free(middle, amplitude, boxes):
    """True if the person can walk the whole line without touching a box."""
    for s in np.linspace(-1.0, 1.0, 50):
        point = middle + s * amplitude
        for box in boxes:
            if distance_point_to_box(point, box) < PERSON_RADIUS + PERSON_MARGIN:
                return False
    return True


# ------------------------------------------------------------------ random scenario
def generate_scenario(seed, n_boxes=8, n_people=1):
    """Make a random scene. Returns a plain dictionary, no simulator involved."""
    rng = np.random.default_rng(seed)   # all randomness comes from here -> same seed, same scene

    # start on the left side, goal on the right side, so the robot has to cross the area
    start = np.array([-4.0, rng.uniform(-3.5, 3.5)])
    goal = np.array([4.0, rng.uniform(-3.5, 3.5)])

    # boxes: random size and position, try again if it is too close to start, goal or another box
    boxes = []
    while len(boxes) < n_boxes:
        size = rng.uniform(0.3, 1.0, size=2)                 # x and y size [m]
        centre = rng.uniform(-AREA + 0.5, AREA - 0.5, size=2)
        half = size / 2
        too_close_to_start_goal = any(
            np.all(np.abs(p - centre) < half + ROBOT_CLEARANCE) for p in (start, goal))
        overlaps_box = any(
            np.all(np.abs(b["centre"] - centre) < half + b["size"] / 2 + 0.1) for b in boxes)
        if not too_close_to_start_goal and not overlaps_box:
            boxes.append({"centre": centre, "size": size, "height": rng.uniform(0.4, 1.2)})

    # people: walk back and forth on a straight line: position(t) = middle + amplitude * sin(speed_factor * t)
    people = []
    while len(people) < n_people:
        middle = rng.uniform(-2.5, 2.5, size=2)
        angle = rng.uniform(0, np.pi)
        length = rng.uniform(1.0, 2.0)                      # half the walking distance [m]
        amplitude = length * np.array([np.cos(angle), np.sin(angle)])
        speed = rng.uniform(0.3, 0.8)
        start_pos = middle + amplitude * np.sin(0.0)
        # The person spawns at start_pos, which lies on the walking line, so checking the
        # whole line covers both "not spawned in a box" and "not walking through a box".
        if np.linalg.norm(start_pos - start) > 1.5 and walking_line_is_free(middle, amplitude, boxes):
            people.append({"middle": middle, "amplitude": amplitude, "omega": speed / length})

    return {"seed": seed, "start": start, "goal": goal, "boxes": boxes, "people": people}


# ------------------------------------------------------------------ build the simulation from a scenario
def make_env(scenario, render=False, dt=0.05):
    """Create the gym_envs_urdf environment for a scenario. Returns (env, ob)."""
    robot = GenericUrdfReacher(urdf="mobilePanda.urdf", mode="vel")
    env = UrdfEnv(robots=[robot], dt=dt, render=render)

    for i, b in enumerate(scenario["boxes"]):
        x, y = float(b["centre"][0]), float(b["centre"][1])
        size_x, size_y, height = float(b["size"][0]), float(b["size"][1]), float(b["height"])
        env.add_obstacle(BoxObstacle(name=f"box_{i}", content_dict={
            "type": "box", "movable": False,
            "geometry": {"position": [x, y, height / 2],
                         "length": size_x, "width": size_y, "height": height},
            "rgba": [0.9, 0.5, 0.1, 1.0],
        }))

    for i, p in enumerate(scenario["people"]):
        mx, my = p["middle"]
        ax, ay = p["amplitude"]
        w = p["omega"]
        env.add_obstacle(DynamicCylinderObstacle(name=f"person_{i}", content_dict={
            "type": "cylinder", "movable": False,
            "geometry": {"trajectory": [f"{mx} + {ax} * sp.sin({w} * t)",
                                        f"{my} + {ay} * sp.sin({w} * t)", "0.85"],
                         "radius": 0.25, "height": 1.7},
            "rgba": [0.2, 0.4, 0.9, 1.0],
        }))

    # goal position: a green ball
    goal_ball = pybullet.createVisualShape(pybullet.GEOM_SPHERE, radius=0.15, rgbaColor=[0, 1, 0, 0.8])
    pybullet.createMultiBody(baseMass=0, baseVisualShapeIndex=goal_ball,
                             basePosition=[scenario["goal"][0], scenario["goal"][1], 0.15])

    if render:  # camera above the area, looking down
        pybullet.resetDebugVisualizerCamera(cameraDistance=11, cameraYaw=0, cameraPitch=-70,
                                            cameraTargetPosition=[0, 0, 0])

    start = np.array([scenario["start"][0], scenario["start"][1], 0.0] + ARM_STOWED)
    ob, info = env.reset(pos=start)
    return env, ob



if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args()

    scenario = generate_scenario(args.seed)
    print(f"seed {args.seed}: start {np.round(scenario['start'], 2)}, goal {np.round(scenario['goal'], 2)}, "
          f"{len(scenario['boxes'])} boxes, {len(scenario['people'])} people")
    env, ob = make_env(scenario, render=True)
    try:
        while True:
            env.step(np.zeros(10))   # robot stands still.
    except pybullet.error:
        print("Window closed, bye.")
