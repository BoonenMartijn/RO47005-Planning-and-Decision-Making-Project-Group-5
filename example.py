"""
example.py - first tryout of gym_envs_urdf (urdfenvs) with a mobile manipulator.

Robot: "Albert" = a differential-drive base (like a small car-ish robot that
can drive forward and turn) with a 7-joint Franka Panda arm on top.

What this script shows:
  1. how to create the robot and the environment
  2. how to add an obstacle
  3. the simulation loop: read the state -> compute an action -> env.step()
  4. a very simple controller that drives the base to a goal point
     while slowly moving one arm joint
"""

import numpy as np
from urdfenvs.urdf_common.urdf_env import UrdfEnv
from urdfenvs.robots.generic_urdf.generic_diff_drive_robot import GenericDiffDriveRobot
from mpscenes.obstacles.sphere_obstacle import SphereObstacle  # installed together with urdfenvs


# GenericDiffDriveRobot = any URDF robot with a differential-drive base.
# The wheel settings tell urdfenvs which joints are the wheels of Albert.
robot = GenericDiffDriveRobot(
    urdf="albert.urdf",          # built-in robot model, downloaded automatically
    mode="vel",                  # we command VELOCITIES (other modes: "acc", "tor")
    actuated_wheels=["wheel_right_joint", "wheel_left_joint"],
    castor_wheels=["rotacastor_right_joint", "rotacastor_left_joint"],
    wheel_radius=0.08,
    wheel_distance=0.494,
    spawn_rotation=0,
    facing_direction="-y",
)

DT = 0.01  # simulation time step in seconds (100 Hz)
env = UrdfEnv(robots=[robot], dt=DT, render=True)  # render=True opens the PyBullet window

# Size of the action vector. For Albert with velocity control this is 9:
#   action[0]   = forward velocity of the base   [m/s]
#   action[1]   = turning (angular) velocity      [rad/s]
#   action[2:9] = velocities of the 7 arm joints  [rad/s]
n_actions = env.n()
print(f"Action vector has {n_actions} entries")

# Start configuration (10 numbers):
#   [x, y, heading, arm joint 1 ... arm joint 7]
start_pos = np.array([0.0, 0.0, 0.0,               # base at origin, heading 0
                      0.0, 0.0, 0.0, -1.5, 0.0, 1.8, 0.5])  # a comfortable arm pose
result = env.reset(pos=start_pos)
ob = result[0] if isinstance(result, tuple) else result  # newer versions return (ob, info)

sphere = SphereObstacle(
    name="sphere_1",
    content_dict={
        "type": "sphere",
        "geometry": {"position": [2.0, 1.5, 0.0], "radius": 0.4},
        "rgba": [1.0, 0.2, 0.2, 1.0],
    },
)
env.add_obstacle(sphere)

# (This does NOT avoid the obstacle - that is what your real planner is for!)
GOAL = np.array([3.0, 0.0])  # goal position (x, y) in metres


def simple_controller(ob, t):
    """Turn towards the goal and drive to it; wave one arm joint."""
    state = ob["robot_0"]["joint_state"]["position"]
    x, y, heading = state[0], state[1], state[2]

    action = np.zeros(n_actions)

    # --- base: proportional controller towards the goal ---
    dx, dy = GOAL[0] - x, GOAL[1] - y
    distance = np.hypot(dx, dy)
    angle_to_goal = np.arctan2(dy, dx)
    angle_error = np.arctan2(np.sin(angle_to_goal - heading),
                             np.cos(angle_to_goal - heading))  # wrap to [-pi, pi]

    if distance > 0.05:
        action[0] = min(0.5, 0.8 * distance) * np.cos(angle_error)  # forward speed
        action[1] = 1.5 * angle_error                               # turning speed

    # --- arm: rotate the first arm joint back and forth ---
    action[2] = 0.5 * np.sin(0.5 * t)

    return action, distance


N_STEPS = 2000  # 2000 steps * 0.01 s = 20 seconds of simulated time

for step in range(N_STEPS):
    t = step * DT
    action, distance = simple_controller(ob, t)

    ob, *_ = env.step(action)   # simulate one time step

    if step % 100 == 0:        # print the state once per simulated second
        pos = ob["robot_0"]["joint_state"]["position"]
        print(f"t = {t:5.1f} s | base x = {pos[0]:5.2f}, y = {pos[1]:5.2f}, "
              f"heading = {pos[2]:5.2f} | distance to goal = {distance:.2f} m")

    if distance < 0.05:
        print(f"Goal reached after {t:.1f} s!")
        break

env.close()