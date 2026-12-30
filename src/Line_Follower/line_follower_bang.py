import math
import time
import numpy as np
import pybullet as p

RIGHT, LEFT, FRONT = 0, 1, 2
FAST, TURN = 5, 25      

LEFT_S  = [-0.1, 0.9, 0]
MID_S   = [ 0.0, 0.9, 0]
RIGHT_S = [ 0.1, 0.9, 0]

p.connect(p.GUI)
p.setGravity(0, 0, -9.81)

folder = "/home/jeff/Robot_simulations_py/src/Line_Follower/"
p.loadURDF(folder + "line_world.urdf", useFixedBase=True)
robot = p.loadURDF(folder + "line_follower.urdf", [0, -0.07, 0.2],
                   p.getQuaternionFromEuler([0, 0, -math.pi / 2]))

p.changeDynamics(robot, FRONT, lateralFriction=0)

def on_line(sensor):
    pos, orient = p.getBasePositionAndOrientation(robot)
    point, _ = p.multiplyTransforms(pos, orient, sensor, [0, 0, 0, 1])
    x, y = point[0], point[1]

    view = p.computeViewMatrix([x, y, 0.02], [x, y, 0], [1, 0, 0])
    proj = p.computeProjectionMatrixFOV(10, 1, 0.001, 1)
    image = p.getCameraImage(1, 1, view, proj, renderer=p.ER_TINY_RENDERER)[2]

    black = np.ravel(image)[0] < 100
    color = [0, 1, 0] if black else [1, 0, 0]   # green = sees line
    p.addUserDebugLine([x, y, 0], [x, y, 0.3], color, lifeTime=0.1)
    return black

def drive(left, right):
    p.setJointMotorControl2(robot, LEFT, p.VELOCITY_CONTROL, targetVelocity=-left, force=100)    # changed
    p.setJointMotorControl2(robot, RIGHT, p.VELOCITY_CONTROL, targetVelocity=-right, force=100)  # changed

BRAKE_SPEED, BRAKE_STEPS = 3, 8    # how hard, how long
straight = True

while p.isConnected():
    L = on_line(LEFT_S)
    M = on_line(MID_S)
    R = on_line(RIGHT_S)

    if (L or R) and straight:                 # brake once
        drive(-BRAKE_SPEED, -BRAKE_SPEED)
        for _ in range(BRAKE_STEPS):
            p.stepSimulation()
            time.sleep(1 / 240)
        straight = False

    if L:
        drive(0, TURN)        # turn left
    elif R:
        drive(TURN, 0)        # turn right
    elif M:
        drive(FAST, FAST)     # go straight
        straight = True

    for _ in range(16):
        p.stepSimulation()
        time.sleep(1 / 240)