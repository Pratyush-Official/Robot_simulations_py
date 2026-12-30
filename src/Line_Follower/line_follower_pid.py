import math, time
import numpy as np
import pybullet as p

BASE = 6                      # forward speed
KP, KI, KD = 4, 0, 8

p.connect(p.GUI)
p.setGravity(0, 0, -9.81)

folder = "/home/jeff/Robot_simulations_py/src/Line_Follower/"
p.loadURDF(folder + "line_world.urdf", useFixedBase=True)
robot = p.loadURDF(folder + "line_follower.urdf", [0, -0.07, 0.2],
                   p.getQuaternionFromEuler([0, 0, -math.pi / 2]))
p.changeDynamics(robot, 2, lateralFriction=0)

def on_line(sensor):
    pos, orient = p.getBasePositionAndOrientation(robot)
    (x, y, _), _ = p.multiplyTransforms(pos, orient, sensor, [0, 0, 0, 1])
    view = p.computeViewMatrix([x, y, 0.02], [x, y, 0], [1, 0, 0])
    proj = p.computeProjectionMatrixFOV(10, 1, 0.001, 1)
    image = p.getCameraImage(1, 1, view, proj, renderer=p.ER_TINY_RENDERER)[2]
    return np.ravel(image)[0] < 100

def drive(left, right):
    p.setJointMotorControl2(robot, 1, p.VELOCITY_CONTROL, targetVelocity=-left, force=20)
    p.setJointMotorControl2(robot, 0, p.VELOCITY_CONTROL, targetVelocity=-right, force=20)

error, last_error, total = 0, 0, 0

while p.isConnected():
    seen = [i for i in [-2, -1, 0, 1, 2] if on_line([i * 0.05, 0.9, 0])]
    if seen:                  # if line is lost, keep the old error
        error = sum(seen) / len(seen)

    total += error
    correction = KP * error + KI * total + KD * (error - last_error)
    last_error = error

    drive(BASE + correction, BASE - correction)

    for _ in range(4):
        p.stepSimulation()
    time.sleep(1 / 240)