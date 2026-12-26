# import pybullet as p
# import pybullet_data
# import time
# import os

# p.connect(p.GUI)
# p.setAdditionalSearchPath(pybullet_data.getDataPath())
# p.setGravity(0, 0, -9.81)

# p.loadURDF("plane.urdf")

# urdf_path = os.path.abspath("line_follower.urdf")
# robot = p.loadURDF(urdf_path, basePosition=[0, 0, 0.5])

# while p.isConnected():
#     p.stepSimulation()
#     time.sleep(1 / 240)

import pybullet as p
import pybullet_data
import time
import math

p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)
p.loadURDF("plane.urdf")

robot = p.loadURDF("line_follower.urdf", basePosition=[0, 0, 0.15])
p.changeDynamics(robot, 2, lateralFriction=0.01)  # front wheel slides

# 1. Draw the line (a circle)
CX, CY, R = -3.97, 0, 4
points = [[CX + R*math.cos(a/50*2*math.pi), CY + R*math.sin(a/50*2*math.pi), 0.01]
          for a in range(51)]
for a, b in zip(points, points[1:]):
    p.addUserDebugLine(a, b, [0, 0, 0], lineWidth=5)

SPEED = 5   # wheel speed
KP = 10     # how hard to turn

while p.isConnected():
    # 2. SENSE: where is the sensor (front of the robot)?
    pos, orn = p.getBasePositionAndOrientation(robot)
    sensor, _ = p.multiplyTransforms(pos, orn, [0, 0.9, 0], [0, 0, 0, 1])

    # 3. THINK: how far is it from the line?
    error = math.hypot(sensor[0] - CX, sensor[1] - CY) - R
    turn = KP * error

    # 4. ACT: set wheel speeds (joint 1 = left, joint 0 = right)
    p.setJointMotorControl2(robot, 1, p.VELOCITY_CONTROL,
                            targetVelocity=-(SPEED - turn), force=10)
    p.setJointMotorControl2(robot, 0, p.VELOCITY_CONTROL,
                            targetVelocity=-(SPEED + turn), force=10)

    p.stepSimulation()
    time.sleep(1 / 240)