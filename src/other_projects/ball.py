import random
import pybullet as p
import other_projects.tuner as tuner

p.connect(p.GUI)
p.setGravity(0, 0, -9.81)
p.resetDebugVisualizerCamera(1.5, 30, -35, [0, 0, 0.5])

size = [0.5, 0.5, 0.01]
plate = p.createMultiBody(0,
    p.createCollisionShape(p.GEOM_BOX, halfExtents=size),
    p.createVisualShape(p.GEOM_BOX, halfExtents=size, rgbaColor=[0.2, 0.5, 0.9, 1]),
    [0, 0, 0.5])
ball = p.createMultiBody(0.1,
    p.createCollisionShape(p.GEOM_SPHERE, radius=0.04),
    p.createVisualShape(p.GEOM_SPHERE, radius=0.04, rgbaColor=[1, 0.4, 0, 1]),
    [0.3, 0.2, 0.56])
p.changeDynamics(ball, -1, activationState=p.ACTIVATION_STATE_DISABLE_SLEEPING)

ix = iy = 0.0


def clamp(v):
    return max(-0.25, min(0.25, v))


def reset():
    global ix, iy
    ix = iy = 0.0
    p.resetBasePositionAndOrientation(plate, [0, 0, 0.5], [0, 0, 0, 1])
    p.resetBasePositionAndOrientation(ball, [0.3, 0.2, 0.56], [0, 0, 0, 1])
    p.resetBaseVelocity(ball, [0, 0, 0], [0, 0, 0])


def push():
    p.resetBaseVelocity(ball, [random.uniform(-0.8, 0.8), random.uniform(-0.8, 0.8), 0])


def step(k):
    global ix, iy
    x, y, z = p.getBasePositionAndOrientation(ball)[0]
    vx, vy, vz = p.getBaseVelocity(ball)[0]
    if z < 0.3:
        reset()
    ix = clamp(ix + x * tuner.DT)
    iy = clamp(iy + y * tuner.DT)
    pitch = -clamp(k["Kp"] * x + k["Ki"] * ix + k["Kd"] * vx)
    roll = clamp(k["Kp"] * y + k["Ki"] * iy + k["Kd"] * vy)
    p.resetBasePositionAndOrientation(plate, [0, 0, 0.5],
                                      p.getQuaternionFromEuler([roll, pitch, 0]))
    return x


tuner.run([("Kp", 4, 1), ("Ki", 2, 0), ("Kd", 3, 0.7)], step, reset, push)