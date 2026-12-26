import math
import random

import pybullet as p
import pybullet_data
import tuner


# ================= SIMULATION SETUP =================

p.connect(p.GUI)
p.setGravity(0, 0, -9.81)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.loadSDF("stadium.sdf")

p.resetDebugVisualizerCamera(
    2.5, 35, -25, [0, 0, 0.8]
)

rotors = [
    (0.15, 0.15),
    (0.15, -0.15),
    (-0.15, 0.15),
    (-0.15, -0.15),
]

INITIAL_POSITION = [0, 0, 0.05]
IDENTITY = [0, 0, 0, 1]


# ================= DRONE BODY =================

hit = p.createCollisionShape(
    p.GEOM_BOX,
    halfExtents=[0.15, 0.15, 0.03]
)

main_visual = p.createVisualShape(
    p.GEOM_BOX,
    halfExtents=[0.13, 0.095, 0.035],
    rgbaColor=[0.075, 0.11, 0.18, 1]
)

drone = p.createMultiBody(
    baseMass=1.0,
    baseCollisionShapeIndex=hit,
    baseVisualShapeIndex=main_visual,
    basePosition=INITIAL_POSITION
)

p.changeDynamics(
    drone,
    -1,
    activationState=p.ACTIVATION_STATE_DISABLE_SLEEPING,
    localInertiaDiagonal=[0.01, 0.01, 0.02]
)


# ================= VISUAL COMPONENTS =================

def attach_visual(
    shape,
    offset,
    color,
    half_extents=None,
    radius=None,
    length=None,
    euler=(0, 0, 0)
):
    kwargs = {
        "shapeType": shape,
        "rgbaColor": color
    }

    if half_extents is not None:
        kwargs["halfExtents"] = half_extents

    if radius is not None:
        kwargs["radius"] = radius

    if length is not None:
        kwargs["length"] = length

    visual = p.createVisualShape(**kwargs)

    local_orientation = p.getQuaternionFromEuler(euler)

    part_position = [
        INITIAL_POSITION[i] + offset[i]
        for i in range(3)
    ]

    part = p.createMultiBody(
        baseMass=0,
        baseVisualShapeIndex=visual,
        basePosition=part_position,
        baseOrientation=local_orientation
    )

    p.createConstraint(
        parentBodyUniqueId=drone,
        parentLinkIndex=-1,
        childBodyUniqueId=part,
        childLinkIndex=-1,
        jointType=p.JOINT_FIXED,
        jointAxis=[0, 0, 0],
        parentFramePosition=offset,
        childFramePosition=[0, 0, 0],
        parentFrameOrientation=local_orientation,
        childFrameOrientation=IDENTITY
    )


# Upper armored panel
attach_visual(
    p.GEOM_BOX,
    [-0.005, 0, 0.035],
    [0.12, 0.19, 0.27, 1],
    half_extents=[0.085, 0.065, 0.012]
)

# Front nose
attach_visual(
    p.GEOM_BOX,
    [0.135, 0, -0.005],
    [0.16, 0.22, 0.29, 1],
    half_extents=[0.025, 0.045, 0.025]
)

# Camera lens
attach_visual(
    p.GEOM_SPHERE,
    [0.16, 0, -0.005],
    [0.05, 0.85, 1.0, 1],
    radius=0.018
)


# ================= ROTORS AND ARMS =================

for x, y in rotors:

    angle = math.atan2(y, x)

    # Reinforced arms
    attach_visual(
        p.GEOM_BOX,
        [x * 0.53, y * 0.53, 0.015],
        [0.12, 0.16, 0.23, 1],
        half_extents=[0.105, 0.018, 0.018],
        euler=(0, 0, angle)
    )

    # Rotor hubs
    attach_visual(
        p.GEOM_CYLINDER,
        [x, y, 0.045],
        [0.18, 0.22, 0.28, 1],
        radius=0.025,
        length=0.035
    )

    # Propeller blade 1
    attach_visual(
        p.GEOM_BOX,
        [x, y, 0.068],
        [0.12, 0.82, 0.95, 0.95],
        half_extents=[0.095, 0.009, 0.003],
        euler=(0, 0, angle)
    )

    # Propeller blade 2
    attach_visual(
        p.GEOM_BOX,
        [x, y, 0.069],
        [0.12, 0.82, 0.95, 0.95],
        half_extents=[0.095, 0.009, 0.003],
        euler=(0, 0, angle + math.pi / 2)
    )

    # Navigation LEDs
    led_color = (
        [0.15, 1.0, 0.35, 1]
        if y > 0
        else [1.0, 0.25, 0.12, 1]
    )

    attach_visual(
        p.GEOM_SPHERE,
        [x * 0.72, y * 0.72, 0.035],
        led_color,
        radius=0.012
    )


# ================= LANDING GEAR =================

for x in (-0.09, 0.09):

    for y in (-0.075, 0.075):

        attach_visual(
            p.GEOM_CYLINDER,
            [x, y, -0.045],
            [0.12, 0.14, 0.18, 1],
            radius=0.008,
            length=0.075
        )


# Landing skids
for y in (-0.12, 0.12):

    attach_visual(
        p.GEOM_BOX,
        [0, y, -0.085],
        [0.10, 0.12, 0.16, 1],
        half_extents=[0.12, 0.009, 0.009]
    )


# ================= PID CONTROLLER =================

integral = 0.0


def clamp(v, limit):
    return max(-limit, min(limit, v))


def reset():

    global integral

    integral = 0.0

    p.resetBasePositionAndOrientation(
        drone,
        INITIAL_POSITION,
        IDENTITY
    )

    p.resetBaseVelocity(
        drone,
        [0, 0, 0],
        [0, 0, 0]
    )


def push():

    p.resetBaseVelocity(
        drone,
        [
            random.uniform(-1, 1),
            random.uniform(-1, 1),
            -0.5
        ],
        [
            random.uniform(-3, 3),
            random.uniform(-3, 3),
            0
        ]
    )


def step(k):

    global integral

    pos, orn = p.getBasePositionAndOrientation(drone)
    v, w = p.getBaseVelocity(drone)

    roll, pitch, yaw = p.getEulerFromQuaternion(orn)

    error = k["height"] - pos[2]

    integral = clamp(
        integral + error * tuner.DT,
        2
    )

    thrust = (
        9.81
        + k["Kp"] * error
        + k["Ki"] * integral
        - k["Kd"] * v[2]
    )

    roll_target = clamp(
        0.1 * pos[1] + 0.15 * v[1],
        0.3
    )

    pitch_target = clamp(
        -0.1 * pos[0] - 0.15 * v[0],
        0.3
    )

    tx = (
        1.0 * (roll_target - roll)
        - 0.2 * w[0]
    )

    ty = (
        1.0 * (pitch_target - pitch)
        - 0.2 * w[1]
    )

    for x, y in rotors:

        force = (
            thrust / 4
            + tx / (4 * y)
            - ty / (4 * x)
        )

        force = max(0, min(8, force))

        p.applyExternalForce(
            drone,
            -1,
            [0, 0, force],
            [x, y, 0],
            p.LINK_FRAME
        )

    return error


# ================= RUN TUNER =================

try:

    tuner.run(
        [
            ("Kp", 40, 10),
            ("Ki", 20, 2),
            ("Kd", 20, 5),
            ("height", 2, 1)
        ],
        step,
        reset,
        push
    )

except KeyboardInterrupt:

    print("\nSimulation stopped by user.")

finally:

    p.disconnect()