import pybullet as p
import pybullet_data
import time

p.connect(p.GUI)

p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)

p.loadURDF("plane.urdf")

car = p.loadURDF(
    "robot_arm.urdf",
    basePosition=[0, 0, 0.2],
    useFixedBase=True
)

while True:
    p.stepSimulation()
    time.sleep(1/240)


# import pybullet as p
# import pybullet_data
# import time
# import os

# p.connect(p.GUI)

# p.setAdditionalSearchPath(pybullet_data.getDataPath())
# p.setGravity(0, 0, -9.81)

# p.loadURDF("plane.urdf")

# urdf_path = os.path.expanduser("~/Robot_simulations_py/src/other_projects/robot_arm.urdf")

# print("Loading:", urdf_path)

# robot = p.loadURDF(
#     urdf_path,
#     basePosition=[0, 0, 0],
#     useFixedBase=True,
#     flags=p.URDF_USE_INERTIA_FROM_FILE
# )

# print("Robot ID:", robot)
# print("Number of joints:", p.getNumJoints(robot))

# for i in range(-1, p.getNumJoints(robot)):

#     if i == -1:
#         name = "base_link"
#     else:
#         name = p.getJointInfo(robot, i)[12].decode()

#     aabb = p.getAABB(robot, i)

#     print("\nLink:", name)
#     print("Bounding box:", aabb)


# # ================= CAMERA SETUP =================

# # Get overall robot bounding box
# all_aabbs = [
#     p.getAABB(robot, i)
#     for i in range(-1, p.getNumJoints(robot))
# ]

# minimum = [
#     min(aabb[0][i] for aabb in all_aabbs)
#     for i in range(3)
# ]

# maximum = [
#     max(aabb[1][i] for aabb in all_aabbs)
#     for i in range(3)
# ]

# center = [
#     (minimum[i] + maximum[i]) / 2
#     for i in range(3)
# ]

# p.resetDebugVisualizerCamera(
#     cameraDistance=1.5,
#     cameraYaw=45,
#     cameraPitch=-30,
#     cameraTargetPosition=center
# )


# # ================= JOINT SLIDERS =================

# joint_sliders = []

# print("\nCreating joint sliders...")

# for i in range(p.getNumJoints(robot)):

#     info = p.getJointInfo(robot, i)

#     joint_name = info[1].decode("utf-8")
#     joint_type = info[2]

#     if joint_type == p.JOINT_REVOLUTE:

#         slider = p.addUserDebugParameter(
#             joint_name,
#             -1.57,
#             1.57,
#             0
#         )

#         joint_sliders.append((i, slider))

#         print("Slider created:", joint_name)


# # ================= SIMULATION LOOP =================

# while p.isConnected():

#     for joint_index, slider in joint_sliders:

#         target_position = p.readUserDebugParameter(slider)

#         p.setJointMotorControl2(
#             bodyUniqueId=robot,
#             jointIndex=joint_index,
#             controlMode=p.POSITION_CONTROL,
#             targetPosition=target_position,
#             force=20
#         )

#     p.stepSimulation()

#     time.sleep(1 / 240)
