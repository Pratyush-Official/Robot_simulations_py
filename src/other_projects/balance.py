import pybullet as p
import pybullet_data
import other_projects.tuner as tuner

wheels = ""
for name, y in (("left", 0.13), ("right", -0.13)):
    wheels += f'''
  <link name="{name}">
    <inertial><mass value="0.1"/><inertia ixx="0.0002" iyy="0.0003" izz="0.0002" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><origin rpy="1.5708 0 0"/><geometry><cylinder radius="0.08" length="0.04"/></geometry></visual>
    <collision><origin rpy="1.5708 0 0"/><geometry><cylinder radius="0.08" length="0.04"/></geometry></collision>
  </link>
  <joint name="{name}_j" type="continuous">
    <parent link="base"/><child link="{name}"/>
    <origin xyz="0 {y} -0.2"/><axis xyz="0 1 0"/>
  </joint>'''

with open("balancer.urdf", "w") as f:
    f.write(f'''<robot name="balancer">
  <link name="base">
    <inertial><mass value="1"/><inertia ixx="0.011" iyy="0.009" izz="0.004" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><geometry><box size="0.1 0.2 0.3"/></geometry></visual>
    <collision><geometry><box size="0.1 0.2 0.3"/></geometry></collision>
  </link>{wheels}
</robot>''')

p.connect(p.GUI)
p.setGravity(0, 0, -9.81)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.loadURDF("plane.urdf")
bot = p.loadURDF("balancer.urdf", [0, 0, 0.28], flags=p.URDF_USE_INERTIA_FROM_FILE)
p.resetDebugVisualizerCamera(1.5, 0, -15, [0, 0, 0.3])
for j in (0, 1):
    p.changeDynamics(bot, j, lateralFriction=1.0)
    p.setJointMotorControl2(bot, j, p.VELOCITY_CONTROL, force=0)  # free the motors

integral = 0.0


def reset():
    global integral
    integral = 0.0
    p.resetBasePositionAndOrientation(bot, [0, 0, 0.28], p.getQuaternionFromEuler([0, 0.05, 0]))
    p.resetBaseVelocity(bot, [0, 0, 0], [0, 0, 0])
    for j in (0, 1):
        p.resetJointState(bot, j, 0, 0)


def push():
    p.resetBaseVelocity(bot, angularVelocity=[0, 1.5, 0])


def step(k):
    global integral
    pos, orn = p.getBasePositionAndOrientation(bot)
    linear, angular = p.getBaseVelocity(bot)
    pitch = p.getEulerFromQuaternion(orn)[1]
    target = max(-0.15, min(0.15, -0.05 * pos[0] - 0.1 * linear[0]))  # lean back toward start
    error = pitch - target
    integral = max(-0.5, min(0.5, integral + error * tuner.DT))
    torque = k["Kp"] * error + k["Ki"] * integral + k["Kd"] * angular[1]
    torque = max(-5, min(5, torque))
    for j in (0, 1):
        p.setJointMotorControl2(bot, j, p.TORQUE_CONTROL, force=torque)
    return error


tuner.run([("Kp", 40, 10), ("Ki", 20, 0), ("Kd", 4, 0.8)], step, reset, push)