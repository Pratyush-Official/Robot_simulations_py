import pybullet as p
import pybullet_data
import time

p.connect(p.GUI)

p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)

p.loadURDF("plane.urdf")

car = p.loadURDF(
    "car.urdf",
    basePosition=[0, 0, 0.2],
    useFixedBase=True
)

while True:
    p.stepSimulation()
    time.sleep(1/240)