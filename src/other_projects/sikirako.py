import time
import pybullet as p
import pybullet_data

p.connect(p.GUI)         # start the simulator with a window
p.setGravity(0, 0, -9.81)  # pull along x, y, z. Negative z = downward

p.setAdditionalSearchPath(pybullet_data.getDataPath())  # "also look for files in this folder"

p.loadURDF("plane.urdf")             # add a floor
p.loadURDF("r2d2.urdf", [0, 0, 1])   # add R2D2, 1 metre up

while p.isConnected():
    p.stepSimulation()
    time.sleep(1./240.)

p.disconnect()

