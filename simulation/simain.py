import pybullet as p
import pybullet_data
import time
import os
import numpy as np
import math
import cv2
import random

# Start PyBullet in GUI mode
physicsClient = p.connect(p.GUI)
# Add PyBullet's built-in data path for plane.urdf etc.
p.setAdditionalSearchPath(pybullet_data.getDataPath())

#### Loading urdfs

# Load your robot with resolved mesh paths
planeId = p.loadURDF("plane.urdf")

urdf_path = os.path.abspath(r"simulation\urdfs\fanuc_crx10ia_support\urdf\crx10ial.urdf")
robotId = p.loadURDF(urdf_path, basePosition=[0, 0, 0], baseOrientation=[0, 0, -1, 1], useFixedBase=True)
# Load a table
tableId = p.loadURDF("simulation/table1.urdf", basePosition=[0, 1, 0])

# Inital orientation of the robot
initial_joints = [
    0.0,
    -math.pi/4,
    2*math.pi/3,
    0.0,
    math.pi/2,
    0.0
]

for joint_id, q in enumerate(initial_joints):
    p.resetJointState(robotId, joint_id, q)

# Random object
list_dir = os.listdir("simulation/urdfs/Objects")
obj_ind = random.randint(0, len(list_dir) - 1)
print(f"Selected object: {list_dir[obj_ind]}")
objId = p.loadURDF(f"simulation/urdfs/Objects/{list_dir[obj_ind]}", basePosition=[0, 1.05, 0.5])

### Camera
CAMERA_LINK = 11
projection_matrix = p.computeProjectionMatrixFOV(
    fov=60,
    aspect=640/480,
    nearVal=0.01,
    farVal=5.0
)


# Set gravity
p.setGravity(0, 0, -9.81)

# Run simulation loop
for i in range(10000):

    p.stepSimulation()

    link_state = p.getLinkState(robotId, CAMERA_LINK)

    camera_pos = np.array(link_state[4])
    camera_ori = link_state[5]

    rot = np.array(
        p.getMatrixFromQuaternion(camera_ori)
    ).reshape(3,3)

    forward = rot[:,2]
    up = rot[:,1]

    target = camera_pos + 0.5 * forward

    view_matrix = p.computeViewMatrix(
        cameraEyePosition=camera_pos,
        cameraTargetPosition=target,
        cameraUpVector=up
    )

    width, height, rgb, depth, seg = p.getCameraImage(
        width=640,
        height=480,
        viewMatrix=view_matrix,
        projectionMatrix=projection_matrix,
        renderer=p.ER_TINY_RENDERER
    )

    p.addUserDebugLine(
    camera_pos,
    target,
    [1,0,0],
    3,
    0.05
)

    # Convert to numpy array with correct dtype
    rgb_array = np.array(rgb, dtype=np.uint8)
    rgb_array = rgb_array.reshape((height, width, 4))[:, :, :3]  # drop alpha channel
    
    cv2.imshow("Wrist Camera", rgb_array)
    cv2.waitKey(1)

    time.sleep(1./240.)
