import pybullet as p
import time
import pybullet_data
import numpy as np

physicsClient = p.connect(p.GUI)#or p.DIRECT for non-graphical version
p.setAdditionalSearchPath(pybullet_data.getDataPath()) #optionally
p.setGravity(0,0,-9.81)
groundId = p.loadURDF("plane.urdf") #loading the urdf file with all the stl part
robotStartPos = [0,0,0] #Position of the robot
robotStartOrientation = p.getQuaternionFromEuler([0,0,0])
robotId = p.loadURDF("Myrobot.urdf",robotStartPos, robotStartOrientation,useFixedBase= 1,flags=1)

mode = p.POSITION_CONTROL
hip_left = 0
hip_right =7
leg_top_left = 1
leg_top_right = 8
leg_bottom_left = 2
leg_bottom_right = 9

num_links = p.getNumJoints(robotId)
for i in range(num_links):
    link_info = p.getJointInfo(robotId, i)
    link_name = link_info[12].decode("utf-8")
    link_index = link_info[0]
    print("Link {}: name='{}', index={}".format(i, link_name, link_index))

#p.createConstraint(robotId, -1, robotId, 3, p.JOINT_PRISMATIC, [0,0, 0],[0,0, 0],[0,0, 0])
#p.createConstraint(robotId, -1, robotId, 10, p.JOINT_PRISMATIC, [0, 0, 0],[0,0, 0],[0,0, 0])

p.createConstraint(robotId, 1, robotId, 5, p.JOINT_POINT2POINT, [0,0, 0],[0,-0.00012,-0.03004],[0.02517,0.0002,0])
p.createConstraint(robotId, 3, robotId, 6, p.JOINT_POINT2POINT, [0, 0, 0],[-0.04483,-0.00156,0.01664],[0,0,-0.0666])
p.createConstraint(robotId, 8, robotId, 12, p.JOINT_POINT2POINT, [0,0, 0],[0,0.00012,-0.03004],[0.02517,-0.0002,0])
p.createConstraint(robotId, 10, robotId, 13, p.JOINT_POINT2POINT, [0, 0, 0],[-0.04483,-0.000025,0.01664],[0,0,-0.0666])

p.createConstraint(robotId, 8, robotId, 12, p.JOINT_POINT2POINT, [0,0, 0],[0,-0.00012,-0.03004],[0.02517,0.0002,0])
p.createConstraint(robotId, 10, robotId, 13, p.JOINT_POINT2POINT, [0, 0, 0],[-0.04483,-0.00156,0.01664],[0,0,-0.0666])
p.createConstraint(robotId, 1, robotId, 5, p.JOINT_POINT2POINT, [0,0, 0],[0,0.00012,-0.03004],[0.02517,-0.0002,0])
p.createConstraint(robotId, 3, robotId, 6, p.JOINT_POINT2POINT, [0, 0, 0],[-0.04483,-0.000025,0.01664],[0,0,-0.0666])
for i in range(10000):
    p.stepSimulation()
    #p.setJointMotorControl2(robotId, hip_left, controlMode=mode, targetPosition=0.2+0.349*np.sin(i*0.01))
    #p.setJointMotorControl2(robotId, hip_right, controlMode=mode, targetPosition=-0.2+0.349*np.sin(i*0.01+np.pi))

    #Initial Movement
    p.setJointMotorControl2(robotId, leg_top_left, controlMode=mode, targetPosition= 0.349 * np.sin(i * 0.01))
    p.setJointMotorControl2(robotId, leg_top_right, controlMode=mode, targetPosition= 0.349 * np.sin(i * 0.01+np.pi))
    p.setJointMotorControl2(robotId, leg_bottom_left, controlMode=mode, targetPosition= 0.349 * np.sin(i * 0.01))
    p.setJointMotorControl2(robotId, leg_bottom_right, controlMode=mode, targetPosition= 0.349 * np.sin(i * 0.01+np.pi))

    # p.setJointMotorControl2(robotId, hip_left, controlMode=mode, targetPosition=0)
    # p.setJointMotorControl2(robotId, hip_right, controlMode=mode, targetPosition=-0)
    # p.setJointMotorControl2(robotId, leg_top_left, controlMode=mode, targetPosition= 0)
    # p.setJointMotorControl2(robotId, leg_top_right, controlMode=mode, targetPosition= 0)
    # p.setJointMotorControl2(robotId, leg_bottom_left, controlMode=mode, targetPosition= 0)
    # p.setJointMotorControl2(robotId, leg_bottom_right, controlMode=mode, targetPosition= 0)
    time.sleep(1./240.)

robotPos, robotOrn = p.getBasePositionAndOrientation(robotId)
print(robotPos, robotOrn)
p.disconnect()
