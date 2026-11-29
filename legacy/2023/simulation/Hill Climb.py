import mujoco as mujoco
import pybullet as p
import time
import pybullet_data
import numpy as np
import math
import random

def motion_angle(para,w,i):
    return para[0]+para[1]*np.sin(w * i+para[2])

def random_para():
    para_list = []
    for i in range(6):
        a = random.uniform(-0.5,0.5)
        b = random.uniform(-1,1)
        c = random.uniform(0,2*np.pi)
        para = [a,b,c]
        para_list.append(para)
    return para_list
def mutate(para):
    a = random.choice([0,1,2,3,4,5])
    b = random.choice([0,1,2])
    if b == 0:
        para[a][b] = random.uniform(-0.5,0.5)
    elif b == 1:
        para[a][b] = random.uniform(-1,1)
    elif b == 2:
        para[a][b] = random.uniform(0,2*np.pi)
    return para

#physicsClient = p.connect(p.GUI)  # or p.DIRECT for non-graphical version
physicsClient = p.connect(p.DIRECT)
p.setAdditionalSearchPath(pybullet_data.getDataPath())  # optionally
p.setGravity(0, 0, -9.81)
groundId = p.loadURDF("plane.urdf")
robotStartPos = [0, 0, 0]
robotStartOrientation = p.getQuaternionFromEuler([0, 0, 0])
robotId = p.loadURDF("Myrobot.urdf", robotStartPos, robotStartOrientation, useFixedBase=0)

mode = p.POSITION_CONTROL
num_iteration = 100000
best_dis = 0
best_vel = 0
freq = 1


hip_left = 0
hip_right =7
leg_top_left = 1
leg_top_right =8
leg_bottom_left =2
leg_bottom_right =9


p.createConstraint(robotId, 1, robotId, 5, p.JOINT_POINT2POINT, [0,1, 0],[0,-0.00012,-0.03004],[0.02517,0.0002,0])
p.createConstraint(robotId, 3, robotId, 6, p.JOINT_POINT2POINT, [0, 1, 0],[-0.04483,-0.00156,0.01664],[0,0,-0.0666])
p.createConstraint(robotId, 8, robotId, 12, p.JOINT_POINT2POINT, [0,1, 0],[0,0.00012,-0.03004],[0.02517,-0.0002,0])
p.createConstraint(robotId, 10, robotId, 13, p.JOINT_POINT2POINT, [0, 1, 0],[-0.04483,-0.000025,0.01664],[0,0,-0.0666])
p.createConstraint(robotId, 1, robotId, 5, p.JOINT_POINT2POINT, [0,1, 0],[0,-0.00012,-0.03004],[0.02517,0.0002,0])
p.createConstraint(robotId, 3, robotId, 6, p.JOINT_POINT2POINT, [0, 1, 0],[-0.04483,-0.00156,0.01664],[0,0,-0.0666])
p.createConstraint(robotId, 8, robotId, 12, p.JOINT_POINT2POINT, [0,1, 0],[0,0.00012,-0.03004],[0.02517,-0.0002,0])
p.createConstraint(robotId, 10, robotId, 13, p.JOINT_POINT2POINT, [0, 1, 0],[-0.04483,-0.000025,0.01664],[0,0,-0.0666])

orgPos, orgOrn = p.getBasePositionAndOrientation(robotId)


num_joints = p.getNumJoints(robotId)
joint_pos = []
joint_vel = []
for i in range(num_joints):
    joint_info = p.getJointInfo(robotId, i)
    joint_type = joint_info[2]
    joint_state = p.getJointState(robotId, i)
    jpos = joint_state[0]
    jvel = joint_state[1]
    joint_pos.append(jpos)
    joint_vel.append(jpos)

for j in range(num_iteration):
    if j == 0:
        motion_para = random_para()
    else:
        motion_para = mutate(motion_para)
    for i in range(1000):
        p.stepSimulation()
        p.setJointMotorControl2(robotId, hip_left, controlMode=mode,targetPosition=motion_angle(motion_para[0],freq,i*0.01))
        p.setJointMotorControl2(robotId, leg_top_left, controlMode=mode,targetPosition=motion_angle(motion_para[1],freq,i*0.01))
        p.setJointMotorControl2(robotId, leg_bottom_left, controlMode=mode,targetPosition=motion_angle(motion_para[2],freq,i*0.01))
        p.setJointMotorControl2(robotId, hip_right, controlMode=mode,targetPosition=motion_angle(motion_para[3],freq,i*0.01))
        p.setJointMotorControl2(robotId, leg_top_right, controlMode=mode,targetPosition=motion_angle(motion_para[4],freq,i*0.01))
        p.setJointMotorControl2(robotId, leg_bottom_right, controlMode=mode,targetPosition=motion_angle(motion_para[5],freq,i*0.01))
        #time.sleep(1 / 240)

    robotPos, robotOrn = p.getBasePositionAndOrientation(robotId)
    cur_dis = math.sqrt(robotPos[0]**2+robotPos[1]**2+robotPos[2]**2)
    if j==0:
        best_para = motion_para
        best_dis = cur_dis
        best_vel = best_dis / 10
        print('distance:',best_dis)
        print('velocity:',best_vel)
    else:
        if best_dis<cur_dis:
            best_para = motion_para
            best_dis = cur_dis
            best_vel = best_dis/10
            print('distance:', best_dis)
            print('velocity:', best_vel)
        else:
            motion_para = best_para

    p.resetBasePositionAndOrientation(robotId,orgPos,orgOrn)
    for i in range(num_joints):
        p.resetJointState(robotId, i, joint_pos[i], joint_vel[i])
print(best_para)
print('distance:', best_dis)
print('velocity:', best_vel)
p.disconnect()
