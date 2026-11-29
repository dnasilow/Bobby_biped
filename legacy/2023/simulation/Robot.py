from math import sin, cos, sqrt
from pylx16a.lx16a import *
import time
import numpy as np
import matplotlib.pyplot as plt
LX16A.initialize("COM4", 0.1)
num_point = 20
home_kneel = np.array([166.56, 117.36, 94.56, 163.44, 51.12, 218.16])
home_stand = np.array([163.44, 60.48, 199.44, 161.76, 106.32, 112.08])
motion_kneel = np.linspace(home_stand, home_kneel, num_point)
motion_stand = np.linspace(home_kneel, home_stand, num_point)
tol = np.array([2, 2, 2, 2, 2, 2])
motion_list = [
    [169.92, 70.32, 190.32, 168.24, 106.32,112.8],
    [173.04,77.04,181.2,169.2,106.32,112.8],
    [169.92,83.28,181.2,165.12,110.16,112.8],
    [167.52,83.52,181.2,162.96,112.32,112.8],
    [161.28,78.72,181.44,157.2,111.84,112.56],
    [161.52,79.2,181.2,157.2,102.48,118.56],
    [161.28,75.84,179.76,157.2,92.64,128.64],
    [161.76,75.84,179.52,157.2,82.32,136.56],
    [162.48,67.92,179.52,161.76,82.32,136.56],
    [168.0,73.44,179.52,168.0,84.96,136.56],
    [168.0,81.84,168.72,167.52,85.44,136.8],
    [167.76,90.0,158.64,167.04,85.92,136.8],
    [168.0,100.08,153.12,166.08,99.6,128.88],
    [162.72,100.08,153.12,157.68,99.6,138.24],
    [156.0,90.96,165.12,152.88,99.12,138.0],
    [156.0,87.36,165.12,156.48,90.0,138.0],
    [159.12,87.36,165.12,156.48,80.64,152.4],
    [159.36,72.24,173.52,157.2,75.6,152.4],
    [165.6,64.8,173.52,163.2,69.12,152.4],
    [172.56,77.28,173.52,169.68,73.2,152.4],
    [172.56,83.76,173.52,170.16,84.48,144.48],
    [169.44,92.88,152.64,166.32,84.96,144.72],
    [163.2,94.32,152.64,160.32,88.56,144.0],
    [163.44,91.44,161.28,160.32,89.76,138.96]
]

def move_to_pos(motion):
    for i in motion:
        time.sleep(0.1)
        servo11.move(i[0], wait=True)
        servo12.move(i[1], wait=True)
        servo13.move(i[2], wait=True)
        servo21.move(i[3], wait=True)
        servo22.move(i[4], wait=True)
        servo23.move(i[5], wait=True)
        servo11.move_start()
        servo12.move_start()
        servo13.move_start()
        servo21.move_start()
        servo22.move_start()
        servo23.move_start()


def func(t, a, b, w, c, d, w2, e):
    func = a + b * np.sin(np.pi*w* t + c) + d*np.sin(np.pi*w2*t+e)
    return func



def movement():
    servo11.move(sin(1*np.pi*t)*5 + 163.44, wait=True)
    servo12.move(sin(1*np.pi*t)*10 + 60.48 , wait=True)
    servo13.move(sin(1*np.pi*t+np.pi)*7.5 + 199.44 , wait=True)
    servo21.move(sin(1*np.pi*t)*5 + 161.76, wait=True)
    servo22.move(sin(1*np.pi*t)*10 + 106.32 , wait=True)
    servo23.move(sin(1*np.pi*t+np.pi)*7.5 + 112.08 , wait=True)
    servo11.move_start()
    servo12.move_start()
    servo13.move_start()
    servo21.move_start()
    servo22.move_start()
    servo23.move_start()

def movement2():
    #servo11.move(sin(0.8*np.pi*t)*5 + 163.44, wait=True)
    servo11.move(163.44, wait=True)
    servo12.move(sin(1*np.pi*t)*20 + 60.48 +15, wait=True)
    servo13.move(sin(1*np.pi*t+np.pi)*10 + 199.44-10, wait=True)
    #servo21.move(sin(0.8*np.pi*t)*5 + 161.76, wait=True)
    servo21.move(161.76, wait=True)
    servo22.move(sin(1*np.pi*t)*20 + 106.32 -15, wait=True)
    servo23.move(sin(1*np.pi*t+np.pi)*10 + 112.08+10, wait=True)
    servo11.move_start()
    servo12.move_start()
    servo13.move_start()
    servo21.move_start()
    servo22.move_start()
    servo23.move_start()

def walking(para):
    func_matrix = []
    for i in para:
        func_servo = func(t, i[0], i[1], i[2], i[3], i[4], i[5], i[6])
        func_matrix.append(func_servo)
    servo11.move(func_matrix[0], wait=True)
    servo12.move(func_matrix[1], wait=True)
    servo13.move(func_matrix[2], wait=True)
    servo21.move(func_matrix[3], wait=True)
    servo22.move(func_matrix[4], wait=True)
    servo23.move(func_matrix[5], wait=True)
    servo11.move_start()
    servo12.move_start()
    servo13.move_start()
    servo21.move_start()
    servo22.move_start()
    servo23.move_start()


def condition_check(flag):
    temp11 = LX16A.get_temp(servo11)
    temp12 = LX16A.get_temp(servo12)
    temp13 = LX16A.get_temp(servo13)
    temp21 = LX16A.get_temp(servo21)
    temp22 = LX16A.get_temp(servo22)
    temp23 = LX16A.get_temp(servo23)
    temp = [temp11, temp12, temp13, temp21, temp22, temp23]
    if max(temp) >= 80:
        print(f"Servo is overheated. Exiting...")
        print('Temperature:', max(temp))
        quit()
    elif flag == 1:
        print('Temperature Check Pass')
    vin11 = LX16A.get_vin(servo11)
    vin12 = LX16A.get_vin(servo12)
    vin13 = LX16A.get_vin(servo13)
    vin21 = LX16A.get_vin(servo21)
    vin22 = LX16A.get_vin(servo22)
    vin23 = LX16A.get_vin(servo23)
    vin = [vin11, vin12, vin13, vin21, vin22, vin23]
    if max(vin) >= 14000:
        print(f" Robot has too high voltage. Exiting...")
        quit()
    if min(vin) <= 4500:
        print(f" Robot has too low battery. Exiting...")
        quit()
    elif flag == 1:
        print('Voltage Check Pass')


def get_angle():
    angle11 = servo11.get_physical_angle()
    angle12 = servo12.get_physical_angle()
    angle13 = servo13.get_physical_angle()
    angle21 = servo21.get_physical_angle()
    angle22 = servo22.get_physical_angle()
    angle23 = servo23.get_physical_angle()
    angle_now = np.array([angle11, angle12, angle13, angle21, angle22, angle23])
    return angle_now


try:
    servo11 = LX16A(11)
    servo12 = LX16A(12)
    servo13 = LX16A(13)
    servo21 = LX16A(21)
    servo22 = LX16A(22)
    servo23 = LX16A(23)
    flag = 1
    if input('Enable Torque:') == 'f':
        servo11.disable_torque()
        servo12.disable_torque()
        servo13.disable_torque()
        servo21.disable_torque()
        servo22.disable_torque()
        servo23.disable_torque()
    while flag:
        a = input('input:')
        if a == '1':
            print("11 angle: ", servo11.get_physical_angle())
            print("12 angle: ", servo12.get_physical_angle())
            print("13 angle: ", servo13.get_physical_angle())
            print("21 angle: ", servo21.get_physical_angle())
            print("22 angle: ", servo22.get_physical_angle())
            print("23 angle: ", servo23.get_physical_angle())
        elif a == '0':
            flag = 0
    condition_check(1)
except ServoTimeoutError as e:
    print(f"Servo {e.id_} is not responding. Exiting...")
    quit()
print('Robot is Ready')


if input('Homing the Robot:') == 't':
    flag = 1
    while flag:
        angle_now = get_angle()
        condition_check(0)
        if np.all(np.absolute(angle_now - home_stand) <= tol):
            flag = 0
        else:
            motion1 = np.linspace(angle_now, home_stand, num_point)
            move_to_pos(motion1)
    time.sleep(1)
    #move_to_pos(motion_kneel)
    print('Robot is homed')

t = 0
#move_to_pos(motion_stand)

if input('Start to Move:') == 't':
    #move_to_pos(motion_stand)
    time.sleep(1)
    while True:
        if t % 1 < 0.1:
            condition_check(0)
        #move_to_pos(motion_list)
        movement()
        #user_input = input("Stop Walking: ")
        #if user_input == "t":
           #break
        #walking(movement_para)
        if t > 50:
            break
        time.sleep(0.01)
        t += 0.1

flag = 1
while flag:
    angle_now = get_angle()
    condition_check(0)
    if np.all(np.absolute(angle_now - home_stand) <= tol):
        flag = 0
    else:
        motion1 = np.linspace(angle_now, home_stand, num_point)
        move_to_pos(motion1)
time.sleep(1)
move_to_pos(motion_kneel)
print('Robot is Homing')

if input('Enable Torque:') == 'f':
    servo11.disable_torque()
    servo12.disable_torque()
    servo13.disable_torque()
    servo21.disable_torque()
    servo22.disable_torque()
    servo23.disable_torque()