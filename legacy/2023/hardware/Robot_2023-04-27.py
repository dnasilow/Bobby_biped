from math import sin, cos, sqrt
from pylx16a.lx16a import *
import time
import numpy as np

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
    [169.92,83.28,181.2
21 angle:  165.12
22 angle:  110.16
23 angle:  112.8]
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
    servo11.move(sin(1*np.pi*t)*3.5 + 163.44, wait=True)
    servo12.move(sin(0.8*np.pi*t)*12 + 60.48 -2, wait=True)
    servo13.move(sin(0.8*np.pi*t+np.pi)*9 + 199.44 -2, wait=True)
    servo21.move(sin(1*np.pi*t)*3.5 + 161.76, wait=True)
    servo22.move(sin(0.8*np.pi*t)*12 + 106.32 +2, wait=True)
    servo23.move(sin(0.8*np.pi*t+np.pi)*9 + 112.08 +2, wait=True)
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

        movement2()
        #user_input = input("Stop Walking: ")
        #if user_input == "t":
           #break
        #walking(movement_para)
        if t > 20:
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