from math import sin, cos, sqrt
from pylx16a.lx16a import *
import time

LX16A.initialize("COM3", 0.1)

try:
    servo21 = LX16A(21)
    servo22 = LX16A(22)
    servo23 = LX16A(23)
    servo21.set_angle_limits(80, 180)
    servo22.set_angle_limits(25, 150)
    servo23.set_angle_limits(25, 230)
except ServoTimeoutError as e:
    print(f"Servo {e.id_} is not responding. Exiting...")
    quit()


def temp_check():
    temp21 = LX16A.get_temp(servo21)
    temp22 = LX16A.get_temp(servo22)
    temp23 = LX16A.get_temp(servo23)
    temp = [temp21, temp22, temp23]
    if max(temp) >= 80:
        print(f"Servo is overheated. Exiting...")
        print('temperature:', max(temp))
        quit()


'''
def temp_check(temp):
    outlimit = []
    for i in range(len(temp)):
        if temp[i] >= 80:
            print(f"Servo {servo21.servo_id} is overheated. Exiting...")
'''


def vin_check():
    vin21 = LX16A.get_vin(servo21)
    vin22 = LX16A.get_vin(servo22)
    vin23 = LX16A.get_vin(servo23)
    vin = [vin21, vin22, vin23]
    if max(vin) >= 14000:
        print(f" Robot has too high voltage. Exiting...")
        quit()
    if min(vin) <= 4500:
        print(f" Robot has too low battery. Exiting...")
        quit()


def movement1():
    servo22.move(-sin(t)*45 + 90)
    servo23.move(cos(t)**2*50 + 125)


def movement2():
    servo22.move(sin(t)*50 + 90)
    servo23.move(sin(1.5*t)*80 + 125)


def movement3():
    servo22.move(-sin(t)*10 + 90)
    servo23.move(sqrt(cos(1.2*t)**2)*10 + 90)

t = 0
while True:
    temp_check()
    vin_check()
    #movement1()
    #movement2()
    movement3()
    time.sleep(0.05)
    t += 0.1
