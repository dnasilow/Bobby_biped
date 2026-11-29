from math import sin, cos, sqrt
from pylx16a.lx16a import *
import time

LX16A.initialize("COM4", 0.1)

try:
    servo11 = LX16A(11)
    servo12 = LX16A(12)
    servo13 = LX16A(13)
    servo21 = LX16A(21)
    servo22 = LX16A(22)
    servo23 = LX16A(23)
    servo11.set_angle_limits(40, 140)
    servo12.set_angle_limits(70, 160)
    servo13.set_angle_limits(120, 220)
    servo21.set_angle_limits(140, 240) # 30 offset
    servo22.set_angle_limits(60, 150)
    servo23.set_angle_limits(70, 170)
except ServoTimeoutError as e:
    print(f"Servo {e.id_} is not responding. Exiting...")
    quit()
print('check')


def temp_check():
    temp11 = LX16A.get_temp(servo11)
    temp12 = LX16A.get_temp(servo12)
    temp13 = LX16A.get_temp(servo13)
    temp21 = LX16A.get_temp(servo21)
    temp22 = LX16A.get_temp(servo22)
    temp23 = LX16A.get_temp(servo23)
    temp = [temp11, temp12, temp13, temp21, temp22, temp23]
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
    #vin11 = LX16A.get_vin(servo11)
    #vin12 = LX16A.get_vin(servo12)
    #vin13 = LX16A.get_vin(servo13)
    #vin21 = LX16A.get_vin(servo21)
    vin22 = LX16A.get_vin(servo22)
    vin23 = LX16A.get_vin(servo23)
    vin = [vin11, vin12, vin13, vin21, vin22, vin23]
    if max(vin) >= 14000:
        print(f" Robot has too high voltage. Exiting...")
        quit()
    if min(vin) <= 4500:
        print(f" Robot has too low battery. Exiting...")
        quit()


def homing():
    servo11.move(118)
    servo12.move(108)
    servo13.move(188)
    servo21.move(161 ) # 30 offset
    servo22.move(110.5)
    servo23.move(127)


def movement1():
    servo22.move(-sin(t)*45 + 90)
    servo23.move(cos(t)**2*50 + 125)


def movement2():
    servo22.move(sin(t)*50 + 90)
    servo23.move(sin(1.5*t)*80 + 125)


def movement3():
    servo12.move(-sin(t)*20 + 108)
    servo13.move(cos(1.2*t)*10 + 188)
    servo22.move(-sin(t)*20 + 110.5)
    servo23.move(cos(1.2*t)*10 + 127)

t = 0
while True:
    #temp_check()
    #vin_check()
    homing()
    #movement1()
    #movement2()
    movement3()
    time.sleep(0.05)
    t += 0.5
