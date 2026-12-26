from Arm_Lib import Arm_Device
from time import sleep

def main():
    arm = Arm_Device()
    init = [93, 129, 0, 0, 90, 100]
    pgrab1=[83,25,72,40,90,145]
    pgrab2=[100,28,75,33,36,155]
    grab2=[100,28,75,33,36,30]
    pgrab3=[101, 50, 35, 43, 120,145]
    pgrab4=[78,5,85,60,70,100]
    pgrab5=[80,45,40,40,90,100]
    pos=[93,60,40,50,90,155]
    slow_time = 2000

    #arm.Arm_serial_servo_write6_array(init, slow_time)
    #sleep(slow_time / 1000 + 0.5)
    arm.Arm_serial_servo_write6_array(grab2, slow_time)
    sleep(slow_time / 1000 + 0.5)

    arm.Arm_serial_servo_write6_array(pgrab2, slow_time)
    sleep(slow_time / 1000 + 0.5)

    arm.Arm_serial_servo_write6_array(pos, slow_time)
    sleep(slow_time / 1000 + 0.5)

if __name__ == "__main__":
    main()
