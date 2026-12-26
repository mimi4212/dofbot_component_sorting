import Arm_Lib
from time import sleep

arm = Arm_Lib.Arm_Device()
init = [91, 129, 0, 0, 90, 30]

print("测试机械臂移动到初始位置...")
arm.Arm_serial_servo_write6_array(init, 2000)
sleep(2.5)
print("✅ 机械臂测试成功！")
