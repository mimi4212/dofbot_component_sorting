from Arm_Lib import Arm_Device
from time import sleep

def main():
    print("="*60)
    print("🤖 机械臂慢动作测试")
    print("="*60)
    sleep(5)

    arm = Arm_Device()
    init = [91, 129, 0, 0, 90, 130]
    center=[90,35,49,53,90,120]
    left_top=[100,2,79,80,90,100]
    left_center=[104,33,51,56,90,110]
    left_bottom=[108,60,20,44,90,110]
    right_top=[78,2,79,80,90,100]
    right_center=[75,33,51,56,90,110]
    right_bottom=[72,60,20,44,90,110]
    top_center=[90,1,79,82,90,100]
    bottom_center=[90,60,22,40,90,110]
    
    slow_time = 2000  # 2秒完成一个动作

    
#     arm.Arm_serial_servo_write6_array(init, slow_time)
#     sleep(slow_time / 1000 + 0.5)
    
    arm.Arm_serial_servo_write6_array(init, slow_time)
    sleep(slow_time / 1000 + 0.5)

   
#     arm.Arm_serial_servo_write6_array(init, slow_time)

    
    print("✅ 慢动作演示完成！")

if __name__ == "__main__":
    main()
