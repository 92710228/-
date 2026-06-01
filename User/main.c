#include "stm32f10x.h" // Device header
#include "Delay.h"
#include "button.h"//openMv数据传输到STM32
#include "led.h"
#include "car.h"
#include "oled.h"
#include "pid.h"
#include "bluetooth.h"  // 包含蓝牙相关函数声明
#include "ultrasonic.h"//超声波模块


//目前进度：剩下servo和ultra模块要结合。然后在main中和open mv实现。FreeRTOS实现两个进度同步进行。

// 外部全局变量（来自OpenMV视觉模块）
extern volatile int16_t dx, dy;

// 函数声明
void car_move(int pwm);          // X轴横向修正（转向）
void car_move_y(int y_math);     // Y轴纵向移动（前进/后退）
void Sound_mode(void);           // 语音播放函数（空实现，可根据硬件补充）

// 小车模式枚举（十进制，避免八进制错误）
typedef enum
{
    MODE_STOP = 0,        // 停止模式
    MODE_OPENMV = 5,      // OpenMV自动模式
    MODE_BLUETOOTH = 6    // 蓝牙手动模式
} Car_Mode;

int main(void)
{
    // 外设初始化（仅执行一次，删除重复初始化！）
	OLED_Init();
    my_gpio_init();       // GPIO初始化（按键、LED等）
    my_usart_init();      // 其他串口初始化（若有，如OpenMV通信）
    my_car_gpio_init();   // 电机驱动GPIO初始化
    my_car_pwm_init();    // TIM1 PWM初始化（电机速度控制）
    usart_bluetooth_init();// 蓝牙串口（USART2）初始化
	ltrasonic_init();//超声波模块

    // 初始化提示
    OLED_ShowString(1, 1, "Car Ready!");
    Delay_ms(500);
    OLED_Clear();

    Car_Mode car_mode = MODE_STOP;  // 初始模式：停止
    uint8_t last_mode = MODE_STOP;  // 记录上一次模式（避免重复初始化）

    while (1)
    {
        // 1. 实时获取最新蓝牙指令（用于模式切换）
        uint8_t bluetooth_cmd = get_latest_bluetooth_cmd();

        // 2. 更新小车模式（根据蓝牙指令切换）
        if (bluetooth_cmd == MODE_OPENMV)
        {
            car_mode = MODE_OPENMV;
        }
        else if (bluetooth_cmd == MODE_BLUETOOTH || (bluetooth_cmd >= 1 && bluetooth_cmd <= 4))
        {
            // 收到运动指令（1-4）或模式指令（6），强制切换到蓝牙模式
            car_mode = MODE_BLUETOOTH;
        }
        else if (bluetooth_cmd == 0 && last_mode != MODE_STOP)
        {
            // 无有效指令且上一模式非停止，切换到停止模式
            car_mode = MODE_STOP;
        }

        // 3. 模式执行（根据当前模式处理逻辑）
         switch (car_mode)
        {
            case MODE_OPENMV:  // OpenMV自动模式
                if (last_mode != MODE_OPENMV)
                {
                    OLED_Clear();
                    OLED_ShowString(1, 5, "OpenMV");
                    last_mode = MODE_OPENMV;
                }

                math_x_y();                  // 从OpenMV获取dx、dy（目标偏差）
                int pid_val = calc_pid_car(dx);  // PID计算X轴修正值

                // 显示调试数据
                OLED_ShowSignedNum(1, 1, dx, 3);    // X轴偏差
                OLED_ShowSignedNum(1, 9, dy, 3);    // Y轴偏差
                OLED_ShowSignedNum(3, 1, pid_val, 3); // PID输出值
				
			uint16_t ultrasonic_sum=calculate_distance();//读取当前超声波的状态（0：没有障碍物，1：有障碍物）
				
                // 无目标识别（dx=-1 && dy=-1）：自动旋转搜索
                if (dx == -1 && dy == -1)
                {
					OLED_ShowString(4, 1, "Searching...");
                    TIM_SetCompare1(TIM1, 1400);
                    TIM_SetCompare4(TIM1, 1400);
					Delay_ms(500);
					TIM_SetCompare1(TIM1, 1400);//左转
                    TIM_SetCompare4(TIM1, 1600);
					Delay_ms(2000);
                  
                }
                else
                {
					if(ultrasonic_sum>=7){//超声波模块距离大于7，执行校准。
						
                    // X轴偏差小（±5）：优先控制Y轴（纵向移动）
                    if (pid_val > -5 && pid_val < 5)
                    {
                        car_move_y(dy);
                        OLED_ShowString(4, 1, "Move Y:    ");
                        OLED_ShowSignedNum(4, 8, dy, 3);
                    }
                    // X轴偏差大：优先修正X轴（转向）
                    else
                    {
                        car_move(pid_val);
                        OLED_ShowString(4, 1, "Move X:    ");
                        OLED_ShowSignedNum(4, 8, pid_val, 3);
                    }
				}else{
					TIM_SetCompare1(TIM1, 1500);//停止
                    TIM_SetCompare4(TIM1, 1500);
					Delay_ms(500);
					TIM_SetCompare1(TIM1, 1600);//后退
                    TIM_SetCompare4(TIM1, 1400);
					Delay_ms(1000);
					if(pid_val>0){
						TIM_SetCompare1(TIM1, 1400);//右转
						TIM_SetCompare4(TIM1, 1500);
						Delay_ms(1000);
						break;
					}else if(pid_val<0){
						TIM_SetCompare1(TIM1, 1500);//左转
						TIM_SetCompare4(TIM1, 1600);
						Delay_ms(1000);
						break;
					}else{
						OLED_ShowString(4, 1, "Searching...");
						TIM_SetCompare1(TIM1, 1400);
						TIM_SetCompare4(TIM1, 1400);
						Delay_ms(500);
						TIM_SetCompare1(TIM1, 1400);//左转
						TIM_SetCompare4(TIM1, 1600);
						Delay_ms(2000);
					}
				}

                    // 目标接近（dx、dy均在±5内）：播放语音提示
                    if ((dx > -5 && dx < 5) && (dy > -5 && dy < 5))
                    {
                        Sound_mode();
                        OLED_ShowString(4, 1, "Target Lock!");
                    }
                }

                // 允许从OpenMV模式切换到蓝牙模式（收到蓝牙指令6）
                if (bluetooth_cmd == MODE_BLUETOOTH)
                {
                    car_mode = MODE_BLUETOOTH;
                    last_mode = MODE_BLUETOOTH;
                    OLED_Clear();
                }
                break;

            case MODE_BLUETOOTH:  // 蓝牙手动模式
                if (last_mode != MODE_BLUETOOTH)
                {
                    OLED_Clear();
                    OLED_ShowString(1, 5, "Bluetooth");
                    last_mode = MODE_BLUETOOTH;
                }

                // 处理蓝牙缓冲区所有指令（运动控制）
                bluetooth_mode();

                // 显示当前蓝牙指令
                OLED_ShowString(4, 1, "CMD: ");
                OLED_ShowNum(4, 5, bluetooth_cmd, 1);

                // 允许从蓝牙模式切换到OpenMV模式（收到蓝牙指令5）
                if (bluetooth_cmd == MODE_OPENMV)
                {
                    car_mode = MODE_OPENMV;
                    last_mode = MODE_OPENMV;
                    OLED_Clear();
                }
                break;

            case MODE_STOP:  // 停止模式
                if (last_mode != MODE_STOP)
                {
                    OLED_Clear();
                    OLED_ShowString(1, 5, "Stop");
                    OLED_ShowString(3, 1, "Car Stop!");
                    last_mode = MODE_STOP;
                }

                // 所有电机停止（PWM中立位）
                TIM_SetCompare1(TIM1, 1500);
                TIM_SetCompare4(TIM1, 1500);
                break;
        }

        Delay_ms(10);  // 降低CPU占用，避免频繁刷新OLED
    }
}

// X轴横向移动控制
void car_move(int pwm)
{
    if (pwm > 0)  // 右偏：左电机加速，右电机减速（示例，根据硬件微调）
    {
        TIM_SetCompare1(TIM1, 1500 - pwm);  // 左电机PWM
        TIM_SetCompare4(TIM1, 1500 - pwm);  // 右电机PWM
    }
    else if (pwm < 0)  // 左偏：左电机减速，右电机加速（pwm为负，取反后计算）
    {
        TIM_SetCompare1(TIM1, 1500 - pwm);  // 1500 - (-n) = 1500 + n
        TIM_SetCompare4(TIM1, 1500 -pwm);  // 1500 + (-n) = 1500 - n
    }
    else  // pwm=0：停止转向，保持当前方向
    {
        TIM_SetCompare1(TIM1, 1500);
        TIM_SetCompare4(TIM1, 1500);
    }
}

// Y轴纵向移动控制
void car_move_y(int y_math)
{
    if (y_math < -5)  // 目标较远：小车前进
    {
        TIM_SetCompare1(TIM1, 1450);  // 左电机前进PWM（根据硬件微调）
        TIM_SetCompare4(TIM1, 1550);  // 右电机前进PWM
    }
    else if (y_math > 5)  // 目标较近：小车后退
    {
        TIM_SetCompare1(TIM1, 1550);  // 左电机后退PWM
        TIM_SetCompare4(TIM1, 1450);  // 右电机后退PWM
    }
    else  // y_math在±5内：停止纵向移动
    {
        TIM_SetCompare1(TIM1, 1500);
        TIM_SetCompare4(TIM1, 1500);
    }
}
