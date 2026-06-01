#include "stm32f10x.h"                  // Device header
#include "button.h"
#include "oled.h"

// PID参数（需根据小车实际情况整定，优化后可适当降低Kd避免微分冲击）
float Kp = 2.0;    // 比例系数（示例值）
float Ki = 0.1;    // 积分系数（优化后可适当调大，因积分分离已限制饱和）
float Kd = 0.1;    // 微分系数（建议适当降低，减少冲击）

// PID状态变量
float integral = 0;    // 积分累积
float last_dx = 0;     // 上一次的原始偏差（用于计算微分）
float filtered_dx = 0; // 滤波后的偏差（用于PID计算，减少噪声）
float dt = 0.02;       // 采样间隔（20ms，根据实际调用频率调整）

// 电机控制相关
#define MOTOR_STOP 0    // 停止
#define MAX_SPEED 400  // 电机最大PWM值
#define MIN_SPEED 50    // 电机最小启动PWM（避免低占空比不转）

// PID优化参数配置
#define FILTER_ALPHA 0.7   // 一阶低通滤波系数（0~1，越大越平滑，响应越慢）
#define INTEG_THRESHOLD 10 // 积分分离阈值（偏差超过该值停止积分）
#define D_MAX 100          // 微分输出最大幅值（根据MAX_SPEED调整）
#define OUT_CHANGE_MAX 100 // 控制量单次最大变化量（平滑输出，核心参数）
#define DEAD_ZONE 5        // 偏差死区

// 函数声明：计算PID并输出电机控制量
int calc_pid_car(int dx);

/**
 * @brief  一阶低通滤波（减少偏差跳变和噪声）
 * @param  raw: 原始偏差值
 * @param  last_filtered: 上一次滤波后的值
 * @param  alpha: 滤波系数（0~1）
 * @retval 滤波后的值
 */
float low_pass_filter(float raw, float last_filtered, float alpha)
{
    return alpha * last_filtered + (1 - alpha) * raw;
}

/**
 * @brief  PID计算核心函数（优化版，解决反向跳变冲击问题）
 * @param  dx: 原始偏差（如循迹的偏航值、测距的偏差值）
 * @retval 电机PWM控制量（正负代表方向，绝对值代表速度）
 */
int calc_pid_car(int dx)
{
    // 1. 偏差预处理：死区判断 + 低通滤波
    if (dx >= -DEAD_ZONE && dx <= DEAD_ZONE)
    {
        integral = 0;          // 死区内重置积分，避免累积
        last_dx = 0;           // 重置上一次偏差
        filtered_dx = 0;       // 滤波偏差清零
        return MOTOR_STOP;     // 停止移动
    }
    // 对原始偏差做低通滤波，减少噪声和瞬时跳变
    filtered_dx = low_pass_filter((float)dx, filtered_dx, FILTER_ALPHA);

    // 2. 积分项优化：积分分离 + 偏差反向清零
    float error = filtered_dx;
    // 检测偏差是否反向（正负号不同），反向则重置积分
    if ((last_dx > 0 && error < 0) || (last_dx < 0 && error > 0))
    {
        integral = 0; // 消除积分残留，避免反向冲击
    }
    // 积分分离：仅当偏差小于阈值时才累积积分
    if (fabs(error) < INTEG_THRESHOLD)
    {
        integral += Ki * error * dt;
        // 积分限幅（加强版，避免积分饱和）
        integral = (integral > MAX_SPEED/2) ? MAX_SPEED/2 : integral;
        integral = (integral < -MAX_SPEED/2) ? -MAX_SPEED/2 : integral;
    }
    else
    {
        integral = 0; // 大偏差时停止积分
    }

    // 3. 微分项优化：微分计算 + 幅值限制（抑制微分冲击）
    float diff = Kd * (error - last_dx) / dt;
    // 微分输出限幅，避免单次微分过大
    diff = (diff > D_MAX) ? D_MAX : diff;
    diff = (diff < -D_MAX) ? -D_MAX : diff;

    // 4. 比例项计算
    float P = Kp * error;

    // 5. 总控制量初步计算
    float output = P + integral + diff;

    // 6. 输出优化：控制量变化率限制（核心，避免瞬间跳变）
    static float last_output = 0; // 上一次的PID输出
    float output_change = output - last_output;
    // 限制单次变化量
    if (output_change > OUT_CHANGE_MAX)
    {
        output = last_output + OUT_CHANGE_MAX;
    }
    else if (output_change < -OUT_CHANGE_MAX)
    {
        output = last_output - OUT_CHANGE_MAX;
    }
    last_output = output; // 更新上一次输出

    // 7. 输出幅值限幅 + 最小速度限制（避免电机低占空比不转）
    if (output > MAX_SPEED)
    {
        output = MAX_SPEED;
    }
    else if (output < -MAX_SPEED)
    {
        output = -MAX_SPEED;
    }
    // 小输出时要么停，要么达到最小启动速度（避免电机抖动）
    else if (output > 0 && output < MIN_SPEED)
    {
        output = MIN_SPEED;
    }
    else if (output < 0 && output > -MIN_SPEED)
    {
        output = -MIN_SPEED;
    }

    // 8. 更新上一次的原始偏差，用于下次微分计算
    last_dx = error;

    return (int)output;
}