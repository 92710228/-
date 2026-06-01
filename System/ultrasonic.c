#include "stm32f10x.h"                  // Device header
#include "delay.h"
uint32_t start_time = 0;
uint32_t end_time = 0;
volatile uint8_t measurement_complete = 0;
uint32_t distance_mm = 0;

//超声波配置的函数，通过这个函数统一启动。
void ltrasonic_init(){
void gpio_ultrasonic_init(void);
void ultrasonic_tim_nvic_exti_init(void);
}
// 启动超声波测量（发送10us触发脉冲）
void start_measure(void)
{
    // 发送10us的高电平脉冲
    GPIO_SetBits(GPIOA, GPIO_Pin_9);
    Delay_us(10);
    GPIO_ResetBits(GPIOA, GPIO_Pin_9);
}
// 计算距离（单位：毫米）
uint16_t calculate_distance(void)
{
    uint32_t time_diff;
    
    // 处理定时器溢出
    if(end_time >= start_time)
    {
        time_diff = end_time - start_time;
    }
    else
    {
        // 定时器溢出了
        time_diff = (0xFFFF - start_time) + end_time;
    }
    
    // 计算距离：时间(us) * 声速(340m/s) / 2
    // 定时器分频为72，计数频率为1MHz，所以1计数=1us
    // 距离(mm) = 时间(us) * 0.34(mm/us) / 2
    distance_mm = (uint32_t)(time_diff * 0.17f);
	return distance_mm;
}
void EXTI9_5_IRQHandler(void)
{
    if(EXTI_GetITStatus(EXTI_Line8) != RESET)
    {
        // 上升沿：回波开始
        if(GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_8) == SET)
        {
            start_time = TIM_GetCounter(TIM1);
        }
        // 下降沿：回波结束
        else
        {
            end_time = TIM_GetCounter(TIM1);
            measurement_complete = 1;
        }
        
        EXTI_ClearITPendingBit(EXTI_Line8);
    }
}
void gpio_ultrasonic_init(){
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);
	GPIO_InitTypeDef GPIO_INIT;//用于激活超声波的接口
		GPIO_INIT.GPIO_Mode=GPIO_Mode_Out_PP;
		GPIO_INIT.GPIO_Pin=GPIO_Pin_9;
		GPIO_INIT.GPIO_Speed=GPIO_Speed_50MHz;
	GPIO_Init(GPIOA,&GPIO_INIT);
	
		GPIO_INIT.GPIO_Mode=GPIO_Mode_IN_FLOATING;
		GPIO_INIT.GPIO_Pin=GPIO_Pin_8;
	GPIO_Init(GPIOA,&GPIO_INIT);
	//初始化时默认为低电平。
	GPIO_ResetBits(GPIOA,GPIO_Pin_9);
}

void ultrasonic_tim_nvic_exti_init(){
		    // 使能AFIO时钟
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO,ENABLE);
	    // 连接PA8到EXTI8
	GPIO_EXTILineConfig(GPIO_PortSourceGPIOA,GPIO_PinSource8);

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO,ENABLE);
	
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1,ENABLE);
	TIM_TimeBaseInitTypeDef tim_init;
		tim_init.TIM_CounterMode=TIM_CounterMode_Up;
		tim_init.TIM_Period=0xffff;
		tim_init.TIM_Prescaler=72-1;
		tim_init.TIM_RepetitionCounter=0;
	TIM_TimeBaseInit(TIM1,&tim_init);
	TIM_Cmd(TIM1,ENABLE);
	
		   // 配置EXTI8为双边沿触发
	EXTI_InitTypeDef exti_init;
		exti_init.EXTI_Line=EXTI_Line8;
		exti_init.EXTI_LineCmd=ENABLE;
		exti_init.EXTI_Mode=EXTI_Mode_Interrupt;
		exti_init.EXTI_Trigger=EXTI_Trigger_Rising_Falling;
	EXTI_Init(&exti_init);
	  // 配置NVIC
	  NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
	NVIC_InitTypeDef nvic_init;
		nvic_init.NVIC_IRQChannel=EXTI9_5_IRQn;
		nvic_init.NVIC_IRQChannelCmd=ENABLE;
		nvic_init.NVIC_IRQChannelPreemptionPriority=0;
		nvic_init.NVIC_IRQChannelSubPriority=1;
	NVIC_Init(&nvic_init);
}