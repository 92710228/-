#include "stm32f10x.h"                  // Device header
void my_car_gpio_init(){
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA|RCC_APB2Periph_GPIOB,ENABLE);
	//TIM1_CH1
	GPIO_InitTypeDef gpio_init;
		gpio_init.GPIO_Mode=GPIO_Mode_AF_PP;
		gpio_init.GPIO_Pin=GPIO_Pin_8;
		gpio_init.GPIO_Speed=GPIO_Speed_50MHz;
	GPIO_Init(GPIOA,&gpio_init);
	//TIM1_CH4
	gpio_init.GPIO_Pin=GPIO_Pin_11;
	gpio_init.GPIO_Mode=GPIO_Mode_AF_PP;
	gpio_init.GPIO_Speed=GPIO_Speed_50MHz;
	GPIO_Init(GPIOA,&gpio_init);
}
void my_car_pwm_init(){
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1,ENABLE);
	TIM_TimeBaseInitTypeDef tim_init;
		tim_init.TIM_CounterMode=TIM_CounterMode_Up;
		tim_init.TIM_Period=20000-1;
		tim_init.TIM_Prescaler= 72-1;
		tim_init.TIM_RepetitionCounter=0;
	TIM_TimeBaseInit(TIM1,&tim_init);
	TIM_ARRPreloadConfig(TIM1,ENABLE);
	TIM_Cmd(TIM1,ENABLE);
	
	TIM_OCInitTypeDef tim_ocinit;
		tim_ocinit.TIM_OCMode=TIM_OCMode_PWM2;
		tim_ocinit.TIM_OCPolarity=TIM_OCPolarity_High;
		tim_ocinit.TIM_OutputState=TIM_OutputState_Enable;
		tim_ocinit.TIM_OutputNState=TIM_OutputNState_Disable;
		tim_ocinit.TIM_Pulse=1500;
	TIM_CtrlPWMOutputs(TIM1,ENABLE);
	
    // 3. 初始化所有需要的通道（CH1~CH4）
    // 通道1（PA8）
    TIM_OC1Init(TIM1, &tim_ocinit);
    TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Enable); // 使能通道1预装载


    // 通道4（PA11）- 若需要则启用
    TIM_OC4Init(TIM1, &tim_ocinit);
    TIM_OC4PreloadConfig(TIM1, TIM_OCPreload_Enable);

   // 5. 使能通道1预装载（PWM占空比更新更稳定）
  
}