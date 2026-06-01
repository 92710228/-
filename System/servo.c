#include "stm32f10x.h"                  // Device header
#include "delay.h"
void servo_start(){
	int arr[]={600,750,1000,1250,1500,1550,1750,2000,2250,2500};
	//600右，1500中，2500左
	while(1){
	for(int i=0;i<=4;i++){
		TIM_SetCompare1(TIM4,arr[i]);
		Delay_ms(50);
	//	if(){sum=1;}
	}
	for(int i=5;i<=9;i++){
		TIM_SetCompare1(TIM4,arr[i]);
		Delay_ms(50);
	//	if(){sum=2;}
	}
	Delay_ms(500);
	for(int i=9;i>=5;i--){
		TIM_SetCompare1(TIM4,arr[i]);
		Delay_ms(50);
	//	if(){sum=2;}
	}
	for(int i=4;i>=0;i--){
		TIM_SetCompare1(TIM4,arr[i]);
		Delay_ms(50);
	//	if(){sum=1;}
	}
	Delay_ms(500);
}
	
	
}
void gpio_servo_init(){
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB,ENABLE);
	//使用TIM4控制舵机。TIM4的tim_ch1在PB6引脚
	GPIO_InitTypeDef GPIO_INIT;
		GPIO_INIT.GPIO_Mode=GPIO_Mode_AF_PP;
		GPIO_INIT.GPIO_Pin=GPIO_Pin_6;
		GPIO_INIT.GPIO_Speed=GPIO_Speed_50MHz;
	GPIO_Init(GPIOB,&GPIO_INIT);
}
void servo_tim4_init(){	
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4,ENABLE);
	TIM_TimeBaseInitTypeDef tim4_init;
		tim4_init.TIM_CounterMode=TIM_CounterMode_Up;
		tim4_init.TIM_Period=19999;
		tim4_init.TIM_Prescaler=72-1;
		tim4_init.TIM_RepetitionCounter=0;
	TIM_TimeBaseInit(TIM4,&tim4_init);
	TIM_Cmd(TIM4,ENABLE);
	TIM_OCInitTypeDef tim_oc_init;
		tim_oc_init.TIM_OCMode=TIM_OCMode_PWM1;
		tim_oc_init.TIM_OCPolarity=TIM_OCPolarity_High;
		tim_oc_init.TIM_OutputState=TIM_OutputState_Enable;
		tim_oc_init.TIM_Pulse=0;
	TIM_OC1Init(TIM4,&tim_oc_init);
	TIM_CtrlPWMOutputs(TIM4,ENABLE);//开启TIM4定时器的pwm波
	TIM_OC1PreloadConfig(TIM4,TIM_OCPreload_Enable);	

}