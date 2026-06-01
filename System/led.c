#include "stm32f10x.h"                  // Device header
#include "delay.h"
#include "button.h"
void led_init(){
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC,ENABLE);
	GPIO_InitTypeDef gpio_init;
		gpio_init.GPIO_Mode=GPIO_Mode_Out_PP;
		gpio_init.GPIO_Pin=GPIO_Pin_13;
		gpio_init.GPIO_Speed=GPIO_Speed_2MHz;
	GPIO_Init(GPIOC,&gpio_init);
	
}
void led_speed(uint16_t num){
	switch(num){
		case 0:{ Delay_ms(1000); GPIO_SetBits(GPIOC,GPIO_Pin_13); }break;
		case 1:{ Delay_ms(500); GPIO_SetBits(GPIOC,GPIO_Pin_13); }break;
		case 2:{ Delay_ms(100); GPIO_SetBits(GPIOC,GPIO_Pin_13); }break;
	}
	
	
}