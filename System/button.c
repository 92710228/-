#include "stm32f10x.h"                  // Device header
#include "oled.h"
#include  "delay.h"
#include "stdio.h"  // 包含sscanf函数
#define RX_BUF_SIZE 32  // 缓冲区大小（足够存储 "[xxx,xxx]\r\n" 即可）
char rx_buf[RX_BUF_SIZE];  // 存储接收的字符串
uint16_t rx_len = 0;       // 当前接收的字符数
uint8_t rx_finish = 0;     // 接收完成标志（1：完成）

int dx=0,dy=0;

int  math_x_y(){
	OLED_Init();
	NVIC_EnableIRQ(USART1_IRQn);  // 使能串口中断
   int x, y;  // 存储解析出的坐标值
	 if (rx_finish)  // 检测到完整数据
        {
            rx_finish = 0;  // 清除标志
            // 1. 打印接收的原始字符串（调试用）
            // 2. 用sscanf解析：按 "[x,y]" 格式提取整数
            // 格式字符串 "%d" 对应整数，"," 和 "[]" 需与发送格式严格匹配
            int ret = sscanf(rx_buf, "[%d,%d]", &x, &y);
            // 3. 判断解析是否成功（ret为成功解析的变量数，此处应为2）
            if (ret == 2)
            {
				dx=x;
				dy=y;
				
            }
}	
}

void USART1_IRQHandler(){
	uint16_t ch;
	if(USART_GetITStatus(USART1,USART_IT_RXNE)==SET){
		ch=USART_ReceiveData(USART1);
	  // 1. 防止缓冲区溢出（预留1字节存字符串结束符'\0'）
        if (rx_len < RX_BUF_SIZE - 1)
        {
            rx_buf[rx_len++] = ch;  // 存入缓冲区，长度+1

            // 2. 检测结束符 '\n'（对应发送端的 "\r\n" 中的 '\n'）
            if (ch == '\n')
            {
                rx_buf[rx_len] = '\0';  // 手动添加字符串结束符
                rx_finish = 1;          // 标记接收完成
                rx_len = 0;             // 重置长度，准备下次接收
            }
        }
	}
}
void Sound_mode(){
	GPIO_WriteBit(GPIOA,GPIO_Pin_7,Bit_RESET);
	Delay_ms(50);
	GPIO_WriteBit(GPIOA,GPIO_Pin_7,Bit_SET);
void my_gpio_init(){
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);
	GPIO_InitTypeDef gpio_init;
		gpio_init.GPIO_Mode=GPIO_Mode_AF_PP;
		gpio_init.GPIO_Pin=GPIO_Pin_9|GPIO_Pin_7;
		gpio_init.GPIO_Speed=GPIO_Speed_10MHz;
	GPIO_Init(GPIOA,&gpio_init);
		gpio_init.GPIO_Mode=GPIO_Mode_IPU;
		gpio_init.GPIO_Pin=GPIO_Pin_10;
	GPIO_Init(GPIOA,&gpio_init);
}
void my_usart_init(){
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1,ENABLE);
		USART_InitTypeDef  usart_init;
			usart_init.USART_BaudRate=9600;
			usart_init.USART_HardwareFlowControl=USART_HardwareFlowControl_None;
			usart_init.USART_Mode=USART_Mode_Rx|USART_Mode_Tx;
			usart_init.USART_Parity=USART_Parity_No;
			usart_init.USART_StopBits=USART_StopBits_1;
			usart_init.USART_WordLength=8;
		USART_Init(USART1,&usart_init);
	USART_Cmd(USART1,ENABLE);
	USART_ITConfig(USART1,USART_IT_RXNE,ENABLE);
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
	NVIC_InitTypeDef nvic_init;
		nvic_init.NVIC_IRQChannel=USART1_IRQn;
		nvic_init.NVIC_IRQChannelCmd=ENABLE;
		nvic_init.NVIC_IRQChannelPreemptionPriority=1;
		nvic_init.NVIC_IRQChannelSubPriority=1;
	NVIC_Init(&nvic_init);
	}

