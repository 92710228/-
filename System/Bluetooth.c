#include "stm32f10x.h"                  // Device header
#include "car.h"
#include "oled.h"

// 环形缓冲区配置（可根据需求调整BUFFER_SIZE，8字节足够小车控制）
#define BUFFER_SIZE 8
volatile uint8_t rx_buffer[BUFFER_SIZE];  // 环形缓冲区存储接收数据
volatile uint8_t buf_head = 0;            // 缓冲区头指针（中断写入时更新）
volatile uint8_t buf_tail = 0;            // 缓冲区尾指针（主循环读取时更新）

// 串口蓝牙初始化（USART2：PA2=TX，PA3=RX，波特率9600）
void usart_bluetooth_init(void)
{
    // 使能时钟
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
                                                                                                  
    // NVIC分组配置（与主程序一致）
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    
    // 配置GPIO：PA2=USART2_TX（推挽复用），PA3=USART2_RX（上拉输入）
    GPIO_InitTypeDef gpio_init;
    gpio_init.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio_init.GPIO_Pin = GPIO_Pin_2;
    gpio_init.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio_init);
    
    gpio_init.GPIO_Mode = GPIO_Mode_IPU;
    gpio_init.GPIO_Pin = GPIO_Pin_3;
    GPIO_Init(GPIOA, &gpio_init);
    
    // 配置USART2：9600波特率，8位数据，1位停止，无校验，收发模式
    USART_InitTypeDef usart_init;
    usart_init.USART_BaudRate = 9600;
    usart_init.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart_init.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    usart_init.USART_Parity = USART_Parity_No;
    usart_init.USART_StopBits = USART_StopBits_1;
    usart_init.USART_WordLength = USART_WordLength_8b;
    USART_Init(USART2, &usart_init);
    
    // 使能接收中断（RXNE）
    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
    // 使能USART2
    USART_Cmd(USART2, ENABLE);
    
    // 配置USART2中断优先级
    NVIC_InitTypeDef nvic_init;
    nvic_init.NVIC_IRQChannel = USART2_IRQn;
    nvic_init.NVIC_IRQChannelCmd = ENABLE;
    nvic_init.NVIC_IRQChannelPreemptionPriority = 0;  // 抢占优先级0（高）
    nvic_init.NVIC_IRQChannelSubPriority = 1;         // 子优先级1
    NVIC_Init(&nvic_init);
}

// 环形缓冲区：判断缓冲区是否为空
uint8_t is_rx_buffer_empty(void)
{
    return (buf_head == buf_tail) ? 1 : 0;  // 头指针=尾指针 → 空
}

// 环形缓冲区：读取一个字节（主循环调用，无数据返回0）
uint8_t read_rx_buffer(void)
{
    if (is_rx_buffer_empty())
    {
        return 0;  // 缓冲区空，返回无效值
    }
    uint8_t data = rx_buffer[buf_tail];          // 读取尾指针数据
    buf_tail = (buf_tail + 1) % BUFFER_SIZE;     // 尾指针后移（环形循环）
    return data;
}

// USART2中断服务函数：接收数据存入环形缓冲区
void USART2_IRQHandler(void)
{
    if (USART_GetITStatus(USART2, USART_IT_RXNE) == SET)
    {
        uint8_t recv_data = USART_ReceiveData(USART2);  // 读取接收数据
        uint8_t next_head = (buf_head + 1) % BUFFER_SIZE;  // 计算下一个头指针
        
        // 缓冲区未满（避免溢出），才存入数据
        if (next_head != buf_tail)
        {
            rx_buffer[buf_head] = recv_data;
            buf_head = next_head;  // 头指针后移
        }
        
        USART_ClearITPendingBit(USART2, USART_IT_RXNE);  // 清除中断标志
    }
    
    // 处理串口错误（溢出、帧错误），避免中断卡死
    if (USART_GetITStatus(USART2, USART_IT_ORE) == SET || USART_GetITStatus(USART2, USART_IT_FE) == SET)
    {
        USART_ClearITPendingBit(USART2, USART_IT_ORE | USART_IT_FE);
        (void)USART_ReceiveData(USART2);  // 读取DR寄存器清除错误标志
    }
}

// 蓝牙控制核心函数：主循环调用，处理缓冲区所有数据
void bluetooth_mode(void)
{
    while (!is_rx_buffer_empty())  // 缓冲区有数据则持续处理
    {
        uint8_t cmd = read_rx_buffer();  // 读取一个指令
        
        switch (cmd)
        {
            case 1:  // 前进
                TIM_SetCompare1(TIM1, 1400);  // 左电机PWM（根据硬件微调）
                TIM_SetCompare4(TIM1, 1600);  // 右电机PWM
                OLED_ShowString(3, 1, "forward");
                break;
            
            case 2:  // 后退
                TIM_SetCompare1(TIM1, 1600);
                TIM_SetCompare4(TIM1, 1400);
                OLED_ShowString(3, 1, "back   ");  // 补空格覆盖残留字符
                break;
            
            case 3:  // 左转
                TIM_SetCompare1(TIM1, 1590);
                TIM_SetCompare4(TIM1, 1590);
                OLED_ShowString(3, 1, "left   ");
                break;
            
            case 4:  // 右转
                TIM_SetCompare1(TIM1, 1410);
                TIM_SetCompare4(TIM1, 1410);
                OLED_ShowString(3, 1, "right  ");
                break;
            
            case 5:  // 切换到OpenMV自动模式（仅更新显示，模式切换在main.c处理）
                OLED_ShowString(3, 1, "Mode:MV");
                break;
            
            case 6:  // 切换到蓝牙手动模式（仅更新显示）
                OLED_ShowString(3, 1, "Mode:BT");
                break;
            
            default:  // 无效指令 → 小车停止
                TIM_SetCompare1(TIM1, 1500);  // PWM中立位（停止）
                TIM_SetCompare4(TIM1, 1500);
                OLED_ShowString(3, 1, "stop   ");
                break;
        }
    }
}

// 对外接口：获取最新的蓝牙指令（用于main.c模式切换）
uint8_t get_latest_bluetooth_cmd(void)
{
    static uint8_t latest_cmd = 0;  // 保存最新有效指令
    
    // 若缓冲区有数据，更新最新指令（不清除缓冲区，仅读取）
    if (!is_rx_buffer_empty())
    {
        // 遍历缓冲区，获取最后一个存入的指令（最新指令）
        uint8_t temp_tail = buf_tail;
        while (temp_tail != buf_head)
        {
            latest_cmd = rx_buffer[temp_tail];
            temp_tail = (temp_tail + 1) % BUFFER_SIZE;
        }
    }
    
    return latest_cmd;
}