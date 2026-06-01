#ifndef __BIUETOOTH_H
#define __BIUETOOTH_H
void usart_bluetooth_init(void);
void bluetooth_mode(void);
uint8_t is_buffer_not_empty(void);
uint8_t get_latest_bluetooth_cmd(void);
uint8_t read_rx_buffer(void);
uint8_t is_rx_buffer_empty(void);
#endif
