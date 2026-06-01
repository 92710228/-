#ifndef __ULTRASONIC_H
#define __ULTRASONIC_H
void ltrasonic_init(void);
void start_measure(void);
uint16_t calculate_distance(void);
void gpio_ultrasonic_init(void);
void ultrasonic_tim_nvic_exti_init(void);
#endif