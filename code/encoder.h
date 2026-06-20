#ifndef _encoder_h
#define _encoder_h

extern volatile int speed_now_left;
extern volatile int speed_now_right;
void oled_show(void);
extern uint8_t print_flag;
extern volatile uint8_t flag_10ms;
#endif
