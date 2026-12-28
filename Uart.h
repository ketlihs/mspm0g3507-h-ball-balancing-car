#include "ti_msp_dl_config.h"
#include "stdio.h"
void uart0_send_char(char ch);
void uart0_send_string(char* str);
int uart0_try_read_digit(unsigned char *digit);
int uart0_read_available(unsigned char *last_byte, unsigned char *last_digit, int *byte_count);
int uart0_try_read_tracking_error(int *tracking_error, int *line_found);
int uart0_try_read_line(char *line_buf, unsigned int line_buf_size, unsigned int *frame_len, unsigned char *last_byte, unsigned int *byte_count);
int uart0_try_read_byte(unsigned char *byte_value);
