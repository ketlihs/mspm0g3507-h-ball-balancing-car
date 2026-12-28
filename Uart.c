#include "Uart.h"

void uart0_send_char(char ch)
{
	while( DL_UART_isBusy(UART_0_INST) == true );
	DL_UART_Main_transmitData(UART_0_INST, ch);

}
void uart0_send_string(char* str)
{
	while(*str!=0&&str!=0)
	{
		uart0_send_char(*str++);
	}
}

int uart0_try_read_byte(unsigned char *byte_value)
{
	unsigned char rx_data = 0;

	if (byte_value == 0)
	{
		return 0;
	}

	if (!DL_UART_Main_receiveDataCheck(UART_0_INST, &rx_data))
	{
		return 0;
	}

	*byte_value = rx_data;
	return 1;
}

int uart0_try_read_digit(unsigned char *digit)
{
	unsigned char rx_data = 0;

	if (!DL_UART_Main_receiveDataCheck(UART_0_INST, &rx_data))
	{
		return 0;
	}

	if (rx_data >= '0' && rx_data <= '9')
	{
		*digit = (unsigned char)(rx_data - '0');
		return 1;
	}

	if (rx_data <= 9)
	{
		*digit = rx_data;
		return 1;
	}

	return 0;
}

int uart0_read_available(unsigned char *last_byte, unsigned char *last_digit, int *byte_count)
{
	unsigned char rx_data = 0;
	int got_any = 0;

	while (DL_UART_Main_receiveDataCheck(UART_0_INST, &rx_data))
	{
		*last_byte = rx_data;
		(*byte_count)++;
		got_any = 1;

		if (rx_data >= '0' && rx_data <= '9')
		{
			*last_digit = (unsigned char)(rx_data - '0');
		}
		else if (rx_data <= 9)
		{
			*last_digit = rx_data;
		}
	}

	return got_any;
}

int uart0_try_read_tracking_error(int *tracking_error, int *line_found)
{
	static char frame_buf[12];
	static unsigned int frame_len = 0;
	unsigned char rx_data = 0;

	while (DL_UART_Main_receiveDataCheck(UART_0_INST, &rx_data))
	{
		if (rx_data == '\r')
		{
			continue;
		}

		if (rx_data == '\n')
		{
			frame_buf[frame_len] = '\0';

			if ((frame_len == 5) &&
				(frame_buf[0] == 'T') &&
				((frame_buf[1] == '+') || (frame_buf[1] == '-')) &&
				(frame_buf[2] >= '0') && (frame_buf[2] <= '9') &&
				(frame_buf[3] >= '0') && (frame_buf[3] <= '9') &&
				(frame_buf[4] >= '0') && (frame_buf[4] <= '9'))
			{
				int value = (frame_buf[2] - '0') * 100 +
				            (frame_buf[3] - '0') * 10 +
				            (frame_buf[4] - '0');

				if (frame_buf[1] == '-')
				{
					value = -value;
				}

				*tracking_error = value;
				*line_found = 1;
				frame_len = 0;
				return 1;
			}

			if ((frame_len == 4) &&
				(frame_buf[0] == 'L') &&
				(frame_buf[1] == 'O') &&
				(frame_buf[2] == 'S') &&
				(frame_buf[3] == 'T'))
			{
				*tracking_error = 0;
				*line_found = 0;
				frame_len = 0;
				return 1;
			}

			frame_len = 0;
			continue;
		}

		if (frame_len < (sizeof(frame_buf) - 1U))
		{
			frame_buf[frame_len++] = (char)rx_data;
		}
		else
		{
			frame_len = 0;
		}
	}

	return 0;
}

int uart0_try_read_line(char *line_buf, unsigned int line_buf_size, unsigned int *out_frame_len, unsigned char *last_byte, unsigned int *byte_count)
{
	static char frame_buf[32];
	static unsigned int rx_frame_len = 0;
	unsigned char rx_data = 0;

	if ((line_buf == 0) || (line_buf_size == 0U) || (out_frame_len == 0) || (last_byte == 0) || (byte_count == 0))
	{
		return 0;
	}

	while (DL_UART_Main_receiveDataCheck(UART_0_INST, &rx_data))
	{
		*last_byte = rx_data;
		(*byte_count)++;

		if (rx_data == '\r')
		{
			continue;
		}

		if (rx_data == '\n')
		{
			unsigned int copy_len = rx_frame_len;

			frame_buf[rx_frame_len] = '\0';
			*out_frame_len = rx_frame_len;
			if (copy_len >= line_buf_size)
			{
				copy_len = line_buf_size - 1U;
			}

			for (unsigned int i = 0; i < copy_len; i++)
			{
				unsigned char ch = (unsigned char)frame_buf[i];
				if ((ch >= 32U) && (ch <= 126U))
				{
					line_buf[i] = (char)ch;
				}
				else
				{
					line_buf[i] = '.';
				}
			}
			line_buf[copy_len] = '\0';
			rx_frame_len = 0;
			return 1;
		}

		if (rx_frame_len < (sizeof(frame_buf) - 1U))
		{
			frame_buf[rx_frame_len++] = (char)rx_data;
		}
		else
		{
			rx_frame_len = 0;
		}
	}

	return 0;
}
