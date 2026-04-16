#include "Debug.h"
#include "cstdarg"

#define MAX_CHANNELS 40

static float vofa_buffer[MAX_CHANNELS];
static int max_ch = 0;

extern "C" int __io_putchar(int ch){
    HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 0xFFFF);
    return ch;
}


void Debug::print(const char* fmt, ...){
    va_list args;
    va_start(args, fmt);
    vprintf(fmt, args);
    va_end(args);
}

void Debug::print_vofa(float* pList, int len){
    uint8_t tail[4]{0x00, 0x00, 0x80, 0x7f};
    HAL_UART_Transmit(&hdebuguart, (uint8_t *)pList, sizeof(float)*len, 0xFFFF);
    HAL_UART_Transmit(&hdebuguart, tail, 4, 0xFFFF);
}

void Debug::write_list(float v, int channel){
    if(channel < 0 || channel >= MAX_CHANNELS) return;
    vofa_buffer[channel] = v;
    if(channel >= max_ch) max_ch = channel;
}

void Debug::send_list(){
    print_vofa(vofa_buffer, max_ch + 1);
}
