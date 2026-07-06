#include <stdint.h>
#include "stm32f103xb.h"
#include "uart.h"

void delay(volatile uint32_t t)
{
    while (t-- != 0U)
    {
        __asm__("nop");
    }
}

int main(void)
{
    static const uint8_t message_buffer[] =
        "STM32F103C8T6 USART1 bare-metal interrupt TX\r\n";

    uart_config_t uart_config = {
        .baud_rate = 9600U,
        .word_length = UART_WORD_LENGTH_8B,
        .parity = UART_PARITY_NONE,
        .stop_bits = UART_STOP_BITS_1
    };

    uart1_init(&uart_config);

    /*
     * Optional heartbeat on PB2 so you can see the firmware is alive even
     * without a serial terminal connected.
     */
    RCC->APB2ENR |= RCC_APB2ENR_IOPBEN;
    GPIOB->CRL &= ~(0xFU << (4U * 2U));
    GPIOB->CRL |=  (0x1U << (4U * 2U));

    while (1)
    {
        uart1_write_blocking(message_buffer, sizeof(message_buffer) - 1U);
        GPIOB->ODR ^= (1U << 2);
        delay(1000000U);
    }
}
