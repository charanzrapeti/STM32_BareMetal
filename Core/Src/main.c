#include "stm32f103xb.h"

void delay(volatile uint32_t t)
{
    while(t--) __asm__("nop");
}

int main(void)
{
    // 1. Enable GPIOB clock (RCC APB2ENR)
    RCC->APB2ENR |= (1 << 3);   // IOBEN = bit 3

    // 2. Configure PB2 as output push-pull
    // GPIOB_CRL controls pins 0–7
    // PB2 = bits 11:8

    GPIOB->CRL &= ~(0xF << (4 * 2));   // clear mode+config
    GPIOB->CRL |=  (0x1 << (4 * 2));   // 50 MHz output push-pull

    while(1)
    {
        GPIOB->ODR ^= (1 << 2);  // toggle PB2
        delay(1000000);
    }
}