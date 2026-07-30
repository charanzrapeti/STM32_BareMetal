#include <stdint.h>
#include "stm32f103xb.h"
#include "usb_cdc.h"

void delay(volatile uint32_t t)
{
    while (t-- != 0U)
    {
        __asm__("nop");
    }
}

int main(void)
{
    static const uint8_t message_buffer[] = "hello From USB COM3 \r\n";

    /*
     * Optional heartbeat on PB2 so you can see the firmware is alive even
     * before the USB virtual COM port is opened by the host.
     */
    RCC->APB2ENR |= RCC_APB2ENR_IOPBEN;
    GPIOB->CRL &= ~(0xFU << (4U * 2U));
    GPIOB->CRL |=  (0x1U << (4U * 2U));

    usb_cdc_init();

    while (1)
    {
        if (usb_cdc_is_configured() != 0U)
        {
            usb_cdc_write_blocking(message_buffer, sizeof(message_buffer) - 1U);
        }

        GPIOB->ODR ^= (1U << 2);
        delay(9000000U);
    }
}
