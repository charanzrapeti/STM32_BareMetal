#ifndef USB_CDC_H
#define USB_CDC_H

#include <stddef.h>
#include <stdint.h>

void usb_cdc_init(void);
uint8_t usb_cdc_is_configured(void);
size_t usb_cdc_write(const uint8_t *data, size_t length);
void usb_cdc_write_blocking(const uint8_t *data, size_t length);
void usb_cdc_write_string(const char *text);

#endif
