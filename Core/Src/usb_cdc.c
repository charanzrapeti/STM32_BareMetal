#include "usb_cdc.h"
#include "stm32f103xb.h"
#include "system_stm32f1xx.h"

#define USB_EP0_SIZE                 64U
#define USB_CDC_PACKET_SIZE          64U

#define USB_BTABLE_OFFSET            0x000U
#define USB_EP0_RX_PMA               0x040U
#define USB_EP0_TX_PMA               0x080U
#define USB_EP1_TX_PMA               0x0C0U
#define USB_EP2_TX_PMA               0x100U
#define USB_EP3_RX_PMA               0x140U

#define USB_STAT_DISABLED            0x0000U
#define USB_STAT_STALL               0x0010U
#define USB_STAT_NAK                 0x0020U
#define USB_STAT_VALID               0x0030U
#define USB_STAT_TX_MASK             0x0030U
#define USB_STAT_RX_MASK             0x3000U

#define USB_REQ_GET_STATUS           0x00U
#define USB_REQ_SET_ADDRESS          0x05U
#define USB_REQ_GET_DESCRIPTOR       0x06U
#define USB_REQ_GET_CONFIGURATION    0x08U
#define USB_REQ_SET_CONFIGURATION    0x09U
#define USB_REQ_SET_INTERFACE        0x0BU

#define USB_CDC_SET_LINE_CODING      0x20U
#define USB_CDC_GET_LINE_CODING      0x21U
#define USB_CDC_SET_CONTROL_LINE     0x22U

#define USB_DESC_DEVICE              0x01U
#define USB_DESC_CONFIGURATION       0x02U
#define USB_DESC_STRING              0x03U

typedef struct
{
    uint8_t bm_request_type;
    uint8_t b_request;
    uint16_t w_value;
    uint16_t w_index;
    uint16_t w_length;
} usb_setup_packet_t;

static const uint8_t usb_device_descriptor[] = {
    18, USB_DESC_DEVICE, 0x00, 0x02, 0x02, 0x02, 0x00, USB_EP0_SIZE,
    0x83, 0x04, 0x40, 0x57, 0x00, 0x01, 1, 2, 3, 1
};

static const uint8_t usb_config_descriptor[] = {
    9, USB_DESC_CONFIGURATION, 67, 0, 2, 1, 0, 0x80, 50,
    9, 4, 0, 0, 1, 0x02, 0x02, 0x01, 0,
    5, 0x24, 0x00, 0x10, 0x01,
    5, 0x24, 0x01, 0x00, 1,
    4, 0x24, 0x02, 0x02,
    5, 0x24, 0x06, 0, 1,
    7, 5, 0x81, 0x03, 8, 0, 255,
    9, 4, 1, 0, 2, 0x0A, 0x00, 0x00, 0,
    7, 5, 0x03, 0x02, USB_CDC_PACKET_SIZE, 0, 0,
    7, 5, 0x82, 0x02, USB_CDC_PACKET_SIZE, 0, 0
};

static const uint8_t usb_string_lang_id[] = { 4, USB_DESC_STRING, 0x09, 0x04 };
static const uint8_t usb_string_manufacturer[] = {
    18, USB_DESC_STRING, 'E', 0, 'F', 0, 'i', 0, 'r', 0, 'm', 0, ' ', 0, 'I', 0, 'o', 0
};
static const uint8_t usb_string_product[] = {
    34, USB_DESC_STRING, 'B', 0, 'l', 0, 'u', 0, 'e', 0, 'P', 0, 'i', 0, 'l', 0,
    'l', 0, ' ', 0, 'U', 0, 'S', 0, 'B', 0, ' ', 0, 'C', 0, 'D', 0, 'C', 0
};
static const uint8_t usb_string_serial[] = {
    18, USB_DESC_STRING, '0', 0, '0', 0, '0', 0, '0', 0, '0', 0, '0', 0, '0', 0, '1', 0
};

static uint8_t line_coding[7] = { 0x80, 0x25, 0x00, 0x00, 0x00, 0x00, 0x08 };
static volatile uint8_t usb_configured;
static volatile uint8_t ep2_tx_busy;
static uint8_t pending_address;
static uint8_t expect_line_coding;
static const uint8_t *ep0_tx_data;
static uint16_t ep0_tx_length;
static uint16_t ep0_tx_offset;

static void usb_clock_init(void);
static void usb_reset(void);
static void usb_handle_setup(void);
static void usb_handle_ep0_tx(void);
static void usb_handle_ep0_out(void);
static void usb_handle_ep2_tx(void);
static void usb_ep0_send(const uint8_t *data, uint16_t length);
static void usb_ep0_status_in(void);
static void usb_ep0_stall(void);
static void usb_write_pma(uint16_t pma_offset, const uint8_t *data, uint16_t length);
static void usb_read_pma(uint16_t pma_offset, uint8_t *data, uint16_t length);
static void usb_set_tx_count(uint8_t ep, uint16_t count);
static void usb_set_rx_count(uint8_t ep, uint16_t count);
static uint16_t usb_get_rx_count(uint8_t ep);
static void usb_set_tx_status(uint8_t ep, uint16_t status);
static void usb_set_rx_status(uint8_t ep, uint16_t status);
static void usb_clear_tx_dtog(uint8_t ep);
static void usb_clear_rx_dtog(uint8_t ep);
static volatile uint16_t *usb_ep_reg(uint8_t ep);
static volatile uint16_t *usb_pma_word(uint16_t offset);

void usb_cdc_init(void)
{
    usb_clock_init();

    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN;
    RCC->APB1ENR |= RCC_APB1ENR_USBEN;

    USB->CNTR = USB_CNTR_FRES | USB_CNTR_PDWN;
    USB->CNTR = USB_CNTR_FRES;
    USB->CNTR = 0U;
    USB->ISTR = 0U;
    USB->CNTR = USB_CNTR_CTRM | USB_CNTR_RESETM;

    NVIC_ClearPendingIRQ(USB_LP_CAN1_RX0_IRQn);
    NVIC_EnableIRQ(USB_LP_CAN1_RX0_IRQn);

    USB->DADDR = USB_DADDR_EF;
}

uint8_t usb_cdc_is_configured(void)
{
    return usb_configured;
}

size_t usb_cdc_write(const uint8_t *data, size_t length)
{
    uint16_t packet_length;

    if ((data == 0) || (length == 0U) || (usb_configured == 0U) || (ep2_tx_busy != 0U))
    {
        return 0U;
    }

    packet_length = (length > USB_CDC_PACKET_SIZE) ? USB_CDC_PACKET_SIZE : (uint16_t)length;
    usb_write_pma(USB_EP2_TX_PMA, data, packet_length);
    usb_set_tx_count(2U, packet_length);
    ep2_tx_busy = 1U;
    usb_set_tx_status(2U, USB_STAT_VALID);

    return packet_length;
}

void usb_cdc_write_blocking(const uint8_t *data, size_t length)
{
    size_t offset = 0U;

    while (offset < length)
    {
        size_t written = usb_cdc_write(&data[offset], length - offset);

        if (written != 0U)
        {
            offset += written;
        }
    }
}

void usb_cdc_write_string(const char *text)
{
    const char *cursor = text;

    if (text == 0)
    {
        return;
    }

    while (*cursor != '\0')
    {
        cursor++;
    }

    usb_cdc_write_blocking((const uint8_t *)text, (size_t)(cursor - text));
}

void USB_LP_CAN1_RX0_IRQHandler(void)
{
    while ((USB->ISTR & USB_ISTR_CTR) != 0U)
    {
        uint8_t ep = (uint8_t)(USB->ISTR & USB_ISTR_EP_ID);
        uint16_t ep_value = *usb_ep_reg(ep);

        if ((ep_value & USB_EP_CTR_RX) != 0U)
        {
            *usb_ep_reg(ep) = (ep_value & (USB_EP_TYPE_MASK | USB_EP_KIND | USB_EPADDR_FIELD)) |
                              USB_EP_CTR_TX;

            if (ep == 0U)
            {
                if ((ep_value & USB_EP_SETUP) != 0U)
                {
                    usb_handle_setup();
                }
                else
                {
                    usb_handle_ep0_out();
                }
            }
        }

        ep_value = *usb_ep_reg(ep);
        if ((ep_value & USB_EP_CTR_TX) != 0U)
        {
            *usb_ep_reg(ep) = (ep_value & (USB_EP_TYPE_MASK | USB_EP_KIND | USB_EPADDR_FIELD)) |
                              USB_EP_CTR_RX;

            if (ep == 0U)
            {
                usb_handle_ep0_tx();
            }
            else if (ep == 2U)
            {
                usb_handle_ep2_tx();
            }
        }
    }

    if ((USB->ISTR & USB_ISTR_RESET) != 0U)
    {
        USB->ISTR = (uint16_t)~USB_ISTR_RESET;
        usb_reset();
    }
}

static void usb_clock_init(void)
{
    if (SystemCoreClock == 72000000U)
    {
        return;
    }

    RCC->CR |= RCC_CR_HSEON;
    while ((RCC->CR & RCC_CR_HSERDY) == 0U)
    {
    }

    FLASH->ACR = FLASH_ACR_PRFTBE | FLASH_ACR_LATENCY_1;

    RCC->CFGR = RCC_CFGR_PLLSRC |
                RCC_CFGR_PLLMULL9 |
                RCC_CFGR_PPRE1_DIV2;

    RCC->CR |= RCC_CR_PLLON;
    while ((RCC->CR & RCC_CR_PLLRDY) == 0U)
    {
    }

    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL)
    {
    }

    SystemCoreClockUpdate();
}

static void usb_reset(void)
{
    usb_configured = 0U;
    ep2_tx_busy = 0U;
    pending_address = 0U;
    expect_line_coding = 0U;

    USB->BTABLE = USB_BTABLE_OFFSET;
    USB->DADDR = USB_DADDR_EF;

    *usb_pma_word(USB_BTABLE_OFFSET + 0U) = USB_EP0_TX_PMA;
    *usb_pma_word(USB_BTABLE_OFFSET + 2U) = 0U;
    *usb_pma_word(USB_BTABLE_OFFSET + 4U) = USB_EP0_RX_PMA;
    usb_set_rx_count(0U, USB_EP0_SIZE);

    *usb_pma_word(USB_BTABLE_OFFSET + 8U) = USB_EP1_TX_PMA;
    *usb_pma_word(USB_BTABLE_OFFSET + 10U) = 0U;

    *usb_pma_word(USB_BTABLE_OFFSET + 16U) = USB_EP2_TX_PMA;
    *usb_pma_word(USB_BTABLE_OFFSET + 18U) = 0U;

    *usb_pma_word(USB_BTABLE_OFFSET + 24U) = USB_EP3_RX_PMA;
    usb_set_rx_count(3U, USB_CDC_PACKET_SIZE);

    USB->EP0R = USB_EP_CONTROL | 0U;
    USB->EP1R = USB_EP_INTERRUPT | 1U;
    USB->EP2R = USB_EP_BULK | 2U;
    USB->EP3R = USB_EP_BULK | 3U;

    usb_clear_tx_dtog(0U);
    usb_clear_rx_dtog(0U);
    usb_clear_tx_dtog(1U);
    usb_clear_tx_dtog(2U);
    usb_clear_rx_dtog(3U);

    usb_set_tx_status(0U, USB_STAT_NAK);
    usb_set_rx_status(0U, USB_STAT_VALID);
    usb_set_tx_status(1U, USB_STAT_NAK);
    usb_set_tx_status(2U, USB_STAT_NAK);
    usb_set_rx_status(3U, USB_STAT_VALID);
}

static void usb_handle_setup(void)
{
    usb_setup_packet_t setup;
    uint8_t descriptor_type;
    uint8_t descriptor_index;
    const uint8_t *descriptor = 0;
    uint16_t descriptor_length = 0U;
    uint16_t status = 0U;
    uint8_t configuration = usb_configured;

    usb_read_pma(USB_EP0_RX_PMA, (uint8_t *)&setup, sizeof(setup));
    usb_set_rx_count(0U, USB_EP0_SIZE);

    if ((setup.bm_request_type & 0x60U) == 0x20U)
    {
        if ((setup.bm_request_type & 0x80U) != 0U)
        {
            if (setup.b_request == USB_CDC_GET_LINE_CODING)
            {
                usb_ep0_send(line_coding, sizeof(line_coding));
                return;
            }
        }
        else
        {
            if (setup.b_request == USB_CDC_SET_LINE_CODING)
            {
                expect_line_coding = 1U;
                usb_set_rx_status(0U, USB_STAT_VALID);
                usb_set_tx_status(0U, USB_STAT_NAK);
                return;
            }

            if (setup.b_request == USB_CDC_SET_CONTROL_LINE)
            {
                usb_ep0_status_in();
                return;
            }
        }
    }

    switch (setup.b_request)
    {
    case USB_REQ_GET_DESCRIPTOR:
        descriptor_type = (uint8_t)(setup.w_value >> 8);
        descriptor_index = (uint8_t)setup.w_value;

        if (descriptor_type == USB_DESC_DEVICE)
        {
            descriptor = usb_device_descriptor;
            descriptor_length = sizeof(usb_device_descriptor);
        }
        else if (descriptor_type == USB_DESC_CONFIGURATION)
        {
            descriptor = usb_config_descriptor;
            descriptor_length = sizeof(usb_config_descriptor);
        }
        else if (descriptor_type == USB_DESC_STRING)
        {
            if (descriptor_index == 0U)
            {
                descriptor = usb_string_lang_id;
                descriptor_length = sizeof(usb_string_lang_id);
            }
            else if (descriptor_index == 1U)
            {
                descriptor = usb_string_manufacturer;
                descriptor_length = sizeof(usb_string_manufacturer);
            }
            else if (descriptor_index == 2U)
            {
                descriptor = usb_string_product;
                descriptor_length = sizeof(usb_string_product);
            }
            else if (descriptor_index == 3U)
            {
                descriptor = usb_string_serial;
                descriptor_length = sizeof(usb_string_serial);
            }
        }

        if (descriptor != 0)
        {
            if (descriptor_length > setup.w_length)
            {
                descriptor_length = setup.w_length;
            }
            usb_ep0_send(descriptor, descriptor_length);
        }
        else
        {
            usb_ep0_stall();
        }
        break;

    case USB_REQ_SET_ADDRESS:
        pending_address = (uint8_t)(setup.w_value & 0x7FU);
        usb_ep0_status_in();
        break;

    case USB_REQ_SET_CONFIGURATION:
        usb_configured = (setup.w_value != 0U) ? 1U : 0U;
        usb_ep0_status_in();
        break;

    case USB_REQ_GET_CONFIGURATION:
        usb_ep0_send(&configuration, 1U);
        break;

    case USB_REQ_GET_STATUS:
        usb_ep0_send((const uint8_t *)&status, 2U);
        break;

    case USB_REQ_SET_INTERFACE:
        usb_ep0_status_in();
        break;

    default:
        usb_ep0_stall();
        break;
    }
}

static void usb_handle_ep0_tx(void)
{
    if (pending_address != 0U)
    {
        USB->DADDR = USB_DADDR_EF | pending_address;
        pending_address = 0U;
    }

    if (ep0_tx_offset < ep0_tx_length)
    {
        uint16_t packet_length = ep0_tx_length - ep0_tx_offset;

        if (packet_length > USB_EP0_SIZE)
        {
            packet_length = USB_EP0_SIZE;
        }

        usb_write_pma(USB_EP0_TX_PMA, &ep0_tx_data[ep0_tx_offset], packet_length);
        usb_set_tx_count(0U, packet_length);
        ep0_tx_offset = (uint16_t)(ep0_tx_offset + packet_length);
        usb_set_tx_status(0U, USB_STAT_VALID);
    }
    else
    {
        usb_set_rx_status(0U, USB_STAT_VALID);
    }
}

static void usb_handle_ep0_out(void)
{
    uint16_t count = usb_get_rx_count(0U);

    if (expect_line_coding != 0U)
    {
        if (count >= sizeof(line_coding))
        {
            usb_read_pma(USB_EP0_RX_PMA, line_coding, sizeof(line_coding));
        }
        expect_line_coding = 0U;
        usb_ep0_status_in();
    }

    usb_set_rx_count(0U, USB_EP0_SIZE);
    usb_set_rx_status(0U, USB_STAT_VALID);
}

static void usb_handle_ep2_tx(void)
{
    ep2_tx_busy = 0U;
    usb_set_tx_status(2U, USB_STAT_NAK);
}

static void usb_ep0_send(const uint8_t *data, uint16_t length)
{
    uint16_t packet_length = (length > USB_EP0_SIZE) ? USB_EP0_SIZE : length;

    ep0_tx_data = data;
    ep0_tx_length = length;
    ep0_tx_offset = packet_length;

    usb_write_pma(USB_EP0_TX_PMA, data, packet_length);
    usb_set_tx_count(0U, packet_length);
    usb_set_rx_status(0U, USB_STAT_VALID);
    usb_set_tx_status(0U, USB_STAT_VALID);
}

static void usb_ep0_status_in(void)
{
    ep0_tx_data = 0;
    ep0_tx_length = 0U;
    ep0_tx_offset = 0U;
    usb_set_tx_count(0U, 0U);
    usb_set_tx_status(0U, USB_STAT_VALID);
}

static void usb_ep0_stall(void)
{
    usb_set_tx_status(0U, USB_STAT_STALL);
    usb_set_rx_status(0U, USB_STAT_STALL);
}

static void usb_write_pma(uint16_t pma_offset, const uint8_t *data, uint16_t length)
{
    uint16_t i;

    for (i = 0U; i < length; i += 2U)
    {
        uint16_t value = data[i];

        if ((i + 1U) < length)
        {
            value |= (uint16_t)data[i + 1U] << 8;
        }

        *usb_pma_word((uint16_t)(pma_offset + i)) = value;
    }
}

static void usb_read_pma(uint16_t pma_offset, uint8_t *data, uint16_t length)
{
    uint16_t i;

    for (i = 0U; i < length; i += 2U)
    {
        uint16_t value = *usb_pma_word((uint16_t)(pma_offset + i));
        data[i] = (uint8_t)value;

        if ((i + 1U) < length)
        {
            data[i + 1U] = (uint8_t)(value >> 8);
        }
    }
}

static void usb_set_tx_count(uint8_t ep, uint16_t count)
{
    *usb_pma_word((uint16_t)(USB_BTABLE_OFFSET + (ep * 8U) + 2U)) = count;
}

static void usb_set_rx_count(uint8_t ep, uint16_t count)
{
    uint16_t encoded;

    if (count > 62U)
    {
        encoded = (uint16_t)(0x8000U | ((((count + 31U) / 32U) - 1U) << 10U));
    }
    else
    {
        encoded = (uint16_t)(((count + 1U) / 2U) << 10U);
    }

    *usb_pma_word((uint16_t)(USB_BTABLE_OFFSET + (ep * 8U) + 6U)) = encoded;
}

static uint16_t usb_get_rx_count(uint8_t ep)
{
    return (uint16_t)(*usb_pma_word((uint16_t)(USB_BTABLE_OFFSET + (ep * 8U) + 6U)) & 0x03FFU);
}

static void usb_set_tx_status(uint8_t ep, uint16_t status)
{
    volatile uint16_t *reg = usb_ep_reg(ep);
    uint16_t value = *reg;
    uint16_t toggle = (uint16_t)((value ^ status) & USB_STAT_TX_MASK);

    *reg = (uint16_t)((value & (USB_EP_TYPE_MASK | USB_EP_KIND | USB_EPADDR_FIELD)) |
                      USB_EP_CTR_RX |
                      USB_EP_CTR_TX |
                      toggle);
}

static void usb_set_rx_status(uint8_t ep, uint16_t status)
{
    volatile uint16_t *reg = usb_ep_reg(ep);
    uint16_t value = *reg;
    uint16_t toggle = (uint16_t)(((value ^ (status << 8U)) & USB_STAT_RX_MASK));

    *reg = (uint16_t)((value & (USB_EP_TYPE_MASK | USB_EP_KIND | USB_EPADDR_FIELD)) |
                      USB_EP_CTR_RX |
                      USB_EP_CTR_TX |
                      toggle);
}

static void usb_clear_tx_dtog(uint8_t ep)
{
    volatile uint16_t *reg = usb_ep_reg(ep);
    uint16_t value = *reg;

    if ((value & USB_EP_DTOG_TX) != 0U)
    {
        *reg = (uint16_t)((value & (USB_EP_TYPE_MASK | USB_EP_KIND | USB_EPADDR_FIELD)) |
                          USB_EP_CTR_RX |
                          USB_EP_CTR_TX |
                          USB_EP_DTOG_TX);
    }
}

static void usb_clear_rx_dtog(uint8_t ep)
{
    volatile uint16_t *reg = usb_ep_reg(ep);
    uint16_t value = *reg;

    if ((value & USB_EP_DTOG_RX) != 0U)
    {
        *reg = (uint16_t)((value & (USB_EP_TYPE_MASK | USB_EP_KIND | USB_EPADDR_FIELD)) |
                          USB_EP_CTR_RX |
                          USB_EP_CTR_TX |
                          USB_EP_DTOG_RX);
    }
}

static volatile uint16_t *usb_ep_reg(uint8_t ep)
{
    return (__IO uint16_t *)((uint32_t)&USB->EP0R + ((uint32_t)ep * 4U));
}

static volatile uint16_t *usb_pma_word(uint16_t offset)
{
    return (__IO uint16_t *)(USB_PMAADDR + ((uint32_t)offset * 2U));
}
