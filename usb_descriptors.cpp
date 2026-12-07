#include <array>
#include <cstring>
#include "tusb.h"
#include "pico/unique_id.h"

namespace {

constexpr uint16_t USB_VID = 0x2E8A;
constexpr uint16_t USB_PID = 0x000A;
constexpr uint16_t USB_BCD = 0x0200;

constexpr tusb_desc_device_t desc_device = {
    .bLength            = sizeof(tusb_desc_device_t),
    .bDescriptorType    = TUSB_DESC_DEVICE,
    .bcdUSB             = USB_BCD,
    .bDeviceClass       = TUSB_CLASS_MISC,
    .bDeviceSubClass    = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol    = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0    = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor           = USB_VID,
    .idProduct          = USB_PID,
    .bcdDevice          = 0x0100,
    .iManufacturer      = 0x01,
    .iProduct           = 0x02,
    .iSerialNumber      = 0x03,
    .bNumConfigurations = 0x01
};

enum {
    ITF_NUM_CDC_0 = 0,
    ITF_NUM_CDC_0_DATA,
    ITF_NUM_CDC_1,
    ITF_NUM_CDC_1_DATA,
    ITF_NUM_TOTAL
};

constexpr uint8_t EPNUM_CDC_0_NOTIF = 0x81;
constexpr uint8_t EPNUM_CDC_0_OUT   = 0x02;
constexpr uint8_t EPNUM_CDC_0_IN    = 0x82;

constexpr uint8_t EPNUM_CDC_1_NOTIF = 0x83;
constexpr uint8_t EPNUM_CDC_1_OUT   = 0x04;
constexpr uint8_t EPNUM_CDC_1_IN    = 0x84;

constexpr uint16_t CONFIG_TOTAL_LEN = TUD_CONFIG_DESC_LEN + 2 * TUD_CDC_DESC_LEN;

constexpr uint8_t desc_configuration[] = {
    TUD_CONFIG_DESCRIPTOR(1, ITF_NUM_TOTAL, 0, CONFIG_TOTAL_LEN, 0x00, 250),
    TUD_CDC_DESCRIPTOR(ITF_NUM_CDC_0, 4, EPNUM_CDC_0_NOTIF, 8, EPNUM_CDC_0_OUT, EPNUM_CDC_0_IN, 64),
    TUD_CDC_DESCRIPTOR(ITF_NUM_CDC_1, 5, EPNUM_CDC_1_NOTIF, 8, EPNUM_CDC_1_OUT, EPNUM_CDC_1_IN, 64),
};

char serial_str[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1]{};

constexpr std::array<const char *, 6> string_desc_arr = {
    "\x09\x04",
    "Raspberry Pi",
    "RP2040 Dual ESP32 Bridge",
    serial_str,
    "ESP32 Bridge Port 0",
    "ESP32 Bridge Port 1",
};

uint16_t desc_str[32]{};

}

extern "C" uint8_t const *tud_descriptor_device_cb() {
    return reinterpret_cast<uint8_t const *>(&desc_device);
}

extern "C" uint8_t const *tud_descriptor_configuration_cb(uint8_t index) {
    (void)index;
    return desc_configuration;
}

extern "C" uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid) {
    (void)langid;
    uint8_t chr_count = 0;

    if (index == 0) {
        std::memcpy(&desc_str[1], string_desc_arr[0], 2);
        chr_count = 1;
    } else {
        if (index == 3 && serial_str[0] == '\0') {
            pico_get_unique_board_id_string(serial_str, sizeof(serial_str));
        }
        if (index >= string_desc_arr.size()) return nullptr;

        const char *str = string_desc_arr[index];
        chr_count = static_cast<uint8_t>(std::strlen(str));
        if (chr_count > 31) chr_count = 31;

        for (uint8_t i = 0; i < chr_count; ++i) {
            desc_str[1 + i] = str[i];
        }
    }

    desc_str[0] = static_cast<uint16_t>((TUSB_DESC_STRING << 8) | (2 * chr_count + 2));
    return desc_str;
}
