#include <array>
#include <cstdint>
#include "pico/stdlib.h"
#include "hardware/uart.h"
#include "hardware/irq.h"
#include "tusb.h"

namespace {

constexpr uint UART0_TX_PIN = 0;
constexpr uint UART0_RX_PIN = 1;
constexpr uint UART0_EN_PIN = 2;
constexpr uint UART0_IO0_PIN = 3;

constexpr uint UART1_TX_PIN = 4;
constexpr uint UART1_RX_PIN = 5;
constexpr uint UART1_EN_PIN = 6;
constexpr uint UART1_IO0_PIN = 7;

struct BridgePort {
    uart_inst_t *uart;
    uint en_pin;
    uint io0_pin;
    std::array<uint8_t, 512> rx_buf{};
    volatile uint16_t rx_head{0};
    volatile uint16_t rx_tail{0};

    void push_rx(uint8_t b) {
        uint16_t next = (rx_head + 1) % rx_buf.size();
        if (next != rx_tail) {
            rx_buf[rx_head] = b;
            rx_head = next;
        }
    }
};

std::array<BridgePort, 2> ports{{
    {uart0, UART0_EN_PIN, UART0_IO0_PIN},
    {uart1, UART1_EN_PIN, UART1_IO0_PIN}
}};

void on_uart0_rx() {
    while (uart_is_readable(uart0)) {
        ports[0].push_rx(uart_getc(uart0));
    }
}

void on_uart1_rx() {
    while (uart_is_readable(uart1)) {
        ports[1].push_rx(uart_getc(uart1));
    }
}

void init_port(uint8_t idx, uint tx, uint rx, irq_handler_t irq_fn, uint irq_num) {
    auto &p = ports[idx];
    uart_init(p.uart, 115200);
    gpio_set_function(tx, GPIO_FUNC_UART);
    gpio_set_function(rx, GPIO_FUNC_UART);
    uart_set_fifo_enabled(p.uart, true);

    gpio_init(p.en_pin);
    gpio_set_dir(p.en_pin, GPIO_OUT);
    gpio_put(p.en_pin, true);

    gpio_init(p.io0_pin);
    gpio_set_dir(p.io0_pin, GPIO_OUT);
    gpio_put(p.io0_pin, true);

    irq_set_exclusive_handler(irq_num, irq_fn);
    irq_set_enabled(irq_num, true);
    uart_set_irq_enables(p.uart, true, false);
}

}

extern "C" void tud_cdc_line_state_cb(uint8_t itf, bool dtr, bool rts) {
    if (itf >= ports.size()) return;
    gpio_put(ports[itf].en_pin, !(rts && !dtr));
    gpio_put(ports[itf].io0_pin, !(dtr && !rts));
}

extern "C" void tud_cdc_line_coding_cb(uint8_t itf, cdc_line_coding_t const *coding) {
    if (itf >= ports.size()) return;
    auto parity = (coding->parity == 1) ? UART_PARITY_ODD :
                  (coding->parity == 2) ? UART_PARITY_EVEN : UART_PARITY_NONE;
    uint stop_bits = (coding->stop_bits == 2) ? 2 : 1;

    uart_set_baudrate(ports[itf].uart, coding->bit_rate);
    uart_set_format(ports[itf].uart, coding->data_bits, stop_bits, parity);
}

int main() {
    tusb_init();
    init_port(0, UART0_TX_PIN, UART0_RX_PIN, on_uart0_rx, UART0_IRQ);
    init_port(1, UART1_TX_PIN, UART1_RX_PIN, on_uart1_rx, UART1_IRQ);

    while (true) {
        tud_task();
        for (uint8_t i = 0; i < ports.size(); ++i) {
            auto &p = ports[i];
            while (tud_cdc_n_available(i) && uart_is_writable(p.uart)) {
                uint8_t ch;
                if (tud_cdc_n_read(i, &ch, 1)) {
                    uart_putc_raw(p.uart, ch);
                }
            }
            if (p.rx_head != p.rx_tail) {
                std::array<uint8_t, 64> tmp{};
                uint32_t count = 0;
                while (p.rx_head != p.rx_tail && count < tmp.size()) {
                    tmp[count++] = p.rx_buf[p.rx_tail];
                    p.rx_tail = (p.rx_tail + 1) % p.rx_buf.size();
                }
                tud_cdc_n_write(i, tmp.data(), count);
                tud_cdc_n_write_flush(i);
            }
        }
    }
}
