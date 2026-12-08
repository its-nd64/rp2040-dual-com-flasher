#include <algorithm>
#include <array>
#include <cstdint>
#include "pico/stdlib.h"
#include "hardware/uart.h"
#include "hardware/irq.h"
#include "tusb.h"

namespace {

constexpr uint UART0_TX_PIN  = 0;
constexpr uint UART0_RX_PIN  = 1;
constexpr uint UART0_EN_PIN  = 2;
constexpr uint UART0_IO0_PIN = 3;

constexpr uint UART1_TX_PIN  = 4;
constexpr uint UART1_RX_PIN  = 5;
constexpr uint UART1_EN_PIN  = 6;
constexpr uint UART1_IO0_PIN = 7;

// When the host asserts DTR and RTS together (esptool sets them in two
// steps, and terminals do it on open), keep the previous EN/IO0 state this
// long so the transient does not release EN before IO0 is low.
constexpr uint32_t RESET_SETTLE_MS = 10;

struct BridgePort {
    uart_inst_t *uart;
    uint en_pin;
    uint io0_pin;
    uint32_t baud{115200};
    uint data_bits{8};
    uint stop_bits{1};
    uart_parity_t parity{UART_PARITY_NONE};
    std::array<uint8_t, 2048> rx_buf{};
    volatile uint16_t rx_head{0};
    volatile uint16_t rx_tail{0};
    bool dtr{false};
    bool rts{false};
    bool pending{false};
    absolute_time_t apply_at{};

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

// Open-drain: the output latch is always 0, so direction OUT = pull low,
// direction IN = released (hi-Z). The ESP32 side provides the pull-ups.
inline void set_pin(uint pin, bool low) {
    gpio_set_dir(pin, low ? GPIO_OUT : GPIO_IN);
}

// Same truth table as the usual ESP32 auto-reset transistor circuit.
void apply_lines(BridgePort &p) {
    const bool en_low  = p.rts && !p.dtr;
    const bool io0_low = p.dtr && !p.rts;

    // pull first, release second, so IO0 is already low when EN rises
    if (io0_low)  set_pin(p.io0_pin, true);
    if (en_low)   set_pin(p.en_pin, true);
    if (!io0_low) set_pin(p.io0_pin, false);
    if (!en_low)  set_pin(p.en_pin, false);
}

void init_port(uint8_t idx, uint tx, uint rx, irq_handler_t irq_fn, uint irq_num) {
    auto &p = ports[idx];
    uart_init(p.uart, 115200);
    gpio_set_function(tx, GPIO_FUNC_UART);
    gpio_set_function(rx, GPIO_FUNC_UART);
    uart_set_fifo_enabled(p.uart, true);

    for (uint pin : {p.en_pin, p.io0_pin}) {
        gpio_init(pin);
        gpio_put(pin, false);
        gpio_set_dir(pin, GPIO_IN);   // released
    }

    irq_set_exclusive_handler(irq_num, irq_fn);
    irq_set_enabled(irq_num, true);
    uart_set_irq_enables(p.uart, true, false);
}

void service_port(uint8_t i) {
    auto &p = ports[i];

    if (p.pending && time_reached(p.apply_at)) {
        p.pending = false;
        apply_lines(p);
    }

    // USB -> UART
    while (uart_is_writable(p.uart) && tud_cdc_n_available(i)) {
        uint8_t ch;
        if (!tud_cdc_n_read(i, &ch, 1)) break;
        uart_putc_raw(p.uart, ch);
    }

    // UART -> USB (only take what the USB buffer can hold)
    if (p.rx_head != p.rx_tail) {
        std::array<uint8_t, 64> tmp{};
        const uint32_t room = std::min<uint32_t>(tud_cdc_n_write_available(i), tmp.size());
        uint32_t count = 0;
        while (p.rx_head != p.rx_tail && count < room) {
            tmp[count++] = p.rx_buf[p.rx_tail];
            p.rx_tail = (p.rx_tail + 1) % p.rx_buf.size();
        }
        if (count) {
            tud_cdc_n_write(i, tmp.data(), count);
            tud_cdc_n_write_flush(i);
        }
    }
}

}  // namespace

extern "C" void tud_cdc_line_state_cb(uint8_t itf, bool dtr, bool rts) {
    if (itf >= ports.size()) return;
    auto &p = ports[itf];
    p.dtr = dtr;
    p.rts = rts;

    if (dtr && rts) {
        p.pending = true;
        p.apply_at = make_timeout_time_ms(RESET_SETTLE_MS);
    } else {
        p.pending = false;
        apply_lines(p);
    }
}

extern "C" void tud_cdc_line_coding_cb(uint8_t itf, cdc_line_coding_t const *coding) {
    if (itf >= ports.size()) return;
    auto &p = ports[itf];

    if (coding->bit_rate == 0) return;

    const auto parity = (coding->parity == 1) ? UART_PARITY_ODD :
                        (coding->parity == 2) ? UART_PARITY_EVEN : UART_PARITY_NONE;
    const uint stop_bits = (coding->stop_bits == 2) ? 2 : 1;
    const uint data_bits = std::clamp<uint>(coding->data_bits, 5, 8);

    if (coding->bit_rate == p.baud && data_bits == p.data_bits &&
        stop_bits == p.stop_bits && parity == p.parity) {
        return;
    }

    if (coding->bit_rate != p.baud) uart_set_baudrate(p.uart, coding->bit_rate);
    if (data_bits != p.data_bits || stop_bits != p.stop_bits || parity != p.parity) {
        uart_set_format(p.uart, data_bits, stop_bits, parity);
    }

    p.baud = coding->bit_rate;
    p.data_bits = data_bits;
    p.stop_bits = stop_bits;
    p.parity = parity;
}

int main() {
    tusb_init();
    init_port(0, UART0_TX_PIN, UART0_RX_PIN, on_uart0_rx, UART0_IRQ);
    init_port(1, UART1_TX_PIN, UART1_RX_PIN, on_uart1_rx, UART1_IRQ);

    while (true) {
        tud_task();
        for (uint8_t i = 0; i < ports.size(); ++i) {
            service_port(i);
        }
    }
}
