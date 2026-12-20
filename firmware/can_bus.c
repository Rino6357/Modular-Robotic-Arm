// can_bus.c -- PIO0 can2040 driver wrapper with interrupt-safe RX queue.
#include "can_bus.h"

#include "hardware/clocks.h"
#include "hardware/irq.h"
#include "hardware/sync.h"

#define CAN_PIO_NUM      0u
#define CAN_RX_RING_SIZE 32u   // must be a power of 2
#define CAN_RX_RING_MASK (CAN_RX_RING_SIZE - 1u)

static struct can2040 cbus;

static struct can2040_msg rx_ring[CAN_RX_RING_SIZE];
static volatile uint32_t  rx_head  = 0;
static volatile uint32_t  rx_tail  = 0;
static volatile uint32_t  rx_drops = 0;

static void can2040_cb(struct can2040 *cd, uint32_t notify, struct can2040_msg *msg)
{
    (void)cd;
    if (notify != CAN2040_NOTIFY_RX) {
        return;
    }

    uint32_t next_head = (rx_head + 1u) & CAN_RX_RING_MASK;
    if (next_head == rx_tail) {
        rx_drops++;
        return;
    }

    rx_ring[rx_head] = *msg;
    __dmb();
    rx_head = next_head;
}

static void pio0_irq0_handler(void)
{
    can2040_pio_irq_handler(&cbus);
}

void can_bus_init(void)
{
    can2040_setup(&cbus, CAN_PIO_NUM);
    can2040_callback_config(&cbus, can2040_cb);

    irq_set_exclusive_handler(PIO0_IRQ_0, pio0_irq0_handler);
    irq_set_priority(PIO0_IRQ_0, 1);
    irq_set_enabled(PIO0_IRQ_0, true);

    can2040_start(&cbus, clock_get_hz(clk_sys), CAN_BITRATE, CAN_PIN_RX, CAN_PIN_TX);
}

bool can_bus_send(const struct can2040_msg *msg)
{
    if (!msg) {
        return false;
    }

    // can2040_transmit() expects a non-const pointer and writes into its internal TX queue.
    struct can2040_msg copy = *msg;

    uint32_t saved = save_and_disable_interrupts();
    bool ok = false;
    if (can2040_check_transmit(&cbus)) {
        ok = (can2040_transmit(&cbus, &copy) == 0);
    }
    restore_interrupts(saved);
    return ok;
}

bool can_bus_pop(struct can2040_msg *out)
{
    if (!out || rx_tail == rx_head) {
        return false;
    }

    *out = rx_ring[rx_tail];
    __dmb();
    rx_tail = (rx_tail + 1u) & CAN_RX_RING_MASK;
    return true;
}

uint32_t can_bus_rx_drops(void)
{
    return rx_drops;
}
