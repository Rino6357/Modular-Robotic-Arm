// node.c -- one robot-arm axis.
// CAN commands come in (can2040 on PIO0), step pulses go out to an A4988 (PIO1).

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/pio.h"
#include "hardware/clocks.h"
#include "stepper.pio.h"      // generated from stepper.pio
#include "can_protocol.h"
#include "can_bus.h"

// Which board is this? Change it here, or build with: cmake .. -DNODE_ID=3
#ifndef NODE_ID
#define NODE_ID 1
#endif

// ---- Pins (Rev 1 PCB — RobotArm.SchDoc) -------------------------------------
// CAN RX/TX are GP5/GP10 (configure matching pins in can_bus.h).
#define PIN_I2C_SDA  2     // AS5600 magnetic encoder I2C SDA
#define PIN_I2C_SCL  3     // AS5600 magnetic encoder I2C SCL
#define PIN_CAN_RX   5     // SN65HVD234 CANRX (used by can2040 on PIO0)
#define PIN_CAN_TX   10    // SN65HVD234 CANTX (used by can2040 on PIO0)

#define PIN_DIR      16    // A4988 DIR
#define PIN_STEP     17    // A4988 STEP (driven by PIO1 state machine)
#define PIN_SLEEP    18    // A4988 SLEEP (active low; pull high to stay awake)
#define PIN_RESET    22    // A4988 RESET (active low; pull high to operate)
#define PIN_MS3      23    // A4988 MS3
#define PIN_MS2      24    // A4988 MS2
#define PIN_MS1      25    // A4988 MS1
#define PIN_EN       29    // A4988 ENABLE (active low)

// ---- Settings ---------------------------------------------------------------
#define STEP_PIO          pio1   // pio0 belongs to can2040
#define CYCLES_PER_PULSE  35     // must match stepper.pio: 2 + 32 + 1
#define MIN_RATE          55     // steps/s: slowest the PIO clock divider can reach
#define MAX_RATE          20000  // steps/s: keeps STEP high time well above the A4988's 1 us minimum
#define HEARTBEAT_MS      100    // how often this board reports its status

static uint step_sm;
static uint step_offset;

// Everything this board knows about itself.
static struct {
    uint8_t  state;          // STATE_*
    bool     enabled;        // A4988 outputs on?
    uint8_t  microstep;      // divisor: 1, 2, 4, 8 or 16
    int32_t  position16;     // position in 1/16-step units
    int32_t  move_steps;     // move in progress (signed, current-mode microsteps)
    int32_t  pending_steps;  // move loaded and waiting for SYNC
    uint16_t pending_rate;
} ctl = { .state = STATE_IDLE, .enabled = false, .microstep = 16 };

// ---- A4988 control pins -----------------------------------------------------

static void driver_enable(bool on)
{
    gpio_put(PIN_EN, !on);   // active low
    ctl.enabled = on;
}

// MS1/MS2/MS3 pattern for each microstep divisor (from the A4988 datasheet).
static bool set_microstep(uint8_t divisor)
{
    static const struct { uint8_t div, ms1, ms2, ms3; } table[] = {
        {  1, 0, 0, 0 },
        {  2, 1, 0, 0 },
        {  4, 0, 1, 0 },
        {  8, 1, 1, 0 },
        { 16, 1, 1, 1 },
    };
    for (unsigned i = 0; i < sizeof table / sizeof table[0]; i++) {
        if (table[i].div == divisor) {
            gpio_put(PIN_MS1, table[i].ms1);
            gpio_put(PIN_MS2, table[i].ms2);
            gpio_put(PIN_MS3, table[i].ms3);
            ctl.microstep = divisor;
            return true;
        }
    }
    return false;
}

// ---- Status frame -----------------------------------------------------------

static void send_status(void)
{
    struct can2040_msg m = {0};
    m.id  = MAKE_ID(TYPE_STATUS, NODE_ID);
    m.dlc = STATUS_DLC;
    memcpy(&m.data[0], &ctl.position16, 4);
    m.data[4] = ctl.state;
    m.data[5] = ctl.enabled ? STATUS_FLAG_ENABLED : 0;
    can_bus_send(&m);
}

// ---- Stepper (PIO) ----------------------------------------------------------

static void stepper_init(void)
{
    step_offset = pio_add_program(STEP_PIO, &stepper_program);
    step_sm     = pio_claim_unused_sm(STEP_PIO, true);
    stepper_program_init(STEP_PIO, step_sm, step_offset, PIN_STEP);
}

// Start a move. The sign of `steps` picks the direction.
static void stepper_start(int32_t steps, uint16_t rate)
{
    uint32_t n = (uint32_t)abs(steps);
    if (rate < MIN_RATE) rate = MIN_RATE;
    if (rate > MAX_RATE) rate = MAX_RATE;

    // steps/s = state machine clock / CYCLES_PER_PULSE, so:
    float div = (float)clock_get_hz(clk_sys) / (float)(CYCLES_PER_PULSE * (uint32_t)rate);
    if (div < 1.0f)     div = 1.0f;
    if (div > 65535.0f) div = 65535.0f;

    gpio_put(PIN_DIR, steps >= 0);   // which way is "positive" depends on how the coils are wired
    sleep_us(2);                     // A4988 needs DIR stable before the first STEP edge
    pio_sm_set_clkdiv(STEP_PIO, step_sm, div);
    pio_interrupt_clear(STEP_PIO, 0);
    pio_sm_put_blocking(STEP_PIO, step_sm, n - 1);   // the PIO program sends n pulses
}

// How many STEP rising edges were sent so far in the current move (accurate to +/-1).
// Call this only while the state machine is disabled.
static uint32_t stepper_pulses_done(uint32_t n)
{
    if (pio_interrupt_get(STEP_PIO, 0))
        return n;                                          // the move had already finished
    if (!pio_sm_is_tx_fifo_empty(STEP_PIO, step_sm))
        return 0;                                          // the count was never picked up

    // Read the loop counter (scratch register X) by injecting two instructions.
    pio_sm_exec_wait_blocking(STEP_PIO, step_sm, pio_encode_in(pio_x, 32));
    pio_sm_exec_wait_blocking(STEP_PIO, step_sm, pio_encode_push(false, false));
    uint32_t x = pio_sm_get_blocking(STEP_PIO, step_sm);

    if (x >= n)
        return n;
    return n - x;      // x started at n - 1 and drops by one per pulse
}

// Stop pulsing right now (no deceleration) and add the steps actually taken to the position.
static void stepper_halt(void)
{
    pio_sm_set_enabled(STEP_PIO, step_sm, false);

    if (ctl.state == STATE_MOVING) {
        uint32_t n = (uint32_t)abs(ctl.move_steps);
        int32_t done = (int32_t)stepper_pulses_done(n);
        if (ctl.move_steps < 0) done = -done;
        ctl.position16 += done * (16 / ctl.microstep);
    }

    // Put the state machine back at the start of its program, STEP low, FIFO empty.
    pio_sm_clear_fifos(STEP_PIO, step_sm);
    pio_sm_restart(STEP_PIO, step_sm);
    pio_sm_exec_wait_blocking(STEP_PIO, step_sm, pio_encode_jmp(step_offset));
    pio_sm_exec_wait_blocking(STEP_PIO, step_sm, pio_encode_set(pio_pins, 0));
    pio_interrupt_clear(STEP_PIO, 0);
    pio_sm_set_enabled(STEP_PIO, step_sm, true);
}

// ---- Moves ------------------------------------------------------------------

static void begin_move(int32_t steps, uint16_t rate)
{
    ctl.move_steps = steps;
    ctl.state = STATE_MOVING;
    driver_enable(true);              // the driver stays on afterwards to hold position
    stepper_start(steps, rate);
    send_status();
}

static void finish_move(void)         // called when the PIO reports the last pulse is done
{
    pio_interrupt_clear(STEP_PIO, 0);
    ctl.position16 += ctl.move_steps * (16 / ctl.microstep);
    ctl.state = STATE_IDLE;
    send_status();
}

// ---- Command handlers -------------------------------------------------------

static void on_estop(void)
{
    stepper_halt();                   // uses ctl.state, so call it before changing the state
    driver_enable(false);
    ctl.state = STATE_FAULT;
    send_status();
}

static void on_sync(void)
{
    if (ctl.state == STATE_ARMED)
        begin_move(ctl.pending_steps, ctl.pending_rate);
}

static void on_stop(void)
{
    if (ctl.state == STATE_MOVING || ctl.state == STATE_ARMED) {
        stepper_halt();
        ctl.state = STATE_IDLE;
    }
    send_status();
}

static void on_move(const struct can2040_msg *m)
{
    if (m->dlc < MOVE_DLC)
        return;
    if (ctl.state == STATE_MOVING || ctl.state == STATE_FAULT) {
        send_status();                // busy or faulted: ignore, but say what state we are in
        return;
    }

    int32_t  steps;
    uint16_t rate;
    memcpy(&steps, &m->data[0], 4);
    memcpy(&rate,  &m->data[4], 2);
    uint8_t flags = m->data[6];

    printf("node %d: MOVE steps=%ld rate=%u flags=0x%02x\n",
           NODE_ID, (long)steps, (unsigned)rate, (unsigned)flags);

    if (steps == 0 || rate == 0) {
        send_status();
        return;
    }
    if (flags & MOVE_FLAG_WAIT_SYNC) {
        ctl.pending_steps = steps;
        ctl.pending_rate  = rate;
        ctl.state = STATE_ARMED;      // the STATUS reply tells the host we are ready
        send_status();
    } else {
        begin_move(steps, rate);
    }
}

static void on_enable(const struct can2040_msg *m)
{
    if (m->dlc < 1)
        return;
    if (m->data[0]) {
        driver_enable(true);
        if (ctl.state == STATE_FAULT)
            ctl.state = STATE_IDLE;   // re-enabling clears an E-stop
    } else {
        stepper_halt();
        driver_enable(false);
        ctl.state = STATE_IDLE;
    }
    send_status();
}

static void on_config(const struct can2040_msg *m)
{
    if (m->dlc < CONFIG_DLC)
        return;
    uint16_t value;
    memcpy(&value, &m->data[1], 2);

    // Changing the microstep mode mid-move would make step counts meaningless.
    if (m->data[0] == CFG_MICROSTEP &&
        ctl.state != STATE_MOVING && ctl.state != STATE_ARMED &&
        value <= 16 && set_microstep((uint8_t)value)) {
        printf("node %d: microstep 1/%u\n", NODE_ID, (unsigned)value);
    }
    send_status();
}

// ---- Frame filter -----------------------------------------------------------

static void handle_frame(const struct can2040_msg *m)
{
    if (m->id & (CAN2040_ID_EFF | CAN2040_ID_RTR))
        return;                       // we only use plain 11-bit data frames

    uint32_t type = ID_TYPE(m->id);
    uint32_t node = ID_NODE(m->id);

    if (node != 0 && node != NODE_ID)
        return;                       // for another board

    switch (type) {
    case TYPE_ESTOP:  on_estop();     break;
    case TYPE_SYNC:   on_sync();      break;
    case TYPE_STOP:   on_stop();      break;
    case TYPE_MOVE:   on_move(m);     break;
    case TYPE_ENABLE: on_enable(m);   break;
    case TYPE_CONFIG: on_config(m);   break;
    default:          break;          // e.g. STATUS frames from other boards
    }
}

// ---- Main -------------------------------------------------------------------

int main(void)
{
    stdio_init_all();

    const uint out_pins[] = {
        PIN_DIR, PIN_EN, PIN_RESET, PIN_SLEEP, PIN_MS1, PIN_MS2, PIN_MS3
    };
    for (unsigned i = 0; i < sizeof out_pins / sizeof out_pins[0]; i++) {
        gpio_init(out_pins[i]);
        gpio_set_dir(out_pins[i], GPIO_OUT);
    }
    gpio_put(PIN_RESET, 1);           // release A4988 active-low RESET
    gpio_put(PIN_SLEEP, 1);           // keep A4988 active-low SLEEP awake
    driver_enable(false);             // start with the driver off
    set_microstep(16);

    // Note: PICO_DEFAULT_LED_PIN (GPIO25) is wired to A4988 MS1 on the Rev 1 PCB,
    // so do not toggle it as a heartbeat LED.

    stepper_init();
    can_bus_init();
    printf("node %d ready\n", NODE_ID);

    absolute_time_t next_heartbeat = make_timeout_time_ms(HEARTBEAT_MS);

    while (true) {
        struct can2040_msg m;
        while (can_bus_pop(&m))
            handle_frame(&m);

        if (ctl.state == STATE_MOVING && pio_interrupt_get(STEP_PIO, 0))
            finish_move();

        if (time_reached(next_heartbeat)) {
            next_heartbeat = delayed_by_ms(next_heartbeat, HEARTBEAT_MS);
            send_status();
        }
    }
}
