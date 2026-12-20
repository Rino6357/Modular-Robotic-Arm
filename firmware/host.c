// host.c -- USB-serial to CAN bus host controller for the 6-DOF modular arm.
//
// Flash onto a spare joint PCB or Pico + CAN transceiver to command nodes 1..6
// over USB serial using the shared protocol in can_protocol.h.
//
// Serial commands (newline-terminated):
//   enable <node> <0|1>
//   move <node> <steps> <rate>
//   arm <node> <steps> <rate>       (stages a MOVE with MOVE_FLAG_WAIT_SYNC)
//   sync                            (broadcasts TYPE_SYNC to start all ARMED joints)
//   stop <node>
//   estop                           (broadcasts TYPE_ESTOP to all joints)
//   microstep <node> <1|2|4|8|16>
//   status                          (print latest telemetry for nodes 1..6)
//   help

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "pico/stdlib.h"
#include "can_protocol.h"
#include "can_bus.h"

#define MAX_NODES 6

struct node_telemetry {
    bool     seen;
    int32_t  position16;
    uint8_t  state;
    uint8_t  flags;
    uint32_t last_ms;
};

static struct node_telemetry telemetry[MAX_NODES + 1];

static const char *state_name(uint8_t state)
{
    switch (state) {
    case STATE_IDLE:   return "IDLE";
    case STATE_MOVING: return "MOVING";
    case STATE_FAULT:  return "FAULT";
    case STATE_ARMED:  return "ARMED";
    default:           return "UNKNOWN";
    }
}

static void send_simple(uint32_t type, uint32_t node)
{
    struct can2040_msg m = {0};
    m.id  = MAKE_ID(type, node);
    m.dlc = 0;
    if (!can_bus_send(&m)) {
        printf("err: CAN TX queue full\n");
    }
}

static void send_enable(uint32_t node, uint8_t on)
{
    struct can2040_msg m = {0};
    m.id      = MAKE_ID(TYPE_ENABLE, node);
    m.dlc     = 1;
    m.data[0] = on ? 1u : 0u;
    if (!can_bus_send(&m)) {
        printf("err: CAN TX queue full\n");
    }
}

static void send_move(uint32_t node, int32_t steps, uint16_t rate, uint8_t flags)
{
    struct can2040_msg m = {0};
    m.id  = MAKE_ID(TYPE_MOVE, node);
    m.dlc = MOVE_DLC;
    memcpy(&m.data[0], &steps, 4);
    memcpy(&m.data[4], &rate, 2);
    m.data[6] = flags;
    if (!can_bus_send(&m)) {
        printf("err: CAN TX queue full\n");
    }
}

static void send_microstep(uint32_t node, uint16_t divisor)
{
    struct can2040_msg m = {0};
    m.id      = MAKE_ID(TYPE_CONFIG, node);
    m.dlc     = CONFIG_DLC;
    m.data[0] = CFG_MICROSTEP;
    memcpy(&m.data[1], &divisor, 2);
    if (!can_bus_send(&m)) {
        printf("err: CAN TX queue full\n");
    }
}

static void handle_rx(const struct can2040_msg *m)
{
    if (m->id & (CAN2040_ID_EFF | CAN2040_ID_RTR)) {
        return;
    }

    uint32_t type = ID_TYPE(m->id);
    uint32_t node = ID_NODE(m->id);
    if (type != TYPE_STATUS || node < 1 || node > MAX_NODES || m->dlc < STATUS_DLC) {
        return;
    }

    int32_t pos16 = 0;
    memcpy(&pos16, &m->data[0], 4);
    telemetry[node].seen       = true;
    telemetry[node].position16 = pos16;
    telemetry[node].state      = m->data[4];
    telemetry[node].flags      = m->data[5];
    telemetry[node].last_ms    = to_ms_since_boot(get_absolute_time());
}

static void print_status(void)
{
    uint32_t now = to_ms_since_boot(get_absolute_time());
    for (unsigned n = 1; n <= MAX_NODES; n++) {
        if (!telemetry[n].seen) {
            printf("node %u: offline\n", n);
            continue;
        }
        printf("node %u: state=%-6s en=%u pos16=%ld age=%lums\n",
               n,
               state_name(telemetry[n].state),
               (unsigned)(telemetry[n].flags & STATUS_FLAG_ENABLED),
               (long)telemetry[n].position16,
               (unsigned long)(now - telemetry[n].last_ms));
    }
}

static void print_help(void)
{
    printf("Commands:\n"
           "  enable <node 1..6> <0|1>\n"
           "  move <node 1..6> <steps> <rate>\n"
           "  arm <node 1..6> <steps> <rate>\n"
           "  sync\n"
           "  stop <node 1..6>\n"
           "  estop\n"
           "  microstep <node 1..6> <1|2|4|8|16>\n"
           "  status\n");
}

static void handle_line(const char *line)
{
    unsigned node = 0, val = 0, rate = 0;
    long steps = 0;

    if (strcmp(line, "estop") == 0) {
        send_simple(TYPE_ESTOP, 0);
        printf("sent ESTOP\n");
    } else if (strcmp(line, "sync") == 0) {
        send_simple(TYPE_SYNC, 0);
        printf("sent SYNC\n");
    } else if (strcmp(line, "status") == 0) {
        print_status();
    } else if (strcmp(line, "help") == 0) {
        print_help();
    } else if (sscanf(line, "stop %u", &node) == 1 && node <= MAX_NODES) {
        send_simple(TYPE_STOP, node);
        printf("sent STOP -> node %u\n", node);
    } else if (sscanf(line, "enable %u %u", &node, &val) == 2 && node >= 1 && node <= MAX_NODES) {
        send_enable(node, (uint8_t)(val != 0));
        printf("sent ENABLE(%u) -> node %u\n", val != 0, node);
    } else if (sscanf(line, "move %u %ld %u", &node, &steps, &rate) == 3 && node >= 1 && node <= MAX_NODES) {
        send_move(node, (int32_t)steps, (uint16_t)rate, 0);
        printf("sent MOVE(%ld @ %u) -> node %u\n", steps, rate, node);
    } else if (sscanf(line, "arm %u %ld %u", &node, &steps, &rate) == 3 && node >= 1 && node <= MAX_NODES) {
        send_move(node, (int32_t)steps, (uint16_t)rate, MOVE_FLAG_WAIT_SYNC);
        printf("sent ARM(%ld @ %u) -> node %u\n", steps, rate, node);
    } else if (sscanf(line, "microstep %u %u", &node, &val) == 2 && node >= 1 && node <= MAX_NODES) {
        send_microstep(node, (uint16_t)val);
        printf("sent CONFIG(microstep=1/%u) -> node %u\n", val, node);
    } else if (line[0] != '\0') {
        printf("unknown command: '%s' (type 'help')\n", line);
    }
}

int main(void)
{
    stdio_init_all();
    can_bus_init();

    printf("robot-arm CAN host ready (type 'help')\n");

    char line[96];
    size_t len = 0;

    while (true) {
        struct can2040_msg m;
        while (can_bus_pop(&m)) {
            handle_rx(&m);
        }

        int ch = getchar_timeout_us(0);
        if (ch != PICO_ERROR_TIMEOUT) {
            if (ch == '\r' || ch == '\n') {
                line[len] = '\0';
                handle_line(line);
                len = 0;
            } else if (len + 1 < sizeof line) {
                line[len++] = (char)ch;
            }
        }
    }
}
