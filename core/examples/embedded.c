#include "rone/rone.h"
#include <string.h>
/* Replace this queue-copy callback with your MCU CAN TX queue. Return immediately.
 * Feed interrupt RX frames (including a monotonic receipt timestamp) to ingest
 * from the SAME foreground task that calls tick. Do not call from two threads.
 * Provision and verify motor current limits, encoder calibration and watchdogs
 * before setting configuration flags. This example deliberately cannot arm. */
static int board_can_enqueue(void *context, const rone_can_frame *frame) {
    unsigned *sent = (unsigned *)context;
    (void)frame;
    ++*sent;
    return 0;
}
int main(void) {
    rone_controller control;
    rone_module_config module;
    rone_limits limits = {1, .5, 1, 2, .25, .5};
    unsigned sent = 0;
    memset(&module, 0, sizeof(module));
    module.wheel_radius_m = .2032;
    module.drive_gear_ratio = 10;
    module.steering_min_rad = -RONE_PI;
    module.steering_max_rad = RONE_PI;
    module.steering_direction = module.drive_direction = 1;
    module.steering_node_id = 1;
    module.drive_node_id = 0;
    if (rone_controller_init(&control, &module, 1, &limits, board_can_enqueue, &sent))
        return 1;
    if (rone_controller_tick(&control, 1.0))
        return 2;
    if (sent != 2)
        return 3; /* R1 motor driver disable plus steering disable. */
    if (rone_controller_start(&control, 1.0) != RONE_NOT_READY)
        return 4;
    return 0;
}
