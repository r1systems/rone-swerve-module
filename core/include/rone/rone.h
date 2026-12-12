#ifndef RONE_RONE_H
#define RONE_RONE_H
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#define RONE_MAX_MODULES 16
#define RONE_PI 3.14159265358979323846
#define RONE_RS04_HOST_ID 253
typedef enum {
    RONE_OK = 0,
    RONE_INVALID = -1,
    RONE_NOT_READY = -2,
    RONE_TIMEOUT = -3,
    RONE_IO = -4,
    RONE_DEVICE_FAULT = -5,
    RONE_RANGE = -6
} rone_result;
typedef struct {
    double x_m, y_m, wheel_radius_m, drive_gear_ratio;
    double steering_min_rad, steering_max_rad, steering_zero_offset_rad;
    int steering_direction, drive_direction;
    uint8_t steering_node_id, drive_node_id;
    uint8_t steering_configured, drive_calibrated, experimental_extended_range;
    /* Verify the controller timeout externally before operation. */
    uint8_t drive_watchdog_configured, drive_axis; /* 0 = Motor 1, 1 = Motor 2 */
} rone_module_config;
typedef struct {
    double max_speed_mps, max_acceleration_mps2, max_yaw_rate_rad_s, max_steering_rate_rad_s;
    double command_timeout_s, feedback_timeout_s;
} rone_limits;
typedef struct {
    double steering_angle_rad, drive_position_rad, drive_velocity_rad_s;
    /* Explicitly established integer-turn coordinate shift; session only. */
    double steering_reference_offset_rad;
    double steering_received_at, drive_received_at, speed_received_at, status_received_at;
    double temperature_c, bus_voltage_v;
    uint32_t steering_faults, drive_faults;
    uint8_t steering_mode, reference_confirmed;
    uint8_t have_steering, have_drive, have_speed, have_status;
    uint16_t encoder_phase;
} rone_module_state;
typedef struct {
    double steering_angle_rad, speed_mps;
} rone_target;
typedef struct {
    uint32_t arbitration_id;
    uint8_t data[8], size, is_extended, is_remote;
    double timestamp;
} rone_can_frame;
typedef enum {
    RONE_EVENT_NONE = 0,
    RONE_RS04_FEEDBACK,
    RONE_RS04_PARAMETER,
    RONE_RS04_IDENTITY,
    RONE_RS04_FAULT,
    RONE_R1_DRIVER_TELEMETRY,
    RONE_R1_DRIVER_STATUS,
    RONE_R1_DRIVER_POSITION
} rone_event_kind;
typedef struct {
    rone_event_kind kind;
    uint8_t node_id, mode, procedure_result, trajectory_done, opcode;
    uint16_t index;
    uint32_t faults, disarm_reason;
    uint64_t serial;
    double timestamp, position, velocity, torque, temperature, voltage, current, value;
    double rpm[2];
    int32_t counts[2];
    uint8_t raw[8];
} rone_event;
/* SI/body +x forward,+y left,+z up. targets are physical bounded steering and wheel linear speed.
 * Caller owns all storage. No allocation, global mutable state, sleeping or OS services. */
const char *rone_result_string(int result);
int rone_validate_config(const rone_module_config *modules, size_t count,
                         const rone_limits *limits);
int rone_solve(const rone_module_config *modules, size_t count, const rone_module_state *states,
               const rone_target *previous, double vx, double vy, double wz, double dt,
               const rone_limits *limits, rone_target *targets);
int rone_shape_target(const rone_module_config *module, const rone_module_state *state,
                      const rone_target *previous, const rone_target *requested, double dt,
                      const rone_limits *limits, rone_target *target);
int rone_rs04_frame(uint8_t node, uint8_t command, uint16_t extra, const uint8_t *data, size_t size,
                    rone_can_frame *frame);
int rone_rs04_read(uint8_t node, uint16_t index, rone_can_frame *frame);
int rone_rs04_write_float(uint8_t node, uint16_t index, float value, rone_can_frame *frame);
int rone_rs04_write_u32(uint8_t node, uint16_t index, uint32_t value, rone_can_frame *frame);
int rone_rs04_position(uint8_t node, float angle_rad, rone_can_frame *frame);
int rone_rs04_enable(uint8_t node, rone_can_frame *frame);
int rone_rs04_disable(uint8_t node, rone_can_frame *frame);
int rone_rs04_zero(uint8_t node, rone_can_frame *frame);
int rone_rs04_save(uint8_t node, rone_can_frame *frame);
int rone_rs04_set_id(uint8_t node, uint8_t new_id, rone_can_frame *frame);
/* One controller per corner. Node n uses command base + n and three feedback IDs starting at base + 3*n. */
#define RONE_R1_DRIVER_COMMAND 0x1801E600U
#define RONE_R1_DRIVER_TELEMETRY_BASE 0x1801E001U
#define RONE_R1_DRIVER_FEEDBACK(node) (RONE_R1_DRIVER_TELEMETRY_BASE + 3U * (node))
int rone_r1_driver_speed(uint8_t node, uint8_t axis, double rpm, int enable, rone_can_frame *frame);
int rone_decode(const rone_can_frame *frame, rone_event *event);
/* Applies motor direction, offset and ratio exactly once. */
int rone_target_frames(const rone_module_config *config, const rone_target *target,
                       rone_can_frame *steering, rone_can_frame *drive);
int rone_target_frames_referenced(const rone_module_config *config, const rone_module_state *state,
                                  const rone_target *target, rone_can_frame *steering,
                                  rone_can_frame *drive);
int rone_update_state(const rone_module_config *config, rone_module_state *state,
                      const rone_event *event);
/* send must enqueue/copy the frame before returning: 0 success, nonzero error.
 * Serialized single-thread caller; feed timestamped receives through ingest. */
typedef int (*rone_send_fn)(void *user, const rone_can_frame *frame);
typedef enum { RONE_STOPPED = 0, RONE_STARTING, RONE_RUNNING, RONE_FAULTED } rone_run_state;
typedef struct {
    rone_module_config modules[RONE_MAX_MODULES];
    rone_module_state states[RONE_MAX_MODULES];
    rone_target targets[RONE_MAX_MODULES], manual_targets[RONE_MAX_MODULES];
    rone_limits limits;
    size_t count, start_module, control_module;
    rone_send_fn send;
    void *user;
    rone_run_state state;
    int fault;
    double vx, vy, wz, last_command_at, last_tick_at, last_drive_at, start_at;
    uint8_t manual_mode, start_phase, pending, retries;
    size_t pending_module;
    double pending_at;
    rone_can_frame pending_frame;
} rone_controller;
int rone_controller_init(rone_controller *controller, const rone_module_config *modules,
                         size_t count, const rone_limits *limits, rone_send_fn send, void *user);
int rone_controller_ingest(rone_controller *controller, const rone_can_frame *frame);
int rone_controller_confirm_reference(rone_controller *controller, size_t module_index,
                                      double physical_angle_rad);
int rone_controller_start(rone_controller *controller, double now);
int rone_controller_stop(rone_controller *controller);
int rone_controller_command(rone_controller *controller, double vx, double vy, double wz,
                            double now);
int rone_controller_command_module(rone_controller *controller, size_t module_index,
                                   double physical_angle_rad, double speed_mps, double now);
int rone_controller_command_targets(rone_controller *controller, const rone_target *targets,
                                    size_t count, double now);
int rone_controller_tick(rone_controller *controller, double now);
#ifdef __cplusplus
}
#endif
#endif
