#include "rone/rone.h"
#include <math.h>
#include <float.h>
#include <string.h>
#include <stdlib.h>

static double clamp(double x, double lo, double hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}
typedef char rone_requires_ieee_float[(sizeof(float) == 4 && sizeof(uint32_t) == 4 &&
                                       FLT_RADIX == 2 && FLT_MANT_DIG == 24 && FLT_MAX_EXP == 128)
                                          ? 1
                                          : -1];
static int finite_number(double x) {
    return x == x && x <= DBL_MAX && x >= -DBL_MAX;
}
static double approach(double current, double target, double step) {
    return current + clamp(target - current, -step, step);
}
static uint16_t u16le(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}
static uint16_t u16be(const uint8_t *p) {
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}
static uint32_t u32be(const uint8_t *p) {
    return ((uint32_t)u16be(p) << 16) | u16be(p + 2);
}
static uint32_t u32le(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static void put16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}
static void put32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}
static float getfloat(const uint8_t *p) {
    uint32_t v = u32le(p);
    float f;
    memcpy(&f, &v, 4);
    return f;
}
static void putfloat(uint8_t *p, float f) {
    uint32_t v;
    memcpy(&v, &f, 4);
    put32(p, v);
}
static int good_bounds(const rone_module_config *m) {
    return finite_number(m->x_m) && finite_number(m->y_m) && finite_number(m->steering_min_rad) &&
           finite_number(m->steering_max_rad) && m->steering_min_rad < m->steering_max_rad &&
           m->steering_min_rad >= -1.25 * RONE_PI - 1e-9 &&
           m->steering_max_rad <= 1.25 * RONE_PI + 1e-9;
}
static int good_limits(const rone_limits *l) {
    return l && finite_number(l->max_speed_mps) && l->max_speed_mps > 0 &&
           finite_number(l->max_acceleration_mps2) && l->max_acceleration_mps2 > 0 &&
           finite_number(l->max_yaw_rate_rad_s) && l->max_yaw_rate_rad_s > 0 &&
           finite_number(l->max_steering_rate_rad_s) && l->max_steering_rate_rad_s > 0 &&
           finite_number(l->command_timeout_s) && l->command_timeout_s > 0 &&
           finite_number(l->feedback_timeout_s) && l->feedback_timeout_s > 0;
}
const char *rone_result_string(int result) {
    switch (result) {
    case RONE_OK:
        return "ok";
    case RONE_INVALID:
        return "invalid argument";
    case RONE_NOT_READY:
        return "configuration, reference or feedback missing";
    case RONE_TIMEOUT:
        return "command, feedback or response timeout";
    case RONE_IO:
        return "CAN transmit failed";
    case RONE_DEVICE_FAULT:
        return "motor fault or unexpected state";
    case RONE_RANGE:
        return "target outside physical steering range";
    default:
        return "unknown error";
    }
}
int rone_validate_config(const rone_module_config *m, size_t n, const rone_limits *l) {
    size_t i, j;
    if (!m || !n || n > RONE_MAX_MODULES || !good_limits(l))
        return RONE_INVALID;
    for (i = 0; i < n; ++i) {
        if (!good_bounds(&m[i]) || !finite_number(m[i].wheel_radius_m) ||
            m[i].wheel_radius_m <= 0 || !finite_number(m[i].drive_gear_ratio) ||
            m[i].drive_gear_ratio <= 0 || !finite_number(m[i].steering_zero_offset_rad) ||
            abs(m[i].steering_direction) != 1 || abs(m[i].drive_direction) != 1 ||
            m[i].steering_node_id < 1 || m[i].steering_node_id > 127 || m[i].drive_node_id > 62 || m[i].drive_axis > 1)
            return RONE_INVALID;
        if ((m[i].steering_min_rad < -RONE_PI - 1e-9 || m[i].steering_max_rad > RONE_PI + 1e-9) &&
            !m[i].experimental_extended_range)
            return RONE_INVALID;
        for (j = 0; j < i; ++j)
            if (m[i].steering_node_id == m[j].steering_node_id ||
                m[i].drive_node_id == m[j].drive_node_id ||
                (m[i].x_m == m[j].x_m && m[i].y_m == m[j].y_m))
                return RONE_INVALID;
    }
    return RONE_OK;
}
int rone_shape_target(const rone_module_config *m, const rone_module_state *s, const rone_target *p,
                      const rone_target *r, double dt, const rone_limits *l, rone_target *out) {
    double angle, alignment, wanted, speed;
    if (!m || !s || !p || !r || !out || !good_bounds(m) || !good_limits(l) || !finite_number(dt) ||
        dt < 0 || !finite_number(s->steering_angle_rad) || !finite_number(p->steering_angle_rad) ||
        !finite_number(p->speed_mps) || !finite_number(r->steering_angle_rad) ||
        !finite_number(r->speed_mps))
        return RONE_INVALID;
    if (r->steering_angle_rad < m->steering_min_rad - 1e-9 ||
        r->steering_angle_rad > m->steering_max_rad + 1e-9)
        return RONE_RANGE;
    angle = clamp(approach(clamp(p->steering_angle_rad, m->steering_min_rad, m->steering_max_rad),
                           r->steering_angle_rad, l->max_steering_rate_rad_s * dt),
                  m->steering_min_rad, m->steering_max_rad);
    alignment = fmax(0.0, cos(r->steering_angle_rad - s->steering_angle_rad));
    wanted = clamp(r->speed_mps, -l->max_speed_mps, l->max_speed_mps) * alignment;
    speed = approach(p->speed_mps, wanted, l->max_acceleration_mps2 * dt);
    /* Alignment may reduce output faster than the acceleration ramp: avoid driving sideways. */
    if (fabs(speed) > l->max_speed_mps * alignment)
        speed = copysign(l->max_speed_mps * alignment, speed);
    out->steering_angle_rad = angle;
    out->speed_mps = speed;
    return RONE_OK;
}
int rone_solve(const rone_module_config *m, size_t n, const rone_module_state *s,
               const rone_target *p, double vx, double vy, double wz, double dt,
               const rone_limits *l, rone_target *out) {
    rone_target requested[RONE_MAX_MODULES], shaped[RONE_MAX_MODULES];
    double max_speed = 0;
    size_t i;
    int reverse, k, rc;
    if (!m || !s || !p || !out || !n || n > RONE_MAX_MODULES || !good_limits(l) ||
        !finite_number(vx) || !finite_number(vy) || !finite_number(wz) || !finite_number(dt) ||
        dt < 0)
        return RONE_INVALID;
    wz = clamp(wz, -l->max_yaw_rate_rad_s, l->max_yaw_rate_rad_s);
    for (i = 0; i < n; ++i) {
        double wx, wy, speed, heading, best = DBL_MAX;
        int found = 0;
        if (!good_bounds(&m[i]) || !finite_number(s[i].steering_angle_rad) ||
            !finite_number(p[i].steering_angle_rad) || !finite_number(p[i].speed_mps))
            return RONE_INVALID;
        wx = vx - wz * m[i].y_m;
        wy = vy + wz * m[i].x_m;
        speed = hypot(wx, wy);
        if (!finite_number(speed))
            return RONE_INVALID;
        if (speed < 1e-9) {
            requested[i].steering_angle_rad =
                clamp(p[i].steering_angle_rad, m[i].steering_min_rad, m[i].steering_max_rad);
            requested[i].speed_mps = 0;
            continue;
        }
        heading = atan2(wy, wx);
        for (reverse = 0; reverse < 2; ++reverse)
            for (k = -2; k <= 2; ++k) {
                double angle = heading + reverse * RONE_PI + 2 * k * RONE_PI, score;
                if (angle < m[i].steering_min_rad - 1e-9 || angle > m[i].steering_max_rad + 1e-9)
                    continue;
                score = fabs(angle - s[i].steering_angle_rad) +
                        0.001 * fabs(angle - p[i].steering_angle_rad);
                /* Small direction hysteresis prevents sign chatter at the 90-degree tie. */
                if (fabs(p[i].speed_mps) > 1e-5 && ((p[i].speed_mps < 0) != reverse))
                    score += 0.02;
                if (score < best) {
                    best = score;
                    requested[i].steering_angle_rad =
                        clamp(angle, m[i].steering_min_rad, m[i].steering_max_rad);
                    requested[i].speed_mps = reverse ? -speed : speed;
                    found = 1;
                }
            }
        if (!found)
            return RONE_RANGE;
        if (speed > max_speed)
            max_speed = speed;
    }
    for (i = 0; i < n; ++i) {
        if (max_speed > l->max_speed_mps)
            requested[i].speed_mps *= l->max_speed_mps / max_speed;
        rc = rone_shape_target(&m[i], &s[i], &p[i], &requested[i], dt, l, &shaped[i]);
        if (rc)
            return rc;
    }
    memcpy(out, shaped, n * sizeof(*out));
    return RONE_OK;
}

int rone_rs04_frame(uint8_t node, uint8_t command, uint16_t extra, const uint8_t *data, size_t size,
                    rone_can_frame *f) {
    if (!f || node < 1 || node > 127 || command > 31 || size > 8 || (size && !data))
        return RONE_INVALID;
    memset(f, 0, sizeof(*f));
    f->arbitration_id = ((uint32_t)command << 24) | ((uint32_t)extra << 8) | node;
    f->is_extended = 1;
    f->size = 8;
    if (size)
        memcpy(f->data, data, size);
    return 0;
}
int rone_rs04_read(uint8_t node, uint16_t index, rone_can_frame *f) {
    uint8_t p[8] = {0};
    put16(p, index);
    return rone_rs04_frame(node, 17, RONE_RS04_HOST_ID, p, 8, f);
}
int rone_rs04_write_float(uint8_t node, uint16_t index, float value, rone_can_frame *f) {
    uint8_t p[8] = {0};
    if (!finite_number(value))
        return RONE_INVALID;
    put16(p, index);
    putfloat(p + 4, value);
    return rone_rs04_frame(node, 18, RONE_RS04_HOST_ID, p, 8, f);
}
int rone_rs04_write_u32(uint8_t node, uint16_t index, uint32_t value, rone_can_frame *f) {
    uint8_t p[8] = {0};
    put16(p, index);
    put32(p + 4, value);
    return rone_rs04_frame(node, 18, RONE_RS04_HOST_ID, p, 8, f);
}
int rone_rs04_position(uint8_t node, float angle, rone_can_frame *f) {
    return rone_rs04_write_float(node, 0x7016, angle, f);
}
int rone_rs04_enable(uint8_t node, rone_can_frame *f) {
    return rone_rs04_frame(node, 3, RONE_RS04_HOST_ID, 0, 0, f);
}
int rone_rs04_disable(uint8_t node, rone_can_frame *f) {
    return rone_rs04_frame(node, 4, RONE_RS04_HOST_ID, 0, 0, f);
}
int rone_rs04_zero(uint8_t node, rone_can_frame *f) {
    uint8_t p[1] = {1};
    return rone_rs04_frame(node, 6, RONE_RS04_HOST_ID, p, 1, f);
}
int rone_rs04_save(uint8_t node, rone_can_frame *f) {
    uint8_t p[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    return rone_rs04_frame(node, 22, RONE_RS04_HOST_ID, p, 8, f);
}
int rone_rs04_set_id(uint8_t node, uint8_t new_id, rone_can_frame *f) {
    if (new_id < 1 || new_id > 127)
        return RONE_INVALID;
    return rone_rs04_frame(node, 7, (uint16_t)((new_id << 8) | RONE_RS04_HOST_ID), 0, 0, f);
}
int rone_r1_driver_speed(uint8_t node, uint8_t axis, double rpm, int enable, rone_can_frame *f) {
    if (!f || node > 62 || axis > 1 || !finite_number(rpm) || fabs(rpm) > 30000)
        return RONE_INVALID;
    memset(f, 0, sizeof(*f));
    f->arbitration_id = RONE_R1_DRIVER_COMMAND + node;
    f->is_extended = 1;
    f->size = 8;
    f->data[0] = 0xc0; /* Speed mode, both axes disabled. Motor 2 precedes Motor 1. */
    f->data[3] = f->data[6] = 20;
    if (enable) {
        unsigned offset = axis ? 1 : 4;
        uint16_t value = (uint16_t)lround(rpm);
        f->data[0] |= axis ? 1 : 2;
        f->data[offset] = (uint8_t)(value >> 8);
        f->data[offset + 1] = (uint8_t)value;
    }
    return RONE_OK;
}
int rone_decode(const rone_can_frame *f, rone_event *e) {
    uint8_t cmd;
    size_t i;
    if (!f || !e || f->size > 8 || !finite_number(f->timestamp) || f->timestamp < 0 ||
        f->arbitration_id > (f->is_extended ? 0x1fffffffU : 0x7ffU))
        return RONE_INVALID;
    memset(e, 0, sizeof(*e));
    e->timestamp = f->timestamp;
    memcpy(e->raw, f->data, f->size);
    if (f->is_remote)
        return 0;
    if (f->is_extended && f->arbitration_id >= RONE_R1_DRIVER_TELEMETRY_BASE &&
        f->arbitration_id <= RONE_R1_DRIVER_FEEDBACK(62) + 2) {
        if (f->size != 8)
            return RONE_INVALID;
        uint32_t offset = f->arbitration_id - RONE_R1_DRIVER_TELEMETRY_BASE;
        e->node_id = (uint8_t)(offset / 3);
        /* CAN-S V3.03-1 sends Motor 2 first in each of the three frames. */
        switch (offset % 3) {
        case 0:
            e->kind = RONE_R1_DRIVER_TELEMETRY;
            e->temperature = f->data[1];
            e->rpm[0] = (int16_t)u16be(f->data + 4);
            e->rpm[1] = (int16_t)u16be(f->data + 2);
            e->voltage = u16be(f->data + 6) * 0.1;
            break;
        case 1:
            e->kind = RONE_R1_DRIVER_STATUS;
            e->counts[0] = u16be(f->data + 2);
            e->counts[1] = u16be(f->data);
            e->faults = u32be(f->data + 4);
            if (e->counts[0] > 4095 || e->counts[1] > 4095)
                return RONE_INVALID;
            break;
        case 2:
            e->kind = RONE_R1_DRIVER_POSITION;
            e->counts[0] = (int32_t)u32be(f->data + 4);
            e->counts[1] = (int32_t)u32be(f->data);
            break;
        }
        return RONE_OK;
    }
    if (f->is_extended || f->arbitration_id == 0xfe) {
        cmd = (uint8_t)((f->arbitration_id >> 24) & 31);
        e->node_id = (uint8_t)(f->arbitration_id >> 8);
        if (cmd == 0 && (f->arbitration_id & 255) == 254 && f->size == 8) {
            e->kind = RONE_RS04_IDENTITY;
            for (i = 0; i < 8; ++i)
                e->serial = (e->serial << 8) | f->data[i];
            return 0;
        }
        if ((f->arbitration_id & 255) != RONE_RS04_HOST_ID)
            return 0;
        if ((cmd == 2 || cmd == 24) && f->size == 8) {
            e->kind = RONE_RS04_FEEDBACK;
            e->mode = (uint8_t)((f->arbitration_id >> 22) & 3);
            e->faults = (f->arbitration_id >> 16) & 63;
            e->position = -4 * RONE_PI + u16be(f->data) * (8 * RONE_PI / 65535.0);
            e->velocity = -15 + u16be(f->data + 2) * (30.0 / 65535);
            e->torque = -120 + u16be(f->data + 4) * (240.0 / 65535);
            e->temperature = u16be(f->data + 6) * 0.1;
        } else if (cmd == 17 && f->size == 8) {
            e->kind = RONE_RS04_PARAMETER;
            e->index = u16le(f->data);
            e->value = getfloat(f->data + 4);
        } else if (cmd == 21 && f->size == 8) {
            e->kind = RONE_RS04_FAULT;
            e->faults = u32le(f->data);
            e->disarm_reason = u32le(f->data + 4);
        }
    }
    return 0;
}
int rone_target_frames(const rone_module_config *c, const rone_target *t, rone_can_frame *steer,
                       rone_can_frame *drive) {
    int rc;
    if (!c || !t || !steer || !drive || !good_bounds(c) || !finite_number(c->wheel_radius_m) ||
        c->wheel_radius_m <= 0 || !finite_number(c->drive_gear_ratio) || c->drive_gear_ratio <= 0 ||
        !finite_number(c->steering_zero_offset_rad) ||
        (c->steering_direction != 1 && c->steering_direction != -1) ||
        (c->drive_direction != 1 && c->drive_direction != -1) ||
        !finite_number(t->steering_angle_rad) || !finite_number(t->speed_mps))
        return RONE_INVALID;
    if (t->steering_angle_rad < c->steering_min_rad - 1e-9 ||
        t->steering_angle_rad > c->steering_max_rad + 1e-9)
        return RONE_RANGE;
    rc = rone_rs04_position(
        c->steering_node_id,
        (float)(t->steering_angle_rad * c->steering_direction + c->steering_zero_offset_rad),
        steer);
    if (rc)
        return rc;
    double rpm = 60 * t->speed_mps * c->drive_gear_ratio * c->drive_direction /
                 (2 * RONE_PI * c->wheel_radius_m);
    return rone_r1_driver_speed(c->drive_node_id, c->drive_axis, rpm, 1, drive);
}
int rone_target_frames_referenced(const rone_module_config *c, const rone_module_state *s,
                                  const rone_target *t, rone_can_frame *steer,
                                  rone_can_frame *drive) {
    rone_module_config referenced;
    if (!c || !s || !finite_number(s->steering_reference_offset_rad))
        return RONE_INVALID;
    referenced = *c;
    referenced.steering_zero_offset_rad -= s->steering_reference_offset_rad * c->steering_direction;
    return rone_target_frames(&referenced, t, steer, drive);
}
static void clear_reference(rone_module_state *state) {
    state->steering_angle_rad -= state->steering_reference_offset_rad;
    state->steering_reference_offset_rad = 0;
    state->reference_confirmed = 0;
}
int rone_update_state(const rone_module_config *c, rone_module_state *s, const rone_event *e) {
    if (!c || !s || !e || !finite_number(e->timestamp) || e->timestamp < 0 ||
        !finite_number(c->steering_zero_offset_rad) ||
        (c->steering_direction != 1 && c->steering_direction != -1) ||
        (c->drive_direction != 1 && c->drive_direction != -1) ||
        !finite_number(c->drive_gear_ratio) || c->drive_gear_ratio <= 0)
        return RONE_INVALID;
    if (e->node_id == c->steering_node_id) {
        if (e->kind == RONE_RS04_FEEDBACK) {
            if (!finite_number(e->position) || !finite_number(e->temperature))
                return RONE_INVALID;
            if (s->have_steering && e->timestamp < s->steering_received_at)
                return 0;
            s->steering_angle_rad =
                (e->position - c->steering_zero_offset_rad) * c->steering_direction +
                s->steering_reference_offset_rad;
            s->temperature_c = e->temperature;
            s->steering_faults = e->faults;
            s->steering_mode = e->mode;
            s->steering_received_at = e->timestamp;
            s->have_steering = 1;
        } else if (e->kind == RONE_RS04_FAULT) {
            s->steering_faults = e->faults;
            if (e->faults)
                clear_reference(s);
        }
    }
    if (e->node_id != c->drive_node_id || e->kind < RONE_R1_DRIVER_TELEMETRY)
        return RONE_OK;
    if (c->drive_axis > 1)
        return RONE_INVALID;
    double scale = 2 * RONE_PI * c->drive_direction / c->drive_gear_ratio;
    if (e->kind == RONE_R1_DRIVER_POSITION && (!s->have_drive || e->timestamp >= s->drive_received_at)) {
        s->drive_position_rad = e->counts[c->drive_axis] * scale / 4096.0;
        s->drive_received_at = e->timestamp;
        s->have_drive = 1;
    } else if (e->kind == RONE_R1_DRIVER_STATUS && (!s->have_status || e->timestamp >= s->status_received_at)) {
        s->encoder_phase = (uint16_t)e->counts[c->drive_axis];
        s->drive_faults = e->faults;
        s->status_received_at = e->timestamp;
        s->have_status = 1;
    } else if (e->kind == RONE_R1_DRIVER_TELEMETRY && (!s->have_speed || e->timestamp >= s->speed_received_at)) {
        if (!finite_number(e->rpm[c->drive_axis]))
            return RONE_INVALID;
        s->drive_velocity_rad_s = e->rpm[c->drive_axis] * scale / 60.0;
        s->bus_voltage_v = e->voltage;
        s->speed_received_at = e->timestamp;
        s->have_speed = 1;
    }
    return 0;
}
static int tx(rone_controller *c, rone_can_frame *f) {
    return c->send(c->user, f) ? RONE_IO : 0;
}
int rone_controller_init(rone_controller *c, const rone_module_config *m, size_t n,
                         const rone_limits *l, rone_send_fn send, void *user) {
    int rc;
    if (!c || !send)
        return RONE_INVALID;
    rc = rone_validate_config(m, n, l);
    if (rc)
        return rc;
    memset(c, 0, sizeof(*c));
    memcpy(c->modules, m, n * sizeof(*m));
    c->count = n;
    c->limits = *l;
    c->send = send;
    c->user = user;
    return 0;
}
int rone_controller_stop(rone_controller *c) {
    size_t i;
    rone_can_frame f;
    int rc = 0;
    if (!c || !c->send)
        return RONE_INVALID;
    c->state = RONE_STOPPED;
    c->pending = 0;
    c->vx = c->vy = c->wz = 0;
    c->manual_mode = 0;
    for (i = 0; i < c->count; ++i) {
        c->targets[i].speed_mps = 0;
        rone_r1_driver_speed(c->modules[i].drive_node_id, 0, 0, 0, &f);
        for (int repeat = 0; repeat < 3; ++repeat)
            if (tx(c, &f))
                rc = RONE_IO;
        rone_rs04_disable(c->modules[i].steering_node_id, &f);
        if (tx(c, &f))
            rc = RONE_IO;
    }
    return rc;
}
static int fail(rone_controller *c, int rc) {
    rone_controller_stop(c);
    c->fault = rc;
    c->state = RONE_FAULTED;
    return rc;
}
static int fresh(double now, double timestamp, double limit) {
    return now >= timestamp && now - timestamp <= limit;
}
int rone_controller_confirm_reference(rone_controller *c, size_t i, double angle) {
    double unreferenced, shift, physical;
    if (!c || i >= c->count || c->state == RONE_RUNNING || c->state == RONE_STARTING ||
        !finite_number(angle))
        return RONE_INVALID;
    if (!c->states[i].have_steering)
        return RONE_NOT_READY;
    if (angle < c->modules[i].steering_min_rad || angle > c->modules[i].steering_max_rad)
        return RONE_RANGE;
    unreferenced = c->states[i].steering_angle_rad - c->states[i].steering_reference_offset_rad;
    shift = round((angle - unreferenced) / (2 * RONE_PI)) * (2 * RONE_PI);
    physical = unreferenced + shift;
    /* The caller explicitly establishes the turn. Verify phase without modifying the measured
       fractional angle or persisting an inferred reference. */
    if (fabs(physical - angle) > 0.02)
        return RONE_NOT_READY;
    if (physical < c->modules[i].steering_min_rad - 0.001 ||
        physical > c->modules[i].steering_max_rad + 0.001)
        return RONE_RANGE;
    c->states[i].steering_reference_offset_rad = shift;
    c->states[i].steering_angle_rad = physical;
    c->states[i].reference_confirmed = 1;
    return 0;
}
int rone_controller_start(rone_controller *c, double now) {
    size_t i;
    if (!c || !finite_number(now) || now < 0)
        return RONE_INVALID;
    if (c->state == RONE_RUNNING || c->state == RONE_STARTING)
        return RONE_NOT_READY;
    for (i = 0; i < c->count; ++i) {
        rone_module_state *s = &c->states[i];
        rone_module_config *m = &c->modules[i];
        if (!m->steering_configured || !m->drive_calibrated || !m->drive_watchdog_configured ||
            !s->have_steering || !s->have_drive || !s->have_speed || !s->have_status ||
            !fresh(now, s->steering_received_at, c->limits.feedback_timeout_s) ||
            !fresh(now, s->speed_received_at, c->limits.feedback_timeout_s) ||
            !fresh(now, s->status_received_at, c->limits.feedback_timeout_s) ||
            !fresh(now, s->drive_received_at, c->limits.feedback_timeout_s) ||
            s->steering_faults || s->drive_faults)
            return RONE_NOT_READY;
        if (s->steering_angle_rad < m->steering_min_rad - 0.001 ||
            s->steering_angle_rad > m->steering_max_rad + 0.001)
            return RONE_RANGE;
        if ((m->experimental_extended_range || fabs(s->steering_angle_rad) >= RONE_PI - 0.01) &&
            !s->reference_confirmed)
            return RONE_NOT_READY;
        c->targets[i].steering_angle_rad =
            clamp(s->steering_angle_rad, m->steering_min_rad, m->steering_max_rad);
        c->targets[i].speed_mps = 0;
        c->manual_targets[i] = c->targets[i];
    }
    c->state = RONE_STARTING;
    c->fault = 0;
    c->start_module = 0;
    c->start_phase = 0;
    c->pending = 0;
    c->retries = 0;
    c->last_tick_at = now;
    c->start_at = now;
    c->last_command_at = now;
    c->vx = c->vy = c->wz = 0;
    c->manual_mode = 0;
    return 0;
}
int rone_controller_command(rone_controller *c, double vx, double vy, double wz, double now) {
    if (!c || c->state != RONE_RUNNING || !finite_number(vx) || !finite_number(vy) ||
        !finite_number(wz) || !finite_number(now) || now < c->last_command_at)
        return RONE_INVALID;
    c->vx = vx;
    c->vy = vy;
    c->wz = wz;
    c->last_command_at = now;
    c->manual_mode = 0;
    return 0;
}
int rone_controller_command_module(rone_controller *c, size_t index, double angle, double speed,
                                   double now) {
    size_t i;
    if (!c || index >= c->count || c->state != RONE_RUNNING || !finite_number(angle) ||
        !finite_number(speed) || !finite_number(now) || now < c->last_command_at)
        return RONE_INVALID;
    if (angle < c->modules[index].steering_min_rad || angle > c->modules[index].steering_max_rad)
        return RONE_RANGE;
    for (i = 0; i < c->count; ++i) {
        c->manual_targets[i] = c->targets[i];
        c->manual_targets[i].speed_mps = 0;
    }
    c->manual_targets[index].steering_angle_rad = angle;
    c->manual_targets[index].speed_mps = speed;
    c->manual_mode = 1;
    c->last_command_at = now;
    return 0;
}
int rone_controller_command_targets(rone_controller *c, const rone_target *targets, size_t count,
                                    double now) {
    size_t i;
    if (!c || !targets || count != c->count || c->state != RONE_RUNNING || !finite_number(now) ||
        now < c->last_command_at)
        return RONE_INVALID;
    for (i = 0; i < count; ++i) {
        if (!finite_number(targets[i].steering_angle_rad) || !finite_number(targets[i].speed_mps))
            return RONE_INVALID;
        if (targets[i].steering_angle_rad < c->modules[i].steering_min_rad ||
            targets[i].steering_angle_rad > c->modules[i].steering_max_rad)
            return RONE_RANGE;
    }
    memcpy(c->manual_targets, targets, count * sizeof(*targets));
    c->manual_mode = 1;
    c->last_command_at = now;
    return 0;
}
int rone_controller_ingest(rone_controller *c, const rone_can_frame *f) {
    rone_event e;
    size_t i;
    int rc;
    if (!c)
        return RONE_INVALID;
    rc = rone_decode(f, &e);
    if (rc) {
        if (f && f->is_extended && (c->state == RONE_RUNNING || c->state == RONE_STARTING)) {
            for (i = 0; i < c->count; ++i)
                if (f->arbitration_id - RONE_R1_DRIVER_FEEDBACK(c->modules[i].drive_node_id) < 3U)
                    return fail(c, rc);
        }
        return rc;
    }
    if (!e.kind)
        return 0;
    for (i = 0; i < c->count; ++i) {
        int rs = e.node_id == c->modules[i].steering_node_id &&
                 (e.kind == RONE_RS04_FEEDBACK || e.kind == RONE_RS04_FAULT);
        int drive = e.node_id == c->modules[i].drive_node_id && e.kind == RONE_R1_DRIVER_STATUS;
        rone_update_state(&c->modules[i], &c->states[i], &e);
        if (c->state == RONE_RUNNING || c->state == RONE_STARTING) {
            int expect_run =
                c->state == RONE_RUNNING || (c->state == RONE_STARTING && i < c->start_module);
            if ((rs && (c->states[i].steering_faults || (e.kind == RONE_RS04_FAULT && e.faults) ||
                        (expect_run && c->states[i].steering_mode != 2))) ||
                (drive && c->states[i].drive_faults)) {
                if (drive)
                    c->modules[i].drive_watchdog_configured = 0;
                clear_reference(&c->states[i]);
                return fail(c, RONE_DEVICE_FAULT);
            }
            if (rs && e.kind == RONE_RS04_FEEDBACK &&
                (c->states[i].steering_angle_rad < c->modules[i].steering_min_rad - 0.001 ||
                 c->states[i].steering_angle_rad > c->modules[i].steering_max_rad + 0.001)) {
                clear_reference(&c->states[i]);
                return fail(c, RONE_RANGE);
            }
        }
    }
    if (c->pending && e.node_id == c->modules[c->pending_module].steering_node_id &&
        e.timestamp >= c->pending_at) {
        int matched = 0;
        if (c->state == RONE_STARTING && c->start_phase == 2) {
            if (e.kind == RONE_RS04_PARAMETER && e.index == 0x7005) {
                if (e.raw[4] != 5)
                    return fail(c, RONE_DEVICE_FAULT);
                matched = 1;
            }
        } else if (e.kind == RONE_RS04_FEEDBACK) {
            if (e.faults)
                return fail(c, RONE_DEVICE_FAULT);
            if (c->state != RONE_STARTING ||
                (c->start_phase == 0 ? e.mode == 0 : (c->start_phase == 4 ? e.mode == 2 : 1)))
                matched = 1;
        }
        if (matched) {
            c->pending = 0;
            c->retries = 0;
            if (c->state == RONE_STARTING) {
                ++c->start_phase;
                if (c->start_phase == 5) {
                    c->start_phase = 0;
                    ++c->start_module;
                }
            } else if (c->state == RONE_RUNNING)
                c->control_module = (c->control_module + 1) % c->count;
        }
    }
    return 0;
}
static int pending_tx(rone_controller *c, size_t i, rone_can_frame *f, double now) {
    c->pending = 1;
    c->pending_module = i;
    c->pending_at = now;
    c->pending_frame = *f;
    c->retries = 0;
    return tx(c, f);
}
int rone_controller_tick(rone_controller *c, double now) {
    size_t i;
    rone_can_frame f, d;
    int rc;
    double dt;
    if (!c)
        return RONE_INVALID;
    if (!finite_number(now) || now < c->last_tick_at) {
        if (c->state == RONE_RUNNING || c->state == RONE_STARTING)
            return fail(c, RONE_INVALID);
        return RONE_INVALID;
    }
    dt = now - c->last_tick_at;
    c->last_tick_at = now;
    if (c->state == RONE_STOPPED) {
        if (now - c->last_drive_at >= 0.1) {
            for (i = 0; i < c->count; ++i) {
                rone_rs04_disable(c->modules[i].steering_node_id, &f);
                if (tx(c, &f))
                    return RONE_IO;
                rone_r1_driver_speed(c->modules[i].drive_node_id, 0, 0, 0, &f);
                if (tx(c, &f))
                    return RONE_IO;
            }
            c->last_drive_at = now;
        }
        return 0;
    }
    if (c->state == RONE_FAULTED)
        return c->fault;
    if (c->pending && now - c->pending_at >= 0.15) {
        if (c->retries >= 2)
            return fail(c, RONE_TIMEOUT);
        ++c->retries;
        c->pending_at = now;
        if (tx(c, &c->pending_frame))
            return fail(c, RONE_IO);
    }
    if (c->state == RONE_STARTING) {
        if (now - c->start_at > c->count * 4.0 + 2.0)
            return fail(c, RONE_TIMEOUT);
        if (c->start_module < c->count) {
            if (c->pending)
                return 0;
            i = c->start_module;
            switch (c->start_phase) {
            case 0:
                rone_rs04_disable(c->modules[i].steering_node_id, &f);
                break;
            case 1:
                rone_rs04_write_u32(c->modules[i].steering_node_id, 0x7005, 5, &f);
                break;
            case 2:
                rone_rs04_read(c->modules[i].steering_node_id, 0x7005, &f);
                break;
            case 3:
                rone_rs04_position(c->modules[i].steering_node_id,
                                   (float)((c->states[i].steering_angle_rad -
                                            c->states[i].steering_reference_offset_rad) *
                                               c->modules[i].steering_direction +
                                           c->modules[i].steering_zero_offset_rad),
                                   &f);
                break;
            default:
                rone_rs04_enable(c->modules[i].steering_node_id, &f);
                break;
            }
            if (pending_tx(c, i, &f, now))
                return fail(c, RONE_IO);
            return 0;
        }
        if (c->start_phase == 0) {
            for (i = 0; i < c->count; ++i) {
                rone_r1_driver_speed(c->modules[i].drive_node_id, c->modules[i].drive_axis, 0, 1, &f);
                if (tx(c, &f))
                    return fail(c, RONE_IO);
            }
            c->start_phase = 1;
            c->pending_at = now;
            return 0;
        }
        for (i = 0; i < c->count; ++i) {
            if (c->states[i].steering_faults || c->states[i].drive_faults)
                return fail(c, RONE_DEVICE_FAULT);
            if (c->states[i].drive_received_at < c->pending_at ||
                c->states[i].speed_received_at < c->pending_at ||
                c->states[i].status_received_at < c->pending_at) {
                if (now - c->pending_at > 2)
                    return fail(c, RONE_TIMEOUT);
                return 0;
            }
        }
        c->state = RONE_RUNNING;
        c->last_command_at = now;
        c->last_drive_at = now - 0.02;
        c->control_module = 0;
        return 0;
    }
    if (now - c->last_command_at > c->limits.command_timeout_s)
        return fail(c, RONE_TIMEOUT);
    for (i = 0; i < c->count; ++i) {
        rone_module_state *s = &c->states[i];
        if (!fresh(now, s->steering_received_at, c->limits.feedback_timeout_s) ||
            !fresh(now, s->speed_received_at, c->limits.feedback_timeout_s) ||
            !fresh(now, s->status_received_at, c->limits.feedback_timeout_s) ||
            !fresh(now, s->drive_received_at, c->limits.feedback_timeout_s))
            return fail(c, RONE_TIMEOUT);
    }
    if (c->manual_mode) {
        for (i = 0; i < c->count; ++i) {
            rone_target shaped;
            rc = rone_shape_target(&c->modules[i], &c->states[i], &c->targets[i],
                                   &c->manual_targets[i], dt, &c->limits, &shaped);
            if (rc)
                return fail(c, rc);
            c->targets[i] = shaped;
        }
    } else {
        rc = rone_solve(c->modules, c->count, c->states, c->targets, c->vx, c->vy, c->wz, dt,
                        &c->limits, c->targets);
        if (rc)
            return fail(c, rc);
    }
    if (!c->pending) {
        i = c->control_module;
        rc = rone_target_frames_referenced(&c->modules[i], &c->states[i], &c->targets[i], &f, &d);
        if (rc)
            return fail(c, rc);
        if (pending_tx(c, i, &f, now))
            return fail(c, RONE_IO);
    }
    if (now - c->last_drive_at >= 0.02) {
        for (i = 0; i < c->count; ++i) {
            rc = rone_target_frames_referenced(&c->modules[i], &c->states[i], &c->targets[i], &f,
                                               &d);
            if (rc)
                return fail(c, rc);
            if (tx(c, &d))
                return fail(c, RONE_IO);
        }
        c->last_drive_at = now;
    }
    return 0;
}
