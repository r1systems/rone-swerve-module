#include "rone/rone.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#define CHECK(x)                                                                                   \
    do {                                                                                           \
        if (!(x)) {                                                                                \
            fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #x);                                \
            exit(1);                                                                               \
        }                                                                                          \
    } while (0)
#define NEAR(x, y, t) CHECK(fabs((x) - (y)) < (t))
static rone_limits limits(void) {
    rone_limits l = {3, 100, 4, 100, .25, .5};
    return l;
}
static rone_module_config config(int index) {
    rone_module_config m;
    memset(&m, 0, sizeof(m));
    m.x_m = index < 2 ? .5 : -.5;
    m.y_m = index % 2 ? .4 : -.4;
    m.wheel_radius_m = .2;
    m.drive_gear_ratio = 10;
    m.steering_min_rad = -RONE_PI;
    m.steering_max_rad = RONE_PI;
    m.steering_direction = 1;
    m.drive_direction = 1;
    m.steering_node_id = (uint8_t)(index + 1);
    m.drive_node_id = (uint8_t)(index + 11);
    m.steering_configured = 1;
    m.drive_calibrated = 1;
    m.drive_watchdog_configured = 1;
    return m;
}
static void solve_tests(void) {
    rone_module_config m[4];
    rone_module_state s[4];
    rone_target p[4], t[4];
    rone_limits l = limits();
    int i;
    memset(s, 0, sizeof(s));
    memset(p, 0, sizeof(p));
    for (i = 0; i < 4; ++i)
        m[i] = config(i);
    CHECK(rone_validate_config(m, 4, &l) == 0);
    CHECK(rone_solve(m, 4, s, p, 1, 0, 0, 1, &l, t) == 0);
    for (i = 0; i < 4; ++i) {
        NEAR(t[i].steering_angle_rad, 0, 1e-9);
        NEAR(t[i].speed_mps, 1, 1e-9);
    }
    for (i = 0; i < 4; ++i)
        s[i].steering_angle_rad = RONE_PI / 2;
    CHECK(rone_solve(m, 4, s, p, 0, 1, 0, 1, &l, t) == 0);
    for (i = 0; i < 4; ++i) {
        NEAR(t[i].steering_angle_rad, RONE_PI / 2, 1e-9);
        NEAR(t[i].speed_mps, 1, 1e-9);
    }
    for (i = 0; i < 4; ++i)
        s[i].steering_angle_rad = atan2(m[i].x_m, -m[i].y_m);
    CHECK(rone_solve(m, 4, s, p, 0, 0, 1, 1, &l, t) == 0);
    for (i = 0; i < 4; ++i) {
        NEAR(t[i].speed_mps * cos(t[i].steering_angle_rad), -m[i].y_m, 1e-8);
        NEAR(t[i].speed_mps * sin(t[i].steering_angle_rad), m[i].x_m, 1e-8);
    }
    s[0].steering_angle_rad = 179 * RONE_PI / 180;
    p[0].steering_angle_rad = s[0].steering_angle_rad;
    CHECK(rone_solve(m, 1, s, p, cos(-179 * RONE_PI / 180), sin(-179 * RONE_PI / 180), 0, 1, &l,
                     t) == 0);
    NEAR(t[0].steering_angle_rad, RONE_PI / 180, 1e-8);
    CHECK(t[0].speed_mps <= 0);
    m[0].steering_min_rad = -1.25 * RONE_PI;
    m[0].steering_max_rad = 1.25 * RONE_PI;
    m[0].experimental_extended_range = 1;
    s[0].steering_angle_rad = 210 * RONE_PI / 180;
    p[0].steering_angle_rad = s[0].steering_angle_rad;
    p[0].speed_mps = 0;
    CHECK(rone_solve(m, 1, s, p, cos(-150 * RONE_PI / 180), sin(-150 * RONE_PI / 180), 0, 1, &l,
                     t) == 0);
    NEAR(t[0].steering_angle_rad, 210 * RONE_PI / 180, 1e-8);
    NEAR(t[0].speed_mps, 1, 1e-8);
    m[0] = config(0);
    s[0].steering_angle_rad = 0;
    p[0].steering_angle_rad = 0;
    p[0].speed_mps = 0;
    l.max_acceleration_mps2 = 1;
    l.max_steering_rate_rad_s = 1;
    CHECK(rone_solve(m, 1, s, p, 2, 0, 0, .1, &l, t) == 0);
    NEAR(t[0].speed_mps, .1, 1e-9);
    CHECK(rone_solve(m, 1, s, p, 0, 2, 0, .1, &l, t) == 0);
    NEAR(t[0].steering_angle_rad, .1, 1e-9);
    CHECK(fabs(t[0].speed_mps) < 1e-8);
    p[0].steering_angle_rad = .7;
    CHECK(rone_solve(m, 1, s, p, 0, 0, 0, .1, &l, t) == 0);
    NEAR(t[0].steering_angle_rad, .7, 1e-9);
    t[0].speed_mps = 99;
    CHECK(rone_solve(m, 1, s, p, NAN, 0, 0, .1, &l, t) == RONE_INVALID);
    CHECK(t[0].speed_mps == 99);
    l = limits();
    l.max_speed_mps = .2;
    for (i = 0; i < 4; ++i) {
        s[i].steering_angle_rad = atan2(m[i].x_m, 1 - m[i].y_m);
        p[i].speed_mps = 0;
    }
    CHECK(rone_solve(m, 4, s, p, 1, 0, 1, 1, &l, t) == 0);
    for (i = 0; i < 4; ++i)
        CHECK(fabs(t[i].speed_mps) <= .2 + 1e-9);
    m[1].drive_node_id = m[0].drive_node_id;
    CHECK(rone_validate_config(m, 4, &l) == RONE_INVALID);
}
static float getfloat(const uint8_t *p) {
    uint32_t u =
        (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    float x;
    memcpy(&x, &u, 4);
    return x;
}
static rone_can_frame status(uint8_t node, double position, int mode, double now) {
    rone_can_frame f;
    uint16_t v = (uint16_t)floor((position + 4 * RONE_PI) * 65535 / (8 * RONE_PI) + .5);
    memset(&f, 0, sizeof(f));
    f.arbitration_id = (2U << 24) | ((uint32_t)mode << 22) | ((uint32_t)node << 8) | 253;
    f.is_extended = 1;
    f.size = 8;
    f.timestamp = now;
    f.data[0] = (uint8_t)(v >> 8);
    f.data[1] = (uint8_t)v;
    f.data[2] = 0x80;
    f.data[4] = 0x80;
    f.data[6] = 1;
    f.data[7] = 44;
    return f;
}
static rone_can_frame telemetry(uint8_t node, int rpm, double now) {
    rone_can_frame f = {0};
    f.arbitration_id = RONE_R1_DRIVER_FEEDBACK(node);
    f.is_extended = 1;
    f.size = 8;
    f.data[4] = (uint8_t)((uint16_t)rpm >> 8);
    f.data[5] = (uint8_t)rpm;
    f.timestamp = now;
    return f;
}
static void codec_tests(void) {
    rone_can_frame f, d;
    rone_event e;
    rone_module_config m = config(0);
    rone_module_state s;
    rone_target t;
    memset(&s, 0, sizeof(s));
    CHECK(rone_rs04_position(4, (float)(1.25 * RONE_PI), &f) == 0);
    CHECK(f.arbitration_id == 0x1200fd04U);
    CHECK(f.data[0] == 0x16 && f.data[1] == 0x70);
    NEAR(getfloat(f.data + 4), 1.25 * RONE_PI, 1e-6);
    f = status(4, 1.25 * RONE_PI, 2, 12.25);
    CHECK(rone_decode(&f, &e) == 0);
    CHECK(e.node_id == 4 && e.mode == 2 && e.kind == RONE_RS04_FEEDBACK);
    NEAR(e.position, 1.25 * RONE_PI, .001);
    CHECK(e.timestamp == 12.25);
    f.arbitration_id = (f.arbitration_id & ~255U) | 12;
    CHECK(rone_decode(&f, &e) == 0 && e.kind == RONE_EVENT_NONE);
    CHECK(rone_r1_driver_speed(0, 1, -120, 1, &f) == 0);
    CHECK(f.is_extended && f.arbitration_id == 0x1801e600U);
    CHECK(f.data[0] == 0xc1 && f.data[1] == 255 && f.data[2] == 136);
    f = telemetry(11, 15, 20);
    CHECK(rone_decode(&f, &e) == 0);
    m.drive_direction = -1;
    CHECK(rone_update_state(&m, &s, &e) == 0);
    NEAR(s.drive_position_rad, 0, 1e-8);
    NEAR(s.drive_velocity_rad_s, -.5 * RONE_PI / 10, 1e-8);
    CHECK(s.speed_received_at == 20);
    f = telemetry(11, 0, 19);
    CHECK(rone_decode(&f, &e) == 0);
    CHECK(rone_update_state(&m, &s, &e) == 0);
    CHECK(s.speed_received_at == 20);
    f = telemetry(11, 0, 21);
    f.arbitration_id += 2;
    f.data[6] = 0x38; /* 14336 counts = 3.5 motor turns */
    CHECK(rone_decode(&f, &e) == 0 && e.kind == RONE_R1_DRIVER_POSITION);
    CHECK(rone_update_state(&m, &s, &e) == 0);
    NEAR(s.drive_position_rad, -.7 * RONE_PI, 1e-8);
    m.steering_direction = -1;
    m.steering_zero_offset_rad = .1;
    t.steering_angle_rad = .2;
    t.speed_mps = 1;
    CHECK(rone_target_frames(&m, &t, &f, &d) == 0);
    /* Same convention as the Python SDK: motor = physical * direction + motor zero. */
    NEAR(getfloat(f.data + 4), -.1, 1e-7);
    {
        rone_event feedback;
        memset(&feedback, 0, sizeof(feedback));
        feedback.kind = RONE_RS04_FEEDBACK;
        feedback.node_id = m.steering_node_id;
        feedback.position = -.1;
        feedback.timestamp = 21;
        CHECK(rone_update_state(&m, &s, &feedback) == 0);
        NEAR(s.steering_angle_rad, .2, 1e-9);
        s.steering_reference_offset_rad = 2 * RONE_PI;
        t.steering_angle_rad = .2;
        CHECK(rone_target_frames_referenced(&m, &s, &t, &f, &d) == 0);
        NEAR(getfloat(f.data + 4), (.2 - 2 * RONE_PI) * -1 + .1, 1e-6);
        feedback.position = getfloat(f.data + 4);
        feedback.timestamp = 22;
        CHECK(rone_update_state(&m, &s, &feedback) == 0);
        NEAR(s.steering_angle_rad, .2, 1e-6);
    }
    CHECK(d.data[0] == 0xc2 && d.data[4] == 0xfe && d.data[5] == 0x23);
    CHECK(rone_r1_driver_speed(0, 0, NAN, 1, &f) == RONE_INVALID);
    CHECK(rone_r1_driver_speed(63, 0, 0, 1, &f) == RONE_INVALID);
}
typedef struct {
    rone_can_frame queue[128];
    size_t count;
    double now;
    float position;
    int mode, drop, fail_send;
    unsigned moving_frames;
} fake_bus;
static int fake_send(void *user, const rone_can_frame *frame) {
    fake_bus *b = (fake_bus *)user;
    rone_can_frame f;
    unsigned cmd;
    if (b->fail_send)
        return -1;
    if (b->drop)
        return 0;
    if (frame->arbitration_id != RONE_R1_DRIVER_COMMAND + 11) {
        cmd = (frame->arbitration_id >> 24) & 31;
        if (cmd == 4)
            b->mode = 0;
        if (cmd == 3)
            b->mode = 2;
        if (cmd == 17) {
            f = *frame;
            f.arbitration_id = (17U << 24) | (1U << 8) | 253;
            f.data[4] = 5;
            f.data[5] = f.data[6] = f.data[7] = 0;
            f.timestamp = b->now;
        } else {
            if (cmd == 18 && frame->data[0] == 0x16)
                b->position = getfloat(frame->data + 4);
            f = status(1, b->position, b->mode, b->now);
        }
    } else {
        if (frame->data[4] || frame->data[5])
            ++b->moving_frames;
        f = telemetry(11, 0, b->now);
        CHECK(b->count + 3 <= 128);
        b->queue[b->count++] = f;
        ++f.arbitration_id;
        b->queue[b->count++] = f;
        ++f.arbitration_id;
    }
    CHECK(b->count < 128);
    b->queue[b->count++] = f;
    return 0;
}
static void drain(fake_bus *bus, rone_controller *c) {
    size_t i;
    size_t count = bus->count;
    bus->count = 0;
    for (i = 0; i < count; ++i)
        rone_controller_ingest(c, &bus->queue[i]);
}
static void runtime_tests(void) {
    rone_controller c;
    rone_module_config m = config(0);
    rone_limits l = limits();
    fake_bus b;
    rone_can_frame f;
    int i;
    memset(&b, 0, sizeof(b));
    b.position = .2f;
    b.now = 1;
    CHECK(rone_controller_init(&c, &m, 1, &l, fake_send, &b) == 0);
    CHECK(b.count == 0);
    CHECK(rone_controller_start(&c, 1) == RONE_NOT_READY);
    CHECK(rone_controller_tick(&c, 1) == 0);
    drain(&b, &c);
    c.modules[0].drive_watchdog_configured = 0;
    CHECK(rone_controller_start(&c, 1) == RONE_NOT_READY);
    c.modules[0].drive_watchdog_configured = 1;
    CHECK(rone_controller_start(&c, 1) == 0);
    for (i = 0; i < 30 && c.state == RONE_STARTING; ++i) {
        b.now = 1 + .01 * i;
        CHECK(rone_controller_tick(&c, b.now) == 0);
        drain(&b, &c);
    }
    CHECK(c.state == RONE_RUNNING);
    CHECK(b.moving_frames == 0);
    CHECK(rone_controller_command(&c, 1, 0, 0, b.now) == 0);
    b.now += .02;
    CHECK(rone_controller_tick(&c, b.now) == 0);
    drain(&b, &c);
    CHECK(b.moving_frames > 0);
    b.now += .3;
    CHECK(rone_controller_tick(&c, b.now) == RONE_TIMEOUT);
    CHECK(c.state == RONE_FAULTED);
    CHECK(c.targets[0].speed_mps == 0);
    CHECK(rone_controller_stop(&c) == 0);
    b.count = 0;
    b.now += .1;
    CHECK(rone_controller_tick(&c, b.now) == 0);
    drain(&b, &c);
    CHECK(rone_controller_start(&c, b.now) == 0);
    b.drop = 1;
    for (i = 0; i < 5 && c.state != RONE_FAULTED; ++i) {
        b.now += .16;
        rone_controller_tick(&c, b.now);
    }
    CHECK(c.state == RONE_FAULTED);
    b.drop = 0;
    m.experimental_extended_range = 1;
    m.steering_min_rad = -1.25 * RONE_PI;
    m.steering_max_rad = 1.25 * RONE_PI;
    CHECK(rone_controller_init(&c, &m, 1, &l, fake_send, &b) == 0);
    b.count = 0;
    b.now += 1;
    rone_controller_tick(&c, b.now);
    drain(&b, &c);
    CHECK(rone_controller_start(&c, b.now) == RONE_NOT_READY);
    CHECK(rone_controller_confirm_reference(&c, 0, c.states[0].steering_angle_rad) == 0);
    CHECK(rone_controller_start(&c, b.now) == 0);
    rone_controller_stop(&c);
    f = telemetry(11, 0, b.now);
    ++f.arbitration_id;
    f.data[7] = 1;
    rone_controller_ingest(&c, &f);
    CHECK(rone_controller_start(&c, b.now) == RONE_NOT_READY);
}
static void boot(rone_controller *c, fake_bus *b, rone_module_config *m) {
    rone_limits l = limits();
    int i;
    memset(b, 0, sizeof(*b));
    b->position = .2f;
    b->now = 1;
    CHECK(rone_controller_init(c, m, 1, &l, fake_send, b) == 0);
    CHECK(rone_controller_tick(c, 1) == 0);
    drain(b, c);
    CHECK(rone_controller_start(c, 1) == 0);
    for (i = 0; i < 30 && c->state == RONE_STARTING; ++i) {
        b->now = 1 + .01 * i;
        CHECK(rone_controller_tick(c, b->now) == 0);
        drain(b, c);
    }
    CHECK(c->state == RONE_RUNNING);
}
static void startup_and_reset_tests(void) {
    rone_controller c;
    fake_bus b;
    rone_module_config m = config(0);
    rone_limits l = limits();
    rone_can_frame f;
    double held;
    int i;
    boot(&c, &b, &m);
    CHECK(rone_controller_tick(&c, b.now - .01) == RONE_INVALID);
    CHECK(c.state == RONE_FAULTED);
    boot(&c, &b, &m);
    f = telemetry(11, 0, b.now);
    f.size = 7;
    CHECK(rone_controller_ingest(&c, &f) == RONE_INVALID);
    CHECK(c.state == RONE_FAULTED);
    boot(&c, &b, &m);
    held = c.targets[0].steering_angle_rad;
    NEAR(held, .2, .001);
    CHECK(b.moving_frames == 0);
    b.now += .01;
    f = status(1, held, 0, b.now);
    CHECK(rone_controller_ingest(&c, &f) == RONE_DEVICE_FAULT);
    CHECK(c.state == RONE_FAULTED && c.states[0].reference_confirmed == 0);
    boot(&c, &b, &m);
    b.now += .01;
    f = telemetry(11, 0, b.now);
    ++f.arbitration_id;
    f.data[7] = 5;
    CHECK(rone_controller_ingest(&c, &f) == RONE_DEVICE_FAULT);
    CHECK(c.state == RONE_FAULTED);
    CHECK(c.modules[0].drive_watchdog_configured == 0);
    boot(&c, &b, &m);
    b.now += .01;
    f = status(1, 3.5, 2, b.now);
    CHECK(rone_controller_ingest(&c, &f) == RONE_RANGE);
    CHECK(c.state == RONE_FAULTED);
    memset(&b, 0, sizeof(b));
    b.position = .2f;
    b.now = 1;
    CHECK(rone_controller_init(&c, &m, 1, &l, fake_send, &b) == 0);
    rone_controller_tick(&c, 1);
    drain(&b, &c);
    CHECK(rone_controller_start(&c, 1) == 0);
    rone_controller_tick(&c, 1);
    CHECK(c.pending && c.start_phase == 0);
    f = status(2, 0, 0, 1);
    rone_controller_ingest(&c, &f);
    CHECK(c.pending && c.start_phase == 0);
    f = status(1, 0, 0, .99);
    rone_controller_ingest(&c, &f);
    CHECK(c.pending && c.start_phase == 0);
    f = status(1, 0, 0, 1);
    f.arbitration_id = (f.arbitration_id & ~255U) | 252;
    rone_controller_ingest(&c, &f);
    CHECK(c.pending && c.start_phase == 0);
    drain(&b, &c);
    CHECK(!c.pending && c.start_phase == 1);
    rone_controller_stop(&c);
    /* Both signed aliases require session confirmation, even within decode quantization. */
    for (i = -1; i <= 1; i += 2) {
        memset(&b, 0, sizeof(b));
        b.position = (float)(i * RONE_PI);
        b.now = 1;
        CHECK(rone_controller_init(&c, &m, 1, &l, fake_send, &b) == 0);
        rone_controller_tick(&c, 1);
        drain(&b, &c);
        CHECK(rone_controller_start(&c, 1) == RONE_NOT_READY);
        CHECK(rone_controller_confirm_reference(&c, 0, c.states[0].steering_angle_rad) == 0);
        CHECK(rone_controller_start(&c, 1) == 0);
        rone_controller_stop(&c);
    }
    /* An explicit physical reference may select a congruent turn, never a different phase. */
    memset(&b, 0, sizeof(b));
    m.steering_min_rad = -1.25 * RONE_PI;
    m.steering_max_rad = 1.25 * RONE_PI;
    m.experimental_extended_range = 1;
    b.position = (float)(-.75 * RONE_PI);
    b.now = 1;
    CHECK(rone_controller_init(&c, &m, 1, &l, fake_send, &b) == 0);
    rone_controller_tick(&c, 1);
    drain(&b, &c);
    CHECK(rone_controller_confirm_reference(&c, 0, 200 * RONE_PI / 180) == RONE_NOT_READY);
    CHECK(c.states[0].steering_reference_offset_rad == 0);
    CHECK(rone_controller_confirm_reference(&c, 0, 1.25 * RONE_PI) == 0);
    NEAR(c.states[0].steering_reference_offset_rad, 2 * RONE_PI, 1e-8);
    NEAR(c.states[0].steering_angle_rad, 1.25 * RONE_PI, .001);
    {
        rone_target target = {1.25 * RONE_PI, 0};
        rone_can_frame steering, drive;
        CHECK(rone_target_frames_referenced(&m, &c.states[0], &target, &steering, &drive) == 0);
        NEAR(getfloat(steering.data + 4), -.75 * RONE_PI, 1e-6);
    }
    CHECK(rone_controller_start(&c, 1) == 0);
    for (i = 0; i < 30 && c.state == RONE_STARTING; ++i) {
        b.now = 1 + .01 * i;
        CHECK(rone_controller_tick(&c, b.now) == 0);
        drain(&b, &c);
    }
    CHECK(c.state == RONE_RUNNING);
    NEAR(b.position, -.75 * RONE_PI, .001);
    b.now += .01;
    f = status(1, -.75 * RONE_PI, 0, b.now);
    CHECK(rone_controller_ingest(&c, &f) == RONE_DEVICE_FAULT);
    CHECK(c.states[0].reference_confirmed == 0);
    CHECK(c.states[0].steering_reference_offset_rad == 0);
    NEAR(c.states[0].steering_angle_rad, -.75 * RONE_PI, .001);
}
int main(void) {
    solve_tests();
    codec_tests();
    runtime_tests();
    startup_and_reset_tests();
    puts("native solver, codecs, units, startup, reference and timeout tests passed");
    return 0;
}
