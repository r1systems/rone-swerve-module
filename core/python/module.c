#define PY_SSIZE_T_CLEAN
#include <Python.h>
#include "rone/rone.h"
#include <string.h>
#include <math.h>

static PyObject *native_error(int rc) {
    PyErr_SetString(rc == RONE_RANGE || rc == RONE_INVALID ? PyExc_ValueError : PyExc_RuntimeError,
                    rone_result_string(rc));
    return NULL;
}
static int number(PyObject *map, const char *key, double fallback, double *out) {
    PyObject *v;
    if (!PyDict_Check(map)) {
        PyErr_SetString(PyExc_TypeError, "module must be a mapping");
        return 0;
    }
    v = PyDict_GetItemString(map, key);
    *out = v ? PyFloat_AsDouble(v) : fallback;
    return !PyErr_Occurred();
}
static int parse_arrays(PyObject *modules, PyObject *angles, PyObject *previous,
                        rone_module_config *m, rone_module_state *s, rone_target *p,
                        size_t *count) {
    PyObject *ms = NULL, *ss = NULL, *ps = NULL, *pair = NULL;
    Py_ssize_t i, n;
    ms = PySequence_Fast(modules, "modules must be a sequence");
    ss = PySequence_Fast(angles, "measured_angles must be a sequence");
    ps = PySequence_Fast(previous, "previous_targets must be a sequence");
    if (!ms || !ss || !ps)
        goto bad;
    n = PySequence_Fast_GET_SIZE(ms);
    if (n < 1 || n > RONE_MAX_MODULES || PySequence_Fast_GET_SIZE(ss) != n ||
        PySequence_Fast_GET_SIZE(ps) != n) {
        PyErr_SetString(PyExc_ValueError,
                        "expected 1..16 modules with equal angle and previous-target lengths");
        goto bad;
    }
    memset(m, 0, sizeof(*m) * (size_t)n);
    memset(s, 0, sizeof(*s) * (size_t)n);
    for (i = 0; i < n; ++i) {
        PyObject *item = PySequence_Fast_GET_ITEM(ms, i), *steering;
        if (!PyDict_Check(item)) {
            PyErr_SetString(PyExc_TypeError, "module must be a dict");
            goto bad;
        }
        steering = PyDict_GetItemString(item, "steering");
        if (!steering)
            steering = item;
        if (!number(item, "x_m", 0, &m[i].x_m) || !number(item, "y_m", 0, &m[i].y_m) ||
            !number(steering, "min_angle_rad", -RONE_PI, &m[i].steering_min_rad) ||
            !number(steering, "max_angle_rad", RONE_PI, &m[i].steering_max_rad))
            goto bad;
        s[i].steering_angle_rad = PyFloat_AsDouble(PySequence_Fast_GET_ITEM(ss, i));
        if (PyErr_Occurred())
            goto bad;
        pair = PySequence_Fast(PySequence_Fast_GET_ITEM(ps, i),
                               "previous target must be (angle,speed)");
        if (!pair)
            goto bad;
        if (PySequence_Fast_GET_SIZE(pair) != 2) {
            PyErr_SetString(PyExc_ValueError, "previous target must contain angle and speed");
            goto bad;
        }
        p[i].steering_angle_rad = PyFloat_AsDouble(PySequence_Fast_GET_ITEM(pair, 0));
        p[i].speed_mps = PyFloat_AsDouble(PySequence_Fast_GET_ITEM(pair, 1));
        Py_CLEAR(pair);
        if (PyErr_Occurred())
            goto bad;
    }
    *count = (size_t)n;
    Py_DECREF(ms);
    Py_DECREF(ss);
    Py_DECREF(ps);
    return 1;
bad:
    Py_XDECREF(ms);
    Py_XDECREF(ss);
    Py_XDECREF(ps);
    Py_XDECREF(pair);
    return 0;
}
static PyObject *target_list(const rone_target *targets, size_t count) {
    size_t i;
    PyObject *result = PyList_New((Py_ssize_t)count);
    if (!result)
        return NULL;
    for (i = 0; i < count; ++i) {
        PyObject *item = Py_BuildValue("(dd)", targets[i].steering_angle_rad, targets[i].speed_mps);
        if (!item) {
            Py_DECREF(result);
            return NULL;
        }
        PyList_SET_ITEM(result, (Py_ssize_t)i, item);
    }
    return result;
}
static PyObject *py_solve(PyObject *self, PyObject *args, PyObject *kwargs) {
    PyObject *modules, *angles, *previous;
    rone_module_config m[RONE_MAX_MODULES];
    rone_module_state s[RONE_MAX_MODULES];
    rone_target p[RONE_MAX_MODULES], out[RONE_MAX_MODULES];
    rone_limits limits;
    size_t n;
    int rc;
    double vx, vy, wz, dt, max_yaw = 1e6;
    static char *keys[] = {
        "modules",   "measured_angles", "previous_targets", "vx",           "vy", "wz", "dt",
        "max_speed", "max_accel",       "max_steer_rate",   "max_yaw_rate", NULL};
    (void)self;
    if (!PyArg_ParseTupleAndKeywords(args, kwargs, "OOOddddddd|d:solve", keys, &modules, &angles,
                                     &previous, &vx, &vy, &wz, &dt, &limits.max_speed_mps,
                                     &limits.max_acceleration_mps2, &limits.max_steering_rate_rad_s,
                                     &max_yaw))
        return NULL;
    limits.max_yaw_rate_rad_s = max_yaw;
    limits.command_timeout_s = .25;
    limits.feedback_timeout_s = .5;
    if (!parse_arrays(modules, angles, previous, m, s, p, &n))
        return NULL;
    rc = rone_solve(m, n, s, p, vx, vy, wz, dt, &limits, out);
    if (rc)
        return native_error(rc);
    return target_list(out, n);
}
static PyObject *py_shape(PyObject *self, PyObject *args, PyObject *kwargs) {
    PyObject *modules, *angles, *previous, *requested, *rs, *pair;
    rone_module_config m[RONE_MAX_MODULES];
    rone_module_state s[RONE_MAX_MODULES];
    rone_target p[RONE_MAX_MODULES], out[RONE_MAX_MODULES], r;
    rone_limits l;
    size_t n, i;
    int rc;
    double dt;
    static char *keys[] = {"modules", "measured_angles", "previous_targets", "requested_targets",
                           "dt",      "max_speed",       "max_accel",        "max_steer_rate",
                           NULL};
    (void)self;
    if (!PyArg_ParseTupleAndKeywords(args, kwargs, "OOOOdddd:shape", keys, &modules, &angles,
                                     &previous, &requested, &dt, &l.max_speed_mps,
                                     &l.max_acceleration_mps2, &l.max_steering_rate_rad_s))
        return NULL;
    l.max_yaw_rate_rad_s = 1e6;
    l.command_timeout_s = .25;
    l.feedback_timeout_s = .5;
    if (!parse_arrays(modules, angles, previous, m, s, p, &n))
        return NULL;
    rs = PySequence_Fast(requested, "requested_targets must be a sequence");
    if (!rs)
        return NULL;
    if (PySequence_Fast_GET_SIZE(rs) != (Py_ssize_t)n) {
        Py_DECREF(rs);
        PyErr_SetString(PyExc_ValueError, "requested target length must match modules");
        return NULL;
    }
    for (i = 0; i < n; ++i) {
        pair = PySequence_Fast(PySequence_Fast_GET_ITEM(rs, (Py_ssize_t)i),
                               "target must be (angle,speed)");
        if (!pair) {
            Py_DECREF(rs);
            return NULL;
        }
        if (PySequence_Fast_GET_SIZE(pair) != 2) {
            Py_DECREF(pair);
            Py_DECREF(rs);
            PyErr_SetString(PyExc_ValueError, "target requires angle and speed");
            return NULL;
        }
        r.steering_angle_rad = PyFloat_AsDouble(PySequence_Fast_GET_ITEM(pair, 0));
        r.speed_mps = PyFloat_AsDouble(PySequence_Fast_GET_ITEM(pair, 1));
        Py_DECREF(pair);
        if (PyErr_Occurred()) {
            Py_DECREF(rs);
            return NULL;
        }
        rc = rone_shape_target(&m[i], &s[i], &p[i], &r, dt, &l, &out[i]);
        if (rc) {
            Py_DECREF(rs);
            return native_error(rc);
        }
    }
    Py_DECREF(rs);
    return target_list(out, n);
}
static PyObject *frame_dict(int rc, const rone_can_frame *f) {
    if (rc)
        return native_error(rc);
    return Py_BuildValue("{s:I,s:y#,s:O}", "arbitration_id", f->arbitration_id, "data", f->data,
                         (Py_ssize_t)f->size, "is_extended", f->is_extended ? Py_True : Py_False);
}
static int node_ok(unsigned node, int maximum) {
    if (node > (unsigned)maximum) {
        PyErr_SetString(PyExc_ValueError, "node id out of range");
        return 0;
    }
    return 1;
}
#define SIMPLE_RS(NAME, FUNC)                                                                      \
    static PyObject *NAME(PyObject *self, PyObject *args) {                                        \
        unsigned node;                                                                             \
        rone_can_frame f;                                                                          \
        int rc;                                                                                    \
        (void)self;                                                                                \
        if (!PyArg_ParseTuple(args, "I", &node) || !node_ok(node, 127))                            \
            return NULL;                                                                           \
        rc = FUNC((uint8_t)node, &f);                                                              \
        return frame_dict(rc, &f);                                                                 \
    }
SIMPLE_RS(py_rs_enable, rone_rs04_enable)
SIMPLE_RS(py_rs_disable, rone_rs04_disable)
SIMPLE_RS(py_rs_zero, rone_rs04_zero)
SIMPLE_RS(py_rs_save, rone_rs04_save)
static PyObject *py_rs_position(PyObject *self, PyObject *args) {
    unsigned node, host = 253;
    double angle;
    rone_can_frame f;
    int rc;
    (void)self;
    if (!PyArg_ParseTuple(args, "Id|I", &node, &angle, &host) || !node_ok(node, 127) ||
        !node_ok(host, 255))
        return NULL;
    rc = rone_rs04_position((uint8_t)node, (float)angle, &f);
    if (rc)
        return native_error(rc);
    f.arbitration_id = (f.arbitration_id & 0xff0000ffU) | (host << 8);
    return frame_dict(0, &f);
}
static PyObject *py_rs_read(PyObject *self, PyObject *args) {
    unsigned node, index;
    rone_can_frame f;
    int rc;
    (void)self;
    if (!PyArg_ParseTuple(args, "II", &node, &index) || !node_ok(node, 127) ||
        !node_ok(index, 65535))
        return NULL;
    rc = rone_rs04_read((uint8_t)node, (uint16_t)index, &f);
    return frame_dict(rc, &f);
}
static PyObject *py_rs_write(PyObject *self, PyObject *args, PyObject *kwargs) {
    unsigned node, index;
    PyObject *value;
    const char *kind = "f";
    rone_can_frame f;
    int rc;
    static char *keys[] = {"node", "index", "value", "kind", NULL};
    (void)self;
    if (!PyArg_ParseTupleAndKeywords(args, kwargs, "IIO|s", keys, &node, &index, &value, &kind) ||
        !node_ok(node, 127) || !node_ok(index, 65535))
        return NULL;
    if (strcmp(kind, "f") == 0) {
        double x = PyFloat_AsDouble(value);
        if (PyErr_Occurred())
            return NULL;
        rc = rone_rs04_write_float((uint8_t)node, (uint16_t)index, (float)x, &f);
    } else if (strcmp(kind, "B") == 0 || strcmp(kind, "H") == 0 || strcmp(kind, "I") == 0) {
        unsigned long x = PyLong_AsUnsignedLong(value);
        unsigned long max =
            strcmp(kind, "B") == 0 ? 255UL : (strcmp(kind, "H") == 0 ? 65535UL : 0xffffffffUL);
        if (PyErr_Occurred())
            return NULL;
        if (x > max) {
            PyErr_SetString(PyExc_ValueError, "integer parameter out of range");
            return NULL;
        }
        rc = rone_rs04_write_u32((uint8_t)node, (uint16_t)index, (uint32_t)x, &f);
    } else {
        PyErr_SetString(PyExc_ValueError, "kind must be f, B, H or I");
        return NULL;
    }
    return frame_dict(rc, &f);
}
static PyObject *py_rs_id(PyObject *self, PyObject *args) {
    unsigned node, new_id;
    rone_can_frame f;
    int rc;
    (void)self;
    if (!PyArg_ParseTuple(args, "II", &node, &new_id) || !node_ok(node, 127) ||
        !node_ok(new_id, 127))
        return NULL;
    rc = rone_rs04_set_id((uint8_t)node, (uint8_t)new_id, &f);
    return frame_dict(rc, &f);
}
static PyObject *py_rs_frame(PyObject *self, PyObject *args, PyObject *kwargs) {
    unsigned node, cmd, extra = 253;
    const char *data = NULL;
    Py_ssize_t size = 0;
    rone_can_frame f;
    int rc;
    static char *keys[] = {"node", "command", "data", "extra", NULL};
    (void)self;
    if (!PyArg_ParseTupleAndKeywords(args, kwargs, "II|y#I", keys, &node, &cmd, &data, &size,
                                     &extra) ||
        !node_ok(node, 127) || !node_ok(cmd, 31) || !node_ok(extra, 65535))
        return NULL;
    rc = rone_rs04_frame((uint8_t)node, (uint8_t)cmd, (uint16_t)extra, (const uint8_t *)data,
                         (size_t)size, &f);
    return frame_dict(rc, &f);
}
static PyObject *py_r1_driver_speed(PyObject *self, PyObject *args) {
    int node, axis, enabled, rc;
    double rpm;
    rone_can_frame frame;
    (void)self;
    if (!PyArg_ParseTuple(args, "iidp", &node, &axis, &rpm, &enabled))
        return NULL;
    if (node < 0 || node > 62 || axis < 1 || axis > 2)
        return native_error(RONE_INVALID);
    rc = rone_r1_driver_speed((uint8_t)node, (uint8_t)(axis - 1), rpm, enabled, &frame);
    return frame_dict(rc, &frame);
}
static int set_double(PyObject *d, const char *key, double x) {
    PyObject *v = PyFloat_FromDouble(x);
    int rc;
    if (!v)
        return -1;
    rc = PyDict_SetItemString(d, key, v);
    Py_DECREF(v);
    return rc;
}
static int set_int(PyObject *d, const char *key, unsigned long x) {
    PyObject *v = PyLong_FromUnsignedLong(x);
    int rc;
    if (!v)
        return -1;
    rc = PyDict_SetItemString(d, key, v);
    Py_DECREF(v);
    return rc;
}
static int set_text(PyObject *d, const char *key, const char *x) {
    PyObject *v = PyUnicode_FromString(x);
    int rc;
    if (!v)
        return -1;
    rc = PyDict_SetItemString(d, key, v);
    Py_DECREF(v);
    return rc;
}
static int set_bytes(PyObject *d, const char *key, const uint8_t *x, Py_ssize_t n) {
    PyObject *v = PyBytes_FromStringAndSize((const char *)x, n);
    int rc;
    if (!v)
        return -1;
    rc = PyDict_SetItemString(d, key, v);
    Py_DECREF(v);
    return rc;
}
static PyObject *py_decode(PyObject *self, PyObject *args, PyObject *kwargs) {
    unsigned id;
    const char *data;
    Py_ssize_t size;
    int ext, rc;
    double timestamp = 0;
    rone_can_frame f;
    rone_event e;
    PyObject *d;
    const char *kind = "";
    static char *keys[] = {"arbitration_id", "data", "is_extended", "timestamp", NULL};
    (void)self;
    if (!PyArg_ParseTupleAndKeywords(args, kwargs, "Iy#p|d:decode", keys, &id, &data, &size, &ext,
                                     &timestamp))
        return NULL;
    if (size > 8) {
        PyErr_SetString(PyExc_ValueError, "classic CAN payload exceeds 8 bytes");
        return NULL;
    }
    memset(&f, 0, sizeof(f));
    f.arbitration_id = id;
    f.size = (uint8_t)size;
    f.is_extended = (uint8_t)ext;
    f.timestamp = timestamp;
    memcpy(f.data, data, (size_t)size);
    rc = rone_decode(&f, &e);
    if (rc)
        return native_error(rc);
    if (e.kind == RONE_EVENT_NONE)
        Py_RETURN_NONE;
    d = Py_BuildValue("{s:s,s:i,s:d}", "protocol", e.kind <= RONE_RS04_FAULT ? "rs04" : "r1_driver",
                      "node_id", e.node_id, "timestamp", e.timestamp);
    if (!d)
        return NULL;
    switch (e.kind) {
    case RONE_RS04_FEEDBACK:
        kind = "feedback";
        set_double(d, "position_rad", e.position);
        set_double(d, "velocity_rad_s", e.velocity);
        set_double(d, "torque_nm", e.torque);
        set_double(d, "temperature_c", e.temperature);
        set_int(d, "mode", e.mode);
        set_int(d, "faults", e.faults);
        break;
    case RONE_RS04_PARAMETER:
        kind = "parameter";
        set_int(d, "index", e.index);
        set_double(d, "value", e.value);
        set_bytes(d, "raw", e.raw + 4, 4);
        break;
    case RONE_RS04_IDENTITY: {
        char serial[17];
        size_t i;
        static const char h[] = "0123456789ABCDEF";
        kind = "identity";
        for (i = 0; i < 8; ++i) {
            serial[i * 2] = h[e.raw[i] >> 4];
            serial[i * 2 + 1] = h[e.raw[i] & 15];
        }
        serial[16] = 0;
        set_text(d, "serial", serial);
        break;
    }
    case RONE_RS04_FAULT:
        kind = "error";
        set_int(d, "faults", e.faults);
        set_int(d, "warnings", e.disarm_reason);
        break;
    case RONE_R1_DRIVER_STATUS:
    case RONE_R1_DRIVER_POSITION:
        kind = e.kind == RONE_R1_DRIVER_STATUS ? "status" : "position";
        set_int(d, "faults", e.faults);
        set_double(d, "motor1_counts", e.counts[0]);
        set_double(d, "motor2_counts", e.counts[1]);
        break;
    case RONE_R1_DRIVER_TELEMETRY:
        kind = "telemetry";
        set_double(d, "motor1_rpm", e.rpm[0]);
        set_double(d, "motor2_rpm", e.rpm[1]);
        set_double(d, "temperature_c", e.temperature);
        set_double(d, "bus_voltage_v", e.voltage);
        break;
    default:
        break;
    }
    set_text(d, "kind", kind);
    if (PyErr_Occurred()) {
        Py_DECREF(d);
        return NULL;
    }
    return d;
}
static PyMethodDef methods[] = {
    {"solve", (PyCFunction)(void (*)(void))py_solve, METH_VARARGS | METH_KEYWORDS,
     "Bounded swerve IK, reversal, proportional saturation and motion shaping."},
    {"solve_twist", (PyCFunction)(void (*)(void))py_solve, METH_VARARGS | METH_KEYWORDS,
     "Alias of solve."},
    {"shape", (PyCFunction)(void (*)(void))py_shape, METH_VARARGS | METH_KEYWORDS,
     "Shape explicitly requested bounded module targets."},
    {"rs04_frame", (PyCFunction)(void (*)(void))py_rs_frame, METH_VARARGS | METH_KEYWORDS, NULL},
    {"rs04_enable", py_rs_enable, METH_VARARGS, NULL},
    {"rs04_disable", py_rs_disable, METH_VARARGS, NULL},
    {"rs04_zero", py_rs_zero, METH_VARARGS, NULL},
    {"rs04_save", py_rs_save, METH_VARARGS, NULL},
    {"rs04_position", py_rs_position, METH_VARARGS, NULL},
    {"rs04_read", py_rs_read, METH_VARARGS, NULL},
    {"rs04_set_id", py_rs_id, METH_VARARGS, NULL},
    {"rs04_write", (PyCFunction)(void (*)(void))py_rs_write, METH_VARARGS | METH_KEYWORDS, NULL},
    {"r1_driver_speed", py_r1_driver_speed, METH_VARARGS, NULL},
    {"decode", (PyCFunction)(void (*)(void))py_decode, METH_VARARGS | METH_KEYWORDS,
     "Decode CAN feedback without applying configuration transforms."},
    {NULL, NULL, 0, NULL}};
static struct PyModuleDef module = {PyModuleDef_HEAD_INIT,
                                    "_native",
                                    "RONE allocation-free native C control core",
                                    -1,
                                    methods,
                                    NULL,
                                    NULL,
                                    NULL,
                                    NULL};
PyMODINIT_FUNC PyInit__native(void) {
    PyObject *m = PyModule_Create(&module);
    if (m)
        PyModule_AddIntConstant(m, "MAX_MODULES", RONE_MAX_MODULES);
    return m;
}
