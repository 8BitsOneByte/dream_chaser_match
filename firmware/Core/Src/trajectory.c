#include "trajectory.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TRAJ_MIN_US 500
#define TRAJ_MAX_US 2500
#define TRAJ_MAX_OFFSET_US 32
#define TRAJ_BASE_STEP_US 8
#define TRAJ_OFFSET_STEP_US 2

void Trajectory_Reset(Trajectory *s)
{
    memset(s, 0, sizeof(*s));
}

bool Trajectory_IsCommand(const char *line)
{
    return !strcmp(line, "CAPS") || !strcmp(line, "GO") ||
           !strncmp(line, "SEG,", 4) || !strncmp(line, "OFFS,", 5);
}

/* The ceiling bounds arithmetic even on a 32-bit MCU; no narrowing of
 * overflowing or malformed ASCII integers. A sign is valid only for offsets. */
static int parse_fields(const char *p, int *values, int capacity, bool signed_fields)
{
    int count = 0;
    while (*p && count < capacity) {
        bool negative = signed_fields && *p == '-';
        if (negative) ++p;
        if (*p < '0' || *p > '9') return -1;
        int n = 0;
        do {
            n = 10*n + (*p++ - '0');
            if (n > 65535) return -1;
        } while (*p >= '0' && *p <= '9');
        values[count++] = negative ? -n : n;
        if (!*p) return count;
        if (*p++ != ',' || !*p) return -1;
    }
    return -1;
}

static const char *enqueue(Trajectory *s, const char *fields, const uint16_t held[2])
{
    int f[13];
    int count = parse_fields(fields, f, 13, false);
    if (count != 9 && count != 13) return "ERR FORMAT\n";
    int id = f[0], ticks = f[1], last = f[8];
    if (s->sealed || id != (int)s->last_id+1) return "ERR SEQUENCE\n";
    if (s->count == TRAJECTORY_DEPTH) return "ERR QUEUE FULL\n";
    if (ticks < 1 || ticks > 6000 || last > 1 || (id == 65535 && !last))
        return "ERR RANGE\n";

    int rise = count == 13 ? f[9] : 0;
    int fall = count == 13 ? f[10] : 0;
    int entry = count == 13 ? f[11] : 1000;
    int exit_speed = count == 13 ? f[12] : 1000;
    if (rise+fall > ticks || entry > 1000 || exit_speed > 1000 ||
        (!rise && entry != 1000) || (!fall && exit_speed != 1000)) return "ERR PROFILE\n";
    int area = 2000*ticks - rise*(1000-entry) - fall*(1000-exit_speed);
    TrajectorySegment segment = {.id=id, .ticks=ticks, .rise=rise, .fall=fall,
                                 .entry=entry, .exit=exit_speed, .last=last};
    for (int axis = 0; axis < 2; ++axis) {
        segment.point[0][axis] = s->last_id ? s->last_end[axis] : held[axis];
        if (segment.point[0][axis] < TRAJ_MIN_US || segment.point[0][axis] > TRAJ_MAX_US)
            return "ERR RANGE\n";
        for (int j = 1; j <= 3; ++j) {
            int value = f[2 + (j-1)*2 + axis];
            if (value < TRAJ_MIN_US || value > TRAJ_MAX_US) return "ERR RANGE\n";
            /* Convex bound on the cubic derivative, including the peak
             * trapezoid speed. Keep two us/tick available for visual offsets. */
            if (6000 * abs(value-segment.point[j-1][axis]) > TRAJ_BASE_STEP_US * area)
                return "ERR SLEW\n";
            segment.point[j][axis] = value;
        }
    }
    s->queue[(s->head+s->count) % TRAJECTORY_DEPTH] = segment;
    ++s->count;
    s->last_id = segment.id;
    memcpy(s->last_end, segment.point[3], sizeof(s->last_end));
    s->sealed = segment.last;
    return NULL;
}

void Trajectory_Command(Trajectory *s, const char *line, bool ready,
                        const uint16_t held[2], char reply[TRAJECTORY_REPLY_SIZE])
{
    const char *message = "ERR FORMAT\n";
    if (!strcmp(line, "CAPS")) message = "CAPS,TRAJ1,8\n";
    else if (!ready) message = "ERR NOT_READY\n";
    else if (!strncmp(line, "SEG,", 4)) {
        message = enqueue(s, line+4, held);
        if (!message) {
            snprintf(reply, TRAJECTORY_REPLY_SIZE, "OK SEG,%u\n", (unsigned)s->last_id);
            return;
        }
    } else if (!strcmp(line, "GO")) {
        if (!s->count || s->running || s->step) message = "ERR NOT_READY\n";
        else { s->running = true; message = "OK GO\n"; }
    } else if (!strncmp(line, "OFFS,", 5)) {
        int offset[2];
        if (!s->running) message = "ERR NOT_READY\n";
        else if (parse_fields(line+5, offset, 2, true) != 2) message = "ERR FORMAT\n";
        else if (abs(offset[0]) > TRAJ_MAX_OFFSET_US || abs(offset[1]) > TRAJ_MAX_OFFSET_US)
            message = "ERR RANGE\n";
        else {
            s->requested_offset[0] = offset[0];
            s->requested_offset[1] = offset[1];
            message = "OK OFFS\n";
        }
    }
    strcpy(reply, message);
}

static float progress(const TrajectorySegment *s, int tick)
{
    if (tick == s->ticks) return 1.f;
    float rise = s->rise, fall = s->fall, n = s->ticks;
    float a = 1000 - s->entry, b = 1000 - s->exit;
    float total = 2000.f*n - a*rise - b*fall;
    if (tick < s->rise)
        return tick*(2.f*s->entry + a*tick/rise) / total;
    if (tick > s->ticks-s->fall) {
        float remaining = n-tick;
        return 1.f - remaining*(2.f*s->exit + b*remaining/fall)/total;
    }
    return (2000.f*tick-a*rise)/total;
}

TrajectoryTick Trajectory_Advance(Trajectory *s, uint16_t pulse[2],
                                  char event[TRAJECTORY_REPLY_SIZE])
{
    event[0] = 0;
    if (!s->running) return TRAJ_IDLE;
    TrajectorySegment *segment = &s->queue[s->head];
    if (s->step == segment->ticks) {
        s->head = (s->head+1U) % TRAJECTORY_DEPTH;
        --s->count;
        s->step = 0;
        if (segment->last) {
            snprintf(event, TRAJECTORY_REPLY_SIZE, "DONE,%u\n", (unsigned)segment->id);
            s->running = false;
            return TRAJ_DONE;
        }
        if (!s->count) {
            strcpy(event, "FAULT TRAJ UNDERRUN\n");
            s->running = false;
            s->sealed = true;
            return TRAJ_FAULT;
        }
        snprintf(event, TRAJECTORY_REPLY_SIZE, "PASS,%u\n", (unsigned)segment->id);
        segment = &s->queue[s->head];
    }
    float u = progress(segment, ++s->step), v = 1.f-u;
    uint16_t next[2];
    for (int axis = 0; axis < 2; ++axis) {
        int correction = s->requested_offset[axis]-s->offset[axis];
        if (correction < -TRAJ_OFFSET_STEP_US) correction = -TRAJ_OFFSET_STEP_US;
        if (correction > TRAJ_OFFSET_STEP_US) correction = TRAJ_OFFSET_STEP_US;
        s->offset[axis] += correction;
        float point = v*v*v*segment->point[0][axis] + 3.f*v*v*u*segment->point[1][axis] +
                      3.f*v*u*u*segment->point[2][axis] + u*u*u*segment->point[3][axis];
        int out = (int)(point+.5f) + s->offset[axis];
        bool outside = out < TRAJ_MIN_US || out > TRAJ_MAX_US;
        if (outside || abs(out - (int)pulse[axis]) > TRAJ_BASE_STEP_US + TRAJ_OFFSET_STEP_US) {
            /* Never flatten a trajectory at a limit without telling its owner,
             * and never partially commit the other axis on a rejected pair. */
            strcpy(event, outside ? "FAULT TRAJ RANGE\n" : "FAULT TRAJ SLEW\n");
            s->running = false;
            s->sealed = true;
            return TRAJ_FAULT;
        }
        next[axis] = (uint16_t)out;
    }
    memcpy(pulse, next, sizeof(next));
    return TRAJ_WRITE;
}
