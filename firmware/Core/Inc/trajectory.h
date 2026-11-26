#ifndef DREAM_CHASER_TRAJECTORY_H
#define DREAM_CHASER_TRAJECTORY_H

#include <stdbool.h>
#include <stdint.h>

#define TRAJECTORY_DEPTH 8U
#define TRAJECTORY_REPLY_SIZE 40U
#define TRAJECTORY_LINE_SIZE 96U

typedef struct {
    uint16_t id, ticks, rise, fall, entry, exit;
    uint16_t point[4][2];
    bool last;
} TrajectorySegment;

typedef struct {
    TrajectorySegment queue[TRAJECTORY_DEPTH];
    uint8_t head, count;
    uint16_t step, last_id, last_end[2];
    int16_t offset[2], requested_offset[2];
    bool running, sealed;
} Trajectory;

typedef enum { TRAJ_IDLE, TRAJ_WRITE, TRAJ_DONE, TRAJ_FAULT } TrajectoryTick;

void Trajectory_Reset(Trajectory *stream);
bool Trajectory_IsCommand(const char *line);
/* Only the serial owner may arm the stream. ready means a fresh maze heartbeat,
 * both PWM channels enabled, and no unfinished legacy motion. */
void Trajectory_Command(Trajectory *stream, const char *line, bool ready,
                        const uint16_t held[2], char reply[TRAJECTORY_REPLY_SIZE]);
/* Call once per PWM period, after the prior pair has latched. PASS is emitted
 * on the same tick that computes the first new sample of the following segment.
 * pulse supplies the previous pair and is updated only on a successful write. */
TrajectoryTick Trajectory_Advance(Trajectory *stream, uint16_t pulse[2],
                                  char event[TRAJECTORY_REPLY_SIZE]);
#endif
