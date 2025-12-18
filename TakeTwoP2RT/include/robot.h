#ifndef ROBOT_H
#define ROBOT_H

#include <stdint.h>
#include <stddef.h>
#include "building.h"

/* Basic position struct */
typedef struct {
    int x;
    int y;
    int z;
} Position;

/* Robot navigation state (for sensor-based navigation) */
typedef enum {
    ROBOT_STATE_EXPLORING,   /* No signal detected, exploring building */
    ROBOT_STATE_TRACKING,    /* Signal detected, following gradient */
    ROBOT_STATE_FEEDING,     /* At survivor location, feeding */
    ROBOT_STATE_DONE         /* Finished or stuck */
} RobotNavState;

/* Robot mission lifecycle state (for academic requirement enforcement)
 * OUTSIDE: robot is considered out of the building (at an entry point for resupply)
 * INSIDE : robot is considered inside the building exploring/serving
 *
 * Note: we model "exit + resupply + re-enter" logically at an entry cell.
 */
typedef enum {
    ROBOT_LIFE_OUTSIDE = 0,
    ROBOT_LIFE_INSIDE  = 1
} RobotLifeState;

/* Signal detection threshold - switch from EXPLORING to TRACKING */
#define SIGNAL_THRESHOLD 50   /* Start tracking when combined signal > 50 */
#define SIGNAL_STRONG    200  /* Very close to survivor */

/* Sensor readings (abstracted) */
typedef struct {
    int heat_signal;   /* arbitrary units; higher means closer */
    int co2_signal;    /* arbitrary units; higher means closer */
} RobotSensors;

/* Robot state */
typedef struct {
    Position pos;             /* current position */
    int has_food;             /* 1 if carrying food, 0 otherwise */
    RobotLifeState life_state; /* logical lifecycle state */
    int served_since_refill;  /* 0/1: enforce exactly one survivor served per stock */
    uint64_t time_ticks;      /* time counter (increments per move) */
    uint64_t steps_taken;     /* steps moved */

    /* Path history */
    Position *path_history;
    size_t path_size;
    size_t path_capacity;

    /* Fed survivors tracking */
    Position *fed_survivors;
    size_t fed_count;
    size_t fed_capacity;

    /* Sensors */
    RobotSensors sensors;
} Robot;

/* Robot lifecycle */
Robot* robot_create(void);
void robot_destroy(Robot *r);
void robot_reset_paths(Robot *r);
void robot_reset_fed(Robot *r);

/* Movement and logging */
void robot_set_position(Robot *r, int x, int y, int z);
void robot_log_step(Robot *r, int x, int y, int z);

/* Feeding tracking */
void robot_mark_fed(Robot *r, int x, int y, int z);
int  robot_has_fed(Robot *r, int x, int y, int z);

/* Sensor update */
void robot_set_sensors(Robot *r, int heat_signal, int co2_signal);
void robot_update_sensors_current_floor(Robot *r, Building *b);

/* Movement helpers */
int  robot_cell_is_walkable(Building *b, int x, int y, int z);
int  robot_generate_neighbors(Building *b, Position pos, Position out_neighbors[10]);
int  robot_generate_neighbors_same_floor(Building *b, Position pos, Position out_neighbors[10]);

#endif /* ROBOT_H */
