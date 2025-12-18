#ifndef SIMULATION_H
#define SIMULATION_H

#include "building.h"
#include "input.h"
#include "robot.h"
#include <stdint.h>

/* Maximum robots supported */
#define MAX_SIM_ROBOTS 8

/* Single step record with time and sensor data */
typedef struct {
    int time_step;      /* Step number (time dimension) */
    int x, y, z;        /* Position at this step */
    int heat_signal;    /* Sensor reading at this position */
    int co2_signal;     /* Sensor reading at this position */
    int survivors_fed;  /* Cumulative survivors fed up to this step */
    int food_stock;     /* Current food stock (0 or 1) */
    char action[32];    /* Action taken: "move", "feed", "refill", "descend_hole", "descend_entry" */
    int robot_id;       /* Which robot made this step (for multi-robot) */
} StepRecord;

/* Step-by-step trace for an algorithm run */
typedef struct {
    StepRecord *steps;
    int step_count;
    int step_capacity;
} AlgorithmTrace;

typedef struct {
    int survivors_total;
    int survivors_fed;
    /* Back-compat: steps_taken == makespan steps (single robot: == sum) */
    int steps_taken;
    int steps_makespan;
    int steps_sum;
    int visited_cells;
    int walkable_cells;
    double coverage_ratio; /* visited_cells / walkable_cells */
    double runtime_ms;
    int unreachable_survivors;
    int num_robots;       /* Number of robots used */

    /* IPC contention aggregates (multi-robot only; 0 for single-robot) */
    int acquire_attempts;
    int acquire_failures;
    int blocked_moves;
} SimulationStats;

typedef struct {
    SimulationStats astar_stats;
    SimulationStats ga_stats;
    Robot *astar_robot;
    Robot *ga_robot;
    uint8_t *astar_visited;
    uint8_t *ga_visited;
    
    /* Step-by-step traces with sensor data (single robot) */
    AlgorithmTrace astar_trace;
    AlgorithmTrace ga_trace;
    
    /* Multi-robot support */
    AlgorithmTrace astar_traces[MAX_SIM_ROBOTS];  /* Traces for each robot */
    AlgorithmTrace ga_traces[MAX_SIM_ROBOTS];
    int num_robots;
} SimulationComparison;

/* Trace management */
void trace_init(AlgorithmTrace *trace);
void trace_free(AlgorithmTrace *trace);
void trace_add_step(AlgorithmTrace *trace, int time, int x, int y, int z, 
                    int heat, int co2, int fed, int food_stock, const char *action);

/* Single robot simulation (backwards compatible) */
int run_simulation(Building *b, PlannerConfig *cfg, SimulationStats *out_stats);
int run_algorithm_comparison(Building *b, PlannerConfig *cfg, SimulationComparison *out_cmp);
void cleanup_comparison(SimulationComparison *cmp, Building *b);

/* Multi-robot simulation using IPC */
int run_multi_robot_comparison(Building *b, PlannerConfig *cfg, SimulationComparison *out_cmp);

/* Print step-by-step trace output */
void print_algorithm_trace(const char *algo_name, AlgorithmTrace *trace);

#endif /* SIMULATION_H */
