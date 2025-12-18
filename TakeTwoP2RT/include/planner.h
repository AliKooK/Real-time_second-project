#ifndef PLANNER_H
#define PLANNER_H

#include "building.h"
#include "robot.h"
#include "input.h"

/* Forward declaration for IPC context */
struct IPCContext;
typedef struct IPCContext IPCContext;

/* Simple path container */
typedef struct {
    Position *nodes;
    int length;
    int capacity;
} Path;

void path_init(Path *p);
void path_reset(Path *p);
void path_free(Path *p);
int  path_append(Path *p, Position pos);
void path_copy(Path *dst, const Path *src);

/* Heuristic */
int manhattan3d(Position a, Position b);

/* Floor-only target helpers */
int find_closest_survivor_on_floor(Building *b, Position start, Position *out_survivor);
int plan_to_closest_survivor_on_floor(Building *b, Position start, Path *out_path);

/* A* search (floor-only): returns 1 on success, 0 on failure */
int astar_search(Building *b, Position start, Position goal, Path *out_path);

/* Entry and vertical movement */
int find_entry_on_floor(Building *b, int floor, Position *out_entry);
int find_adjacent_entries(Building *b, Position pos, int target_floor, Position out_entries[10]);
Position move_via_entry(Position current, Position entry_on_current_floor, int target_floor, Building *b);

/* Floor-sensing helpers for multi-floor algorithms */
int has_survivors_on_floor(Building *b, int floor);
int find_descent_point(Building *b, Position pos, Position *out_descent);

/* Coverage planner (A*-based with step budget) */
int astar_coverage_plan(Building *b, Position start, int max_steps, Path *out_path);

/* ============ SENSOR-BASED NAVIGATION (robots don't know survivor locations) ============ */

/* Sensor-guided A*: follows gradient toward strongest signal source
 * Returns 1 if a step was taken, 0 if no good direction found */
int sensor_gradient_step(IPCContext *ctx, Building *b, Position current, Position *next_pos);

/* Exploration step using GA: generates exploration path that maximizes sensor coverage
 * Returns path length, or 0 if no exploration possible */
int sensor_exploration_step(IPCContext *ctx, Building *b, PlannerConfig *cfg, 
                            Position start, uint8_t *visited, Path *out_path);

/* Find best unvisited cell to explore (for systematic coverage) */
int find_best_exploration_target(IPCContext *ctx, Building *b, Position current, 
                                 uint8_t *visited, Position *target);

/* ============ GA for Exploration (not survivor targeting) ============ */

/* GA chromosome/result for survivor-targeting (waypoints-based planner, cross-floor)
 *
 * IMPORTANT (academic requirement): the chromosome is NOT a raw cell-by-cell path.
 * It is a fixed-length sequence of WAYPOINTS (Positions) drawn from a small set of
 * meaningful cells (survivors / entries / holes). The executable path is produced
 * by decoding each (current -> waypoint[i]) segment using A* (or BFS/A* equivalent),
 * ensuring feasibility on the grid.
 *
 * Why crossover/mutation are valid:
 * - Crossover swaps subsequences of waypoint genes between two parents, producing a
 *   new visit order over valid waypoints.
 * - Mutation replaces individual waypoint genes with other valid waypoints.
 * - Decoding via A* turns this high-level plan into a valid step-by-step path.
 */
typedef struct {
    Position *waypoints;
    int waypoint_count;
    double fitness;
} GAChromosome;

typedef struct {
    GAChromosome best;
    Path best_path;
    int generations_run;
    int survivors_fed;
} GAResult;

/* Genetic Algorithm planner: targets survivors (floor-only) */
int ga_plan_survivors(Building *b, PlannerConfig *cfg, Position start, GAResult *out_result);

/* Fast GA for multi-robot: uses single-floor waypoints and small params */
int ga_plan_survivors_fast(Building *b, PlannerConfig *cfg, Position start, GAResult *out_result);

/* GA for sensor-based exploration: evolves paths that maximize sensor readings + coverage */
int ga_explore_sensors(IPCContext *ctx, Building *b, PlannerConfig *cfg, Position start,
                       uint8_t *visited, Path *out_path);

#endif /* PLANNER_H */
