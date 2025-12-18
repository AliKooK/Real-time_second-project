#include "simulation.h"
#include "planner.h"
#include "robot.h"
#include "process_pool.h"
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdio.h>
#include <sys/wait.h>
#include <time.h>

/* ============ Trace Management ============ */
void trace_init(AlgorithmTrace *trace)
{
    if (!trace) return;
    trace->steps = NULL;
    trace->step_count = 0;
    trace->step_capacity = 0;
}

void trace_free(AlgorithmTrace *trace)
{
    if (!trace) return;
    free(trace->steps);
    trace->steps = NULL;
    trace->step_count = 0;
    trace->step_capacity = 0;
}

void trace_add_step(AlgorithmTrace *trace, int time, int x, int y, int z,
                    int heat, int co2, int fed, int food_stock, const char *action)
{
    if (!trace) return;
    
    /* Expand capacity if needed */
    if (trace->step_count >= trace->step_capacity) {
        int new_cap = trace->step_capacity == 0 ? 256 : trace->step_capacity * 2;
        StepRecord *new_steps = (StepRecord *)realloc(trace->steps, new_cap * sizeof(StepRecord));
        if (!new_steps) return;
        trace->steps = new_steps;
        trace->step_capacity = new_cap;
    }
    
    StepRecord *rec = &trace->steps[trace->step_count];
    rec->time_step = time;
    rec->x = x;
    rec->y = y;
    rec->z = z;
    rec->heat_signal = heat;
    rec->co2_signal = co2;
    rec->survivors_fed = fed;
    rec->food_stock = food_stock;
    strncpy(rec->action, action ? action : "move", sizeof(rec->action) - 1);
    rec->action[sizeof(rec->action) - 1] = '\0';
    
    trace->step_count++;
}

/* ============ Helper Functions ============ */
static int index_from_pos(Building *b, Position p)
{
    return (p.z * b->depth + p.y) * b->width + p.x;
}

static int mark_visited(uint8_t *visited, Building *b, Position p)
{
    int idx = index_from_pos(b, p);
    if (!visited[idx]) {
        visited[idx] = 1;
        return 1;
    }
    return 0;
}

static int count_survivors(Building *b)
{
    int count = 0;
    for (int z = 0; z < b->height; z++) {
        for (int y = 0; y < b->depth; y++) {
            for (int x = 0; x < b->width; x++) {
                if (building_get_cell(b, x, y, z) == CELL_SURVIVOR) {
                    count++;
                }
            }
        }
    }
    return count;
}

static int count_walkable_cells(Building *b)
{
    if (!b) return 0;
    int count = 0;
    for (int z = 0; z < b->height; z++) {
        for (int y = 0; y < b->depth; y++) {
            for (int x = 0; x < b->width; x++) {
                if (building_get_cell(b, x, y, z) != CELL_OBSTACLE) {
                    count++;
                }
            }
        }
    }
    return count;
}

static double now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1000.0 + (double)ts.tv_nsec / 1000000.0;
}

static void shm_inc_blocked_moves(IPCContext *ctx, int robot_id)
{
    if (!ctx || !ctx->shm) return;
    if (robot_id < 0 || robot_id >= MAX_ROBOTS) return;
    shm_lock(ctx);
    ctx->shm->robots[robot_id].blocked_moves++;
    shm_unlock(ctx);
}

static int try_acquire_cell_with_retries(IPCContext *ctx, int x, int y, int z, int robot_id,
                                        int max_retries, int sleep_us)
{
    for (int retry = 0; retry < max_retries; retry++) {
        if (cell_try_acquire(ctx, x, y, z, robot_id)) {
            return 1;
        }
        if (sleep_us > 0) usleep((useconds_t)sleep_us);
    }
    shm_inc_blocked_moves(ctx, robot_id);
    return 0;
}

static int find_entry(Building *b, Position *out)
{
    if (!b || !out) return 0;
    for (int z = b->height - 1; z >= 0; z--) {
        for (int y = 0; y < b->depth; y++) {
            for (int x = 0; x < b->width; x++) {
                if (building_get_cell(b, x, y, z) == CELL_ENTRY) {
                    out->x = x; out->y = y; out->z = z;
                    return 1;
                }
            }
        }
    }
    return 0;
}

/* Feed survivor at robot's current position (robot stands ON survivor to feed) */
static void feed_current_survivor(Robot *r, Building *b, int *fed_counter)
{
    int x = r->pos.x;
    int y = r->pos.y;
    int z = r->pos.z;
    
    /* Only feed if robot has food */
    if (!r->has_food) return;
    /* Enforce: exactly ONE survivor served per (re)supply */
    if (r->served_since_refill) return;
    
    /* Check if robot is standing on a survivor */
    if (building_get_cell(b, x, y, z) == CELL_SURVIVOR) {
        /* Feed the survivor - cell becomes empty, mark as fed (yellow) */
        building_set_cell(b, x, y, z, CELL_EMPTY);
        robot_mark_fed(r, x, y, z);  /* Mark THIS cell as fed (will show yellow) */
        if (fed_counter) (*fed_counter)++;
        
        /* After feeding, robot's food stock becomes 0 */
        r->has_food = 0;
        r->served_since_refill = 1;
    }
}

/* Check if robot is standing on a survivor cell */
static int is_on_survivor(Robot *r, Building *b)
{
    return (building_get_cell(b, r->pos.x, r->pos.y, r->pos.z) == CELL_SURVIVOR);
}

/* Forward declaration for record_step */
static void record_step(AlgorithmTrace *trace, Building *orig, Robot *robot, int time, int x, int y, int z, int fed, const char *action);

/* Find nearest entry on current floor for refilling */
static int find_nearest_entry_on_floor(Building *b, Position pos, Position *out_entry)
{
    if (!b || !out_entry) return 0;
    
    int best_dist = -1;
    Position best_entry = {-1, -1, -1};
    
    for (int y = 0; y < b->depth; y++) {
        for (int x = 0; x < b->width; x++) {
            if (building_get_cell(b, x, y, pos.z) == CELL_ENTRY) {
                int dist = abs(x - pos.x) + abs(y - pos.y);
                if (best_dist < 0 || dist < best_dist) {
                    best_dist = dist;
                    best_entry.x = x;
                    best_entry.y = y;
                    best_entry.z = pos.z;
                }
            }
        }
    }
    
    if (best_dist >= 0) {
        *out_entry = best_entry;
        return 1;
    }
    return 0;
}

/* Find nearest hole on current floor that can be used to ascend */
static int find_nearest_hole_on_floor(Building *b, Position pos, Position *out_hole)
{
    if (!b || !out_hole) return 0;
    
    int best_dist = -1;
    Position best_hole = {-1, -1, -1};
    
    for (int y = 0; y < b->depth; y++) {
        for (int x = 0; x < b->width; x++) {
            CellType here = building_get_cell(b, x, y, pos.z);
            if (here == CELL_HOLE_DESC || here == CELL_HOLE_ASC) {
                /* Check if there's a hole above this position too (or empty space) */
                if (pos.z + 1 < b->height) {
                    CellType above = building_get_cell(b, x, y, pos.z + 1);
                    if (above == CELL_HOLE_DESC || above == CELL_HOLE_ASC || above == CELL_EMPTY || above == CELL_ENTRY) {
                        int dist = abs(x - pos.x) + abs(y - pos.y);
                        if (best_dist < 0 || dist < best_dist) {
                            best_dist = dist;
                            best_hole.x = x;
                            best_hole.y = y;
                            best_hole.z = pos.z;
                        }
                    }
                }
            }
        }
    }
    
    if (best_dist >= 0) {
        *out_hole = best_hole;
        return 1;
    }
    return 0;
}

/* Execute refill trip: go to entry (possibly ascending through holes), refill, stay there
 * Robot does NOT return to saved_pos - algorithm re-plans from new position
 * Returns number of steps used, or 0 if failed */
static int do_refill_trip(Robot *robot, Building *b, Building *orig, Position saved_pos,
                          uint8_t *visited, SimulationStats *out_stats, AlgorithmTrace *trace, int max_steps)
{
    Path refill_path;
    path_init(&refill_path);
    int steps_used = 0;
    
    /* Try to find entry on current floor first */
    Position entry;
    int found_entry = find_nearest_entry_on_floor(b, robot->pos, &entry);
    int can_reach_entry = 0;
    
    if (found_entry) {
        can_reach_entry = astar_search(b, robot->pos, entry, &refill_path);
    }
    
    /* If no entry reachable on current floor, try ascending through holes */
    if (!can_reach_entry && robot->pos.z < b->height - 1) {
        Position hole;
        if (find_nearest_hole_on_floor(b, robot->pos, &hole)) {
            path_reset(&refill_path);
            if (astar_search(b, robot->pos, hole, &refill_path)) {
                /* Walk to hole */
                for (int i = 1; i < refill_path.length && steps_used < max_steps; i++) {
                    Position step = refill_path.nodes[i];
                    robot_log_step(robot, step.x, step.y, step.z);
                    out_stats->steps_taken++;
                    steps_used++;
                    out_stats->visited_cells += mark_visited(visited, b, step);
                    record_step(trace, orig, robot, out_stats->steps_taken, step.x, step.y, step.z,
                               out_stats->survivors_fed, "to_hole");
                    robot->pos = step;
                }
                
                /* Ascend through hole */
                Position above = {hole.x, hole.y, hole.z + 1};
                robot_log_step(robot, above.x, above.y, above.z);
                out_stats->steps_taken++;
                steps_used++;
                out_stats->visited_cells += mark_visited(visited, b, above);
                record_step(trace, orig, robot, out_stats->steps_taken, above.x, above.y, above.z,
                           out_stats->survivors_fed, "ascend_hole");
                robot->pos = above;
                
                /* Now try to find entry on the new floor */
                found_entry = find_nearest_entry_on_floor(b, robot->pos, &entry);
                if (found_entry) {
                    path_reset(&refill_path);
                    can_reach_entry = astar_search(b, robot->pos, entry, &refill_path);
                }
            }
        }
    }
    
    if (!can_reach_entry) {
        path_free(&refill_path);
        return 0;  /* Can't reach any entry */
    }
    
    /* Walk to entry */
    for (int i = 1; i < refill_path.length && steps_used < max_steps; i++) {
        Position step = refill_path.nodes[i];
        robot_log_step(robot, step.x, step.y, step.z);
        out_stats->steps_taken++;
        steps_used++;
        out_stats->visited_cells += mark_visited(visited, b, step);
        record_step(trace, orig, robot, out_stats->steps_taken, step.x, step.y, step.z,
                   out_stats->survivors_fed, "to_entry");
        robot->pos = step;
    }
    
    /* Exit + resupply + re-enter (modeled logically at an entry cell) */
    robot->life_state = ROBOT_LIFE_OUTSIDE;
    printf("[LIFECYCLE] EXIT building at entry (%d,%d,%d)\n", robot->pos.x, robot->pos.y, robot->pos.z);

    /* Resupply exactly ONE stock */
    robot->has_food = 1;
    robot->served_since_refill = 0;
    record_step(trace, orig, robot, out_stats->steps_taken, robot->pos.x, robot->pos.y, robot->pos.z,
               out_stats->survivors_fed, "refill");

    robot->life_state = ROBOT_LIFE_INSIDE;
    printf("[LIFECYCLE] RE-ENTER building from entry (%d,%d,%d)\n", robot->pos.x, robot->pos.y, robot->pos.z);
    
    /* If we ascended to a different floor to refill, descend back to original floor.
     * But DON'T go back to the exact saved_pos cell - just get to the right floor. */
    if (robot->pos.z != saved_pos.z) {
        /* Find hole to descend back to original floor */
        Position hole = {-1, -1, -1};
        for (int y = 0; y < b->depth; y++) {
            for (int x = 0; x < b->width; x++) {
                CellType here = building_get_cell(b, x, y, robot->pos.z);
                if (here == CELL_HOLE_DESC || here == CELL_HOLE_ASC) {
                    /* Check if this hole leads to the target floor */
                    CellType below = building_get_cell(b, x, y, saved_pos.z);
                    if (below == CELL_HOLE_DESC || below == CELL_HOLE_ASC || below == CELL_EMPTY || below == CELL_ENTRY) {
                        hole.x = x;
                        hole.y = y;
                        hole.z = robot->pos.z;
                        break;
                    }
                }
            }
            if (hole.x >= 0) break;
        }
        
        if (hole.x >= 0) {
            path_reset(&refill_path);
            if (astar_search(b, robot->pos, hole, &refill_path)) {
                /* Walk to hole */
                for (int i = 1; i < refill_path.length && steps_used < max_steps; i++) {
                    Position step = refill_path.nodes[i];
                    robot_log_step(robot, step.x, step.y, step.z);
                    out_stats->steps_taken++;
                    steps_used++;
                    out_stats->visited_cells += mark_visited(visited, b, step);
                    record_step(trace, orig, robot, out_stats->steps_taken, step.x, step.y, step.z,
                               out_stats->survivors_fed, "from_entry");
                    robot->pos = step;
                }
                
                /* Descend through hole - robot lands here and stays */
                Position below = {hole.x, hole.y, hole.z - 1};
                robot_log_step(robot, below.x, below.y, below.z);
                out_stats->steps_taken++;
                steps_used++;
                out_stats->visited_cells += mark_visited(visited, b, below);
                record_step(trace, orig, robot, out_stats->steps_taken, below.x, below.y, below.z,
                           out_stats->survivors_fed, "descend_hole");
                robot->pos = below;
                /* Robot is now on original floor but NOT at saved_pos - this is correct!
                 * Algorithm will re-plan from here to find next survivor */
            }
        }
    }
    /* If on same floor, robot stays at entry - no return trip needed */
    
    /* DON'T return to saved_pos - stay at entry!
     * The algorithm will re-plan from the entry position.
     * Returning to the fed survivor's cell is wasted movement. */
    
    path_free(&refill_path);
    return steps_used;
}

/* Find a usable entry on floor (one with at least one walkable neighbor) */
static int find_usable_entry_on_floor(Building *b, int floor, Position *out_entry, Position *out_adjacent)
{
    if (!b || !out_entry || !out_adjacent || floor < 0 || floor >= b->height) return 0;
    
    /* Try all entries on this floor */
    for (int y = 0; y < b->depth; y++) {
        for (int x = 0; x < b->width; x++) {
            if (building_get_cell(b, x, y, floor) == CELL_ENTRY) {
                /* Check if this entry has walkable neighbors */
                Position entry = {x, y, floor};
                Position neighbors[10];
                int neighbor_count = robot_generate_neighbors(b, entry, neighbors);
                if (neighbor_count > 0) {
                    *out_entry = entry;
                    *out_adjacent = neighbors[0];
                    return 1;
                }
            }
        }
    }
    return 0; /* No usable entry found */
}

/* Helper to record a step in trace with sensor data from building's pre-computed grid */
static void record_step(AlgorithmTrace *trace, Building *orig, Robot *robot, int time, int x, int y, int z, int fed, const char *action)
{
    if (!trace) return;
    SensorReading sr = building_get_sensor(orig, x, y, z);
    trace_add_step(trace, time, x, y, z, sr.heat_signal, sr.co2_signal, fed, robot ? robot->has_food : 1, action);
}

/* Core algorithm: GA survivor-seeking or A* coverage on a building copy 
 * Now with food stock management: robot starts with 1 food, must refill at entry after feeding */
static int run_algorithm_on_copy_with_trace(Building *orig, PlannerConfig *cfg, int use_ga, 
                                            SimulationStats *out_stats, Robot **out_robot, 
                                            uint8_t **out_visited, AlgorithmTrace *trace)
{
    if (!orig || !cfg || !out_stats || !out_robot || !out_visited) return 0;

    /* Deep copy building for algorithm isolation */
    Building *b = building_create(orig->width, orig->depth, orig->height, orig->num_survivors, orig->obstacle_ratio);
    if (!b) return 0;

    for (int z = 0; z < b->height; z++) {
        for (int y = 0; y < b->depth; y++) {
            for (int x = 0; x < b->width; x++) {
                b->grid[z][y][x] = orig->grid[z][y][x];
            }
        }
    }
    /* Copy sensor grid too */
    if (orig->sensors && b->sensors) {
        for (int z = 0; z < b->height; z++) {
            for (int y = 0; y < b->depth; y++) {
                for (int x = 0; x < b->width; x++) {
                    b->sensors[z][y][x] = orig->sensors[z][y][x];
                }
            }
        }
    }

    memset(out_stats, 0, sizeof(SimulationStats));
    out_stats->survivors_total = count_survivors(b);

    Robot *robot = robot_create();
    if (!robot) {
        building_destroy(b);
        return 0;
    }

    Position start;
    if (!find_entry(b, &start)) {
        robot_destroy(robot);
        building_destroy(b);
        return 0;
    }

    int total_cells = b->width * b->depth * b->height;
    uint8_t *visited = (uint8_t *)calloc((size_t)total_cells, sizeof(uint8_t));
    if (!visited) {
        robot_destroy(robot);
        building_destroy(b);
        return 0;
    }

    Path path;
    path_init(&path);

    robot_set_position(robot, start.x, start.y, start.z);
    robot_log_step(robot, start.x, start.y, start.z);
    out_stats->steps_taken = 1;
    out_stats->visited_cells += mark_visited(visited, b, start);
    
    /* Record initial position in trace: entering the building at an edge entry */
    robot->life_state = ROBOT_LIFE_INSIDE;
    robot->served_since_refill = 0;
    record_step(trace, orig, robot, out_stats->steps_taken, start.x, start.y, start.z, 0, "enter");
    printf("[LIFECYCLE] ENTER building at entry (%d,%d,%d) with 1 stock\n", start.x, start.y, start.z);

    if (use_ga) {
        /* GA: sensor-guided survivor-seeking on each floor
         * With food stock: feed one, refill, continue */
        
        /* Check if we start on a survivor position */
        if (is_on_survivor(robot, b)) {
            if (robot->has_food) {
                int prev_fed = out_stats->survivors_fed;
                feed_current_survivor(robot, b, &out_stats->survivors_fed);
                if (out_stats->survivors_fed > prev_fed) {
                    record_step(trace, orig, robot, out_stats->steps_taken, start.x, start.y, start.z, 
                               out_stats->survivors_fed, "feed");
                }
            }
        }

        int current_floor = robot->pos.z;

        while (current_floor >= 0 && out_stats->steps_taken < cfg->astar_max_steps) {
            /* Update sensors for current floor - gives proximity info */
            robot_update_sensors_current_floor(robot, b);
            
            /* Keep running GA while sensors detect survivors on this floor */
            while ((robot->sensors.heat_signal > 0 || robot->sensors.co2_signal > 0) &&
                   out_stats->steps_taken < cfg->astar_max_steps) {
                
                int fed_this_ga_run = 0;
                
                GAResult ga_result;
                memset(&ga_result, 0, sizeof(GAResult));
                if (ga_plan_survivors(b, cfg, robot->pos, &ga_result) && ga_result.best_path.length > 0) {
                    for (int i = 1; i < ga_result.best_path.length && out_stats->steps_taken < cfg->astar_max_steps; i++) {
                        Position step = ga_result.best_path.nodes[i];
                        robot_log_step(robot, step.x, step.y, step.z);
                        out_stats->steps_taken++;
                        out_stats->visited_cells += mark_visited(visited, b, step);
                        robot->pos = step;
                        
                        /* Check if robot stepped onto a survivor */
                        if (is_on_survivor(robot, b)) {
                            if (!robot->has_food) {
                                /* Need to refill first */
                                Position saved_pos = robot->pos;
                                int refill_steps = do_refill_trip(robot, b, orig, saved_pos, visited, 
                                                                  out_stats, trace, 
                                                                  cfg->astar_max_steps - out_stats->steps_taken);
                                if (refill_steps == 0) {
                                    /* Couldn't refill, record move and continue */
                                    record_step(trace, orig, robot, out_stats->steps_taken, step.x, step.y, step.z,
                                               out_stats->survivors_fed, "move");
                                    continue;
                                }
                                /* After refilling, robot is at a different position.
                                 * Break out of GA path to re-plan from new position */
                                break;
                            }
                            /* Now feed the survivor */
                            int prev_fed = out_stats->survivors_fed;
                            feed_current_survivor(robot, b, &out_stats->survivors_fed);
                            if (out_stats->survivors_fed > prev_fed) {
                                fed_this_ga_run = 1;
                                record_step(trace, orig, robot, out_stats->steps_taken, robot->pos.x, robot->pos.y, robot->pos.z,
                                           out_stats->survivors_fed, "feed");
                                
                                /* Immediately refill after feeding so we're always ready */
                                if (!robot->has_food) {
                                    Position saved_pos = robot->pos;
                                    do_refill_trip(robot, b, orig, saved_pos, visited, 
                                                  out_stats, trace, 
                                                  cfg->astar_max_steps - out_stats->steps_taken);
                                }
                                
                                /* After feeding (and possible refill), break out and re-plan with GA
                                 * Robot may be at a different position after refilling */
                                break;
                            } else {
                                record_step(trace, orig, robot, out_stats->steps_taken, robot->pos.x, robot->pos.y, robot->pos.z,
                                           out_stats->survivors_fed, "move");
                            }
                        } else {
                            record_step(trace, orig, robot, out_stats->steps_taken, step.x, step.y, step.z,
                                       out_stats->survivors_fed, "move");
                        }
                    }
                    path_free(&ga_result.best_path);
                    
                    /* Update sensors after GA path - survivors may have been fed */
                    robot_update_sensors_current_floor(robot, b);
                    
                    /* If we completed GA path without feeding, exit inner loop to try descent */
                    if (!fed_this_ga_run) {
                        break;
                    }
                } else {
                    /* GA couldn't generate a path - break inner loop */
                    break;
                }
            }
            /* No sensor signal or no path = no more reachable survivors on this floor */

            /* On last floor (floor 0), we're done - exit outer loop */
            if (current_floor == 0) {
                break;
            }

            /* Attempt descent to next floor */
            if (out_stats->steps_taken + 2 < cfg->astar_max_steps) {
                Position descent_point;
                if (find_descent_point(b, robot->pos, &descent_point)) {
                    path_reset(&path);
                    if (astar_search(b, robot->pos, descent_point, &path)) {
                        for (int i = 1; i < path.length && out_stats->steps_taken < cfg->astar_max_steps; i++) {
                            robot_log_step(robot, path.nodes[i].x, path.nodes[i].y, path.nodes[i].z);
                            out_stats->steps_taken++;
                            out_stats->visited_cells += mark_visited(visited, b, path.nodes[i]);
                            record_step(trace, orig, robot, out_stats->steps_taken, path.nodes[i].x, path.nodes[i].y, path.nodes[i].z,
                                       out_stats->survivors_fed, "move");
                        }
                        robot->pos = descent_point;

                        /* Descend through hole or entry - ONLY after successfully reaching descent_point */
                        CellType at_descent = building_get_cell(b, descent_point.x, descent_point.y, descent_point.z);
                        if (at_descent == CELL_HOLE_DESC || at_descent == CELL_HOLE_ASC) {
                            Position below = descent_point;
                            below.z--;
                            if (below.z >= 0) {
                                robot_log_step(robot, below.x, below.y, below.z);
                                out_stats->steps_taken++;
                                out_stats->visited_cells += mark_visited(visited, b, below);
                                record_step(trace, orig, robot, out_stats->steps_taken, below.x, below.y, below.z,
                                           out_stats->survivors_fed, "descend_hole");
                                robot->pos = below;
                                current_floor--;
                            }
                        } else if (at_descent == CELL_ENTRY && current_floor > 0) {
                            Position entry_below, adjacent_cell;
                            if (find_usable_entry_on_floor(b, current_floor - 1, &entry_below, &adjacent_cell)) {
                                robot_log_step(robot, entry_below.x, entry_below.y, entry_below.z);
                                out_stats->steps_taken++;
                                out_stats->visited_cells += mark_visited(visited, b, entry_below);
                                /* Refill at entry during descent */
                                robot->has_food = 1;
                                record_step(trace, orig, robot, out_stats->steps_taken, entry_below.x, entry_below.y, entry_below.z,
                                           out_stats->survivors_fed, "descend_entry");
                                robot_log_step(robot, adjacent_cell.x, adjacent_cell.y, adjacent_cell.z);
                                out_stats->steps_taken++;
                                out_stats->visited_cells += mark_visited(visited, b, adjacent_cell);
                                record_step(trace, orig, robot, out_stats->steps_taken, adjacent_cell.x, adjacent_cell.y, adjacent_cell.z,
                                           out_stats->survivors_fed, "move");
                                robot->pos = adjacent_cell;
                                current_floor--;
                            } else {
                                break;
                            }
                        }
                    } else {
                        /* A* failed to reach descent point - cannot descend */
                        break;
                    }
                } else {
                    break;
                }
            } else {
                break;
            }
        }

        out_stats->unreachable_survivors = out_stats->survivors_total - out_stats->survivors_fed;
    } else {
        /* A*: exhaustive coverage on current floor, then descend using holes/entries
         * With food stock management */
        int current_floor = robot->pos.z;

        while (current_floor >= 0 && out_stats->steps_taken < cfg->astar_max_steps) {
            /* Coverage plan for this floor */
            if (astar_coverage_plan(b, robot->pos, cfg->astar_max_steps - out_stats->steps_taken, &path)) {
                for (int i = 1; i < path.length && out_stats->steps_taken < cfg->astar_max_steps; i++) {
                    Position step = path.nodes[i];
                    robot_log_step(robot, step.x, step.y, step.z);
                    out_stats->steps_taken++;
                    out_stats->visited_cells += mark_visited(visited, b, step);
                    robot->pos = step;
                    
                    /* Check if robot stepped onto a survivor */
                    if (is_on_survivor(robot, b)) {
                        if (!robot->has_food) {
                            /* Need to refill first - save current position */
                            Position saved_pos = robot->pos;
                            int refill_steps = do_refill_trip(robot, b, orig, saved_pos, visited, 
                                                              out_stats, trace, 
                                                              cfg->astar_max_steps - out_stats->steps_taken);
                            if (refill_steps == 0) {
                                /* Couldn't refill, just record move */
                                record_step(trace, orig, robot, out_stats->steps_taken, step.x, step.y, step.z,
                                           out_stats->survivors_fed, "move");
                                continue;
                            }
                            /* After refilling, robot is at a different position.
                             * Break out to recalculate coverage from new position */
                            break;
                        }
                        /* Now feed the survivor */
                        int prev_fed = out_stats->survivors_fed;
                        feed_current_survivor(robot, b, &out_stats->survivors_fed);
                        const char *action = (out_stats->survivors_fed > prev_fed) ? "feed" : "move";
                        record_step(trace, orig, robot, out_stats->steps_taken, robot->pos.x, robot->pos.y, robot->pos.z,
                                   out_stats->survivors_fed, action);
                        
                        /* Immediately refill after feeding so we're always ready */
                        if (!robot->has_food && out_stats->survivors_fed > prev_fed) {
                            Position saved_pos = robot->pos;
                            do_refill_trip(robot, b, orig, saved_pos, visited, 
                                          out_stats, trace, 
                                          cfg->astar_max_steps - out_stats->steps_taken);
                            /* After refilling, robot is at a different position.
                             * Break out to recalculate coverage from new position */
                            break;
                        }
                    } else {
                        record_step(trace, orig, robot, out_stats->steps_taken, step.x, step.y, step.z,
                                   out_stats->survivors_fed, "move");
                    }
                }
            }

            /* Try to descend */
            if (current_floor > 0 && out_stats->steps_taken + 2 < cfg->astar_max_steps) {
                Position descent_point;
                if (find_descent_point(b, robot->pos, &descent_point)) {
                    path_reset(&path);
                    if (astar_search(b, robot->pos, descent_point, &path)) {
                        for (int i = 1; i < path.length && out_stats->steps_taken < cfg->astar_max_steps; i++) {
                            robot_log_step(robot, path.nodes[i].x, path.nodes[i].y, path.nodes[i].z);
                            out_stats->steps_taken++;
                            out_stats->visited_cells += mark_visited(visited, b, path.nodes[i]);
                            record_step(trace, orig, robot, out_stats->steps_taken, path.nodes[i].x, path.nodes[i].y, path.nodes[i].z,
                                       out_stats->survivors_fed, "move");
                        }
                        robot->pos = descent_point;

                        /* Descend through hole or entry - ONLY after successfully reaching descent_point */
                        CellType at_descent = building_get_cell(b, descent_point.x, descent_point.y, descent_point.z);
                        if (at_descent == CELL_HOLE_DESC || at_descent == CELL_HOLE_ASC) {
                            Position below = descent_point;
                            below.z--;
                            if (below.z >= 0) {
                                robot_log_step(robot, below.x, below.y, below.z);
                                out_stats->steps_taken++;
                                out_stats->visited_cells += mark_visited(visited, b, below);
                                record_step(trace, orig, robot, out_stats->steps_taken, below.x, below.y, below.z,
                                           out_stats->survivors_fed, "descend_hole");
                                robot->pos = below;
                                current_floor--;
                            }
                        } else if (at_descent == CELL_ENTRY && current_floor > 0) {
                            Position entry_below, adjacent_cell;
                            if (find_usable_entry_on_floor(b, current_floor - 1, &entry_below, &adjacent_cell)) {
                                robot_log_step(robot, entry_below.x, entry_below.y, entry_below.z);
                                out_stats->steps_taken++;
                                out_stats->visited_cells += mark_visited(visited, b, entry_below);
                                /* Refill at entry during descent */
                                robot->has_food = 1;
                                record_step(trace, orig, robot, out_stats->steps_taken, entry_below.x, entry_below.y, entry_below.z,
                                           out_stats->survivors_fed, "descend_entry");
                                robot_log_step(robot, adjacent_cell.x, adjacent_cell.y, adjacent_cell.z);
                                out_stats->steps_taken++;
                                out_stats->visited_cells += mark_visited(visited, b, adjacent_cell);
                                record_step(trace, orig, robot, out_stats->steps_taken, adjacent_cell.x, adjacent_cell.y, adjacent_cell.z,
                                           out_stats->survivors_fed, "move");
                                robot->pos = adjacent_cell;
                                current_floor--;
                            } else {
                                break;
                            }
                        }
                    } else {
                        /* A* failed to reach descent point - cannot descend */
                        break;
                    }
                } else {
                    break;
                }
            } else {
                break;
            }
        }

        out_stats->unreachable_survivors = out_stats->survivors_total - out_stats->survivors_fed;
    }

    path_free(&path);
    /* Return robot and visited data to caller for output grid printing */
    *out_robot = robot;
    *out_visited = visited;
    building_destroy(b);

    return 1;
}

/* Wrapper for backwards compatibility */
static int run_algorithm_on_copy(Building *orig, PlannerConfig *cfg, int use_ga, SimulationStats *out_stats, Robot **out_robot, uint8_t **out_visited)
{
    return run_algorithm_on_copy_with_trace(orig, cfg, use_ga, out_stats, out_robot, out_visited, NULL);
}

int run_simulation(Building *b, PlannerConfig *cfg, SimulationStats *out_stats)
{
    /* Default: run A* only for backwards compatibility */
    Robot *unused_robot = NULL;
    uint8_t *unused_visited = NULL;
    int result = run_algorithm_on_copy(b, cfg, 0, out_stats, &unused_robot, &unused_visited);
    if (unused_robot) robot_destroy(unused_robot);
    if (unused_visited) free(unused_visited);
    return result;
}

int run_algorithm_comparison(Building *b, PlannerConfig *cfg, SimulationComparison *out_cmp)
{
    if (!b || !cfg || !out_cmp) return 0;

    memset(out_cmp, 0, sizeof(SimulationComparison));
    
    /* Initialize traces */
    trace_init(&out_cmp->astar_trace);
    trace_init(&out_cmp->ga_trace);
    
    /* Determine which algorithms to run based on user choice:
     * 0 = A* only, 1 = GA only, 2 = Both */
    int run_astar = (cfg->algorithm_choice == 0 || cfg->algorithm_choice == 2);
    int run_ga = (cfg->algorithm_choice == 1 || cfg->algorithm_choice == 2);

    printf("\n╔════════════════════════════════════════════════╗\n");
    printf("║     RUNNING SINGLE-ROBOT SIMULATION           ║\n");
    printf("╠════════════════════════════════════════════════╣\n");
    printf("║   Algorithm: %s                              ║\n",
           cfg->algorithm_choice == 0 ? "A* Only" : 
           (cfg->algorithm_choice == 1 ? "GA Only" : "Both (A* & GA)"));
    printf("╚════════════════════════════════════════════════╝\n\n");

    if (run_astar) {
        printf("Running A* (exhaustive coverage)...\n");
        double t0 = now_ms();
        if (!run_algorithm_on_copy_with_trace(b, cfg, 0, &out_cmp->astar_stats, &out_cmp->astar_robot, &out_cmp->astar_visited, &out_cmp->astar_trace)) {
            printf("A* run failed.\n");
            if (!run_ga) return 0;  /* Only fail if this was the only algorithm */
        } else {
            double t1 = now_ms();
            out_cmp->astar_stats.runtime_ms = t1 - t0;
            out_cmp->astar_stats.steps_makespan = out_cmp->astar_stats.steps_taken;
            out_cmp->astar_stats.steps_sum = out_cmp->astar_stats.steps_taken;
            out_cmp->astar_stats.walkable_cells = count_walkable_cells(b);
            out_cmp->astar_stats.coverage_ratio = (out_cmp->astar_stats.walkable_cells > 0)
                ? ((double)out_cmp->astar_stats.visited_cells / (double)out_cmp->astar_stats.walkable_cells)
                : 0.0;
            printf("A* complete.\n\n");
        }
    }

    if (run_ga) {
        printf("Running GA (survivor-seeking)...\n");
        double t0 = now_ms();
        if (!run_algorithm_on_copy_with_trace(b, cfg, 1, &out_cmp->ga_stats, &out_cmp->ga_robot, &out_cmp->ga_visited, &out_cmp->ga_trace)) {
            printf("GA run failed.\n");
            if (!run_astar) return 0;  /* Only fail if this was the only algorithm */
        } else {
            double t1 = now_ms();
            out_cmp->ga_stats.runtime_ms = t1 - t0;
            out_cmp->ga_stats.steps_makespan = out_cmp->ga_stats.steps_taken;
            out_cmp->ga_stats.steps_sum = out_cmp->ga_stats.steps_taken;
            out_cmp->ga_stats.walkable_cells = count_walkable_cells(b);
            out_cmp->ga_stats.coverage_ratio = (out_cmp->ga_stats.walkable_cells > 0)
                ? ((double)out_cmp->ga_stats.visited_cells / (double)out_cmp->ga_stats.walkable_cells)
                : 0.0;
            printf("GA complete.\n\n");
        }
    }

    return 1;
}

void cleanup_comparison(SimulationComparison *cmp, Building *b)
{
    if (!cmp || !b) return;
    if (cmp->astar_robot) robot_destroy(cmp->astar_robot);
    if (cmp->ga_robot) robot_destroy(cmp->ga_robot);
    if (cmp->astar_visited) free(cmp->astar_visited);
    if (cmp->ga_visited) free(cmp->ga_visited);
    trace_free(&cmp->astar_trace);
    trace_free(&cmp->ga_trace);
}

/* Print step-by-step trace with time and sensor readings */
void print_algorithm_trace(const char *algo_name, AlgorithmTrace *trace)
{
    if (!trace || !trace->steps || trace->step_count == 0) {
        printf("No trace data available for %s\n", algo_name);
        return;
    }
    
    printf("\n╔════════════════════════════════════════════════════════════════════════════════╗\n");
    printf("║  STEP-BY-STEP TRACE: %-55s  ║\n", algo_name);
    printf("╠════════════════════════════════════════════════════════════════════════════════╣\n");
    printf("║  Time │ Position (X,Y,Z) │ Heat │  CO2 │ Fed │ Stock │ Action               ║\n");
    printf("╠═══════╪══════════════════╪══════╪══════╪═════╪═══════╪══════════════════════╣\n");
    
    /* Print first N and last N steps to avoid too much output */
    int max_display = 50;  /* Show first 25 and last 25 if more than 50 steps */
    int show_all = (trace->step_count <= max_display);
    
    int first_half = show_all ? trace->step_count : 25;
    int second_start = show_all ? trace->step_count : (trace->step_count - 25);
    
    for (int i = 0; i < first_half; i++) {
        StepRecord *s = &trace->steps[i];
        printf("║ %5d │    (%2d,%2d,%2d)    │ %4d │ %4d │ %3d │   %d   │ %-20s ║\n",
               s->time_step, s->x, s->y, s->z, s->heat_signal, s->co2_signal, 
               s->survivors_fed, s->food_stock, s->action);
    }
    
    if (!show_all) {
        printf("║  ...  │       ...        │  ... │  ... │ ... │  ...  │ ...                  ║\n");
        printf("║       │  (%d steps omitted)                                               ║\n", 
               second_start - first_half);
        
        for (int i = second_start; i < trace->step_count; i++) {
            StepRecord *s = &trace->steps[i];
            printf("║ %5d │    (%2d,%2d,%2d)    │ %4d │ %4d │ %3d │   %d   │ %-20s ║\n",
                   s->time_step, s->x, s->y, s->z, s->heat_signal, s->co2_signal, 
                   s->survivors_fed, s->food_stock, s->action);
        }
    }
    
    printf("╚════════════════════════════════════════════════════════════════════════════════╝\n");
    printf("Total steps: %d\n\n", trace->step_count);
}

/* ============ Multi-Robot Simulation ============ */

/* Helper: Reconstruct Building from shared memory for worker processes */
static Building* building_from_shm(IPCContext *ctx)
{
    if (!ctx || !ctx->shm) return NULL;
    
    /* Create building with dimensions from shared memory (survivors/obstacles are dummy values) */
    Building *b = building_create(ctx->shm->width, ctx->shm->depth, ctx->shm->height, 0, 0);
    if (!b) return NULL;
    
    /* Copy cells from shared memory */
    for (int z = 0; z < ctx->shm->height; z++) {
        for (int y = 0; y < ctx->shm->depth; y++) {
            for (int x = 0; x < ctx->shm->width; x++) {
                int idx = z * (ctx->shm->width * ctx->shm->depth) + y * ctx->shm->width + x;
                building_set_cell(b, x, y, z, ctx->shm->cells[idx]);
            }
        }
    }
    
    return b;
}

/* ============ Multi-Robot Helper Functions ============ */

/* Forward declarations */
static int pool_navigate_to_floor(IPCContext *ctx, Building *b, Robot *robot, int robot_id,
                                   int target_floor, int *survivors_fed, int *steps_used, int max_steps);
static int pool_navigate_to_entry_and_refill(IPCContext *ctx, Building *b, Robot *robot, int robot_id,
                                              int current_floor, int *steps_used, int max_steps);

/* Navigate robot to target position step by step (no teleportation)
 * Returns steps used, updates robot position, marks visited cells
 * Handles cell locking for multi-robot coordination */
static int pool_navigate_to(IPCContext *ctx, Robot *robot, Building *b, int robot_id,
                            Position target, int max_steps, int *survivors_fed)
{
    Path nav_path;
    path_init(&nav_path);
    int steps_used = 0;
    
    if (!astar_search(b, robot->pos, target, &nav_path)) {
        path_free(&nav_path);
        return 0;  /* No path found */
    }
    
    /* Follow path step by step */
    for (int i = 1; i < nav_path.length && steps_used < max_steps; i++) {
        Position step = nav_path.nodes[i];

        /* Try to acquire the cell */
        if (!try_acquire_cell_with_retries(ctx, step.x, step.y, step.z, robot_id, 5, 20000)) {
            path_free(&nav_path);
            return steps_used;  /* Blocked */
        }
        
        /* Move to cell */
        int old_x = robot->pos.x, old_y = robot->pos.y, old_z = robot->pos.z;
        cell_release(ctx, robot->pos.x, robot->pos.y, robot->pos.z, robot_id);
        robot->pos = step;
        robot_update_position(ctx, robot_id, step.x, step.y, step.z);
        shm_mark_visited(ctx, step.x, step.y, step.z);
        MOVE_PRINT(robot_id, old_x, old_y, old_z, step.x, step.y, step.z, "navigate");
        
        /* Check if stepping onto entry - refill food */
        CellType step_cell = building_get_cell(b, step.x, step.y, step.z);
        if (step_cell == CELL_ENTRY) {
            robot->life_state = ROBOT_LIFE_OUTSIDE;
            robot->has_food = 1;  /* Proper refill at entry (one stock) */
            robot->served_since_refill = 0;
            robot->life_state = ROBOT_LIFE_INSIDE;
        }
        
        /* Check for survivor while moving */
        int cell_idx = step.z * (ctx->shm->width * ctx->shm->depth) +
                       step.y * ctx->shm->width + step.x;
        if (ctx->shm->cells[cell_idx] == CELL_SURVIVOR && robot->has_food && !robot->served_since_refill) {
            int surv_idx = survivor_find_at_position(ctx, step.x, step.y, step.z);
            if (surv_idx >= 0 && !survivor_is_fed(ctx, surv_idx)) {
                /* Use return value to prevent race condition - only consume food if we actually fed */
                if (survivor_mark_fed(ctx, surv_idx, robot_id)) {
                    robot->has_food = 0;
                    robot->served_since_refill = 1;
                    (*survivors_fed)++;
                    shm_decrement_floor_survivors(ctx, step.z);
                    msg_send_event(ctx, MSG_TYPE_SURVIVOR_FED, step.x, step.y, step.z, surv_idx);
                    printf("[R%d] FED survivor #%d at (%d,%d,%d) while navigating - Total: %d\n",
                           robot_id, surv_idx, step.x, step.y, step.z, *survivors_fed);
                    /* Robot no longer has food - will need to refill at next entry */
                }
            }
        }
        
        robot_record_step(ctx, robot_id, steps_used, step.x, step.y, step.z,
                         0, 0, *survivors_fed, robot->has_food, "navigate");
        steps_used++;
    }
    
    path_free(&nav_path);
    return steps_used;
}

/* Descend one floor through a hole - returns 1 if successful */
static int pool_descend_one_floor(IPCContext *ctx, Robot *robot, Building *b, int robot_id,
                                  int *current_floor, int *survivors_fed, int *steps_taken, int max_steps)
{
    if (*current_floor <= 0) return 0;
    
    /* Find descent point */
    Position descent_point;
    if (!find_descent_point(b, robot->pos, &descent_point)) {
        return 0;  /* No descent point on this floor */
    }
    
    /* Navigate to descent point */
    int nav_steps = pool_navigate_to(ctx, robot, b, robot_id, descent_point, max_steps, survivors_fed);
    *steps_taken += nav_steps;
    
    if (robot->pos.x != descent_point.x || robot->pos.y != descent_point.y || robot->pos.z != descent_point.z) {
        return 0;  /* Couldn't reach descent point */
    }
    
    /* Check what type of cell we're on */
    CellType at_pos = building_get_cell(b, robot->pos.x, robot->pos.y, robot->pos.z);
    
    if (at_pos == CELL_HOLE_DESC || at_pos == CELL_HOLE_ASC) {
        /* Descend through hole - just one floor */
        int old_z = robot->pos.z;
        Position below = robot->pos;
        below.z--;
        
        /* Check if below is walkable */
        CellType below_cell = building_get_cell(b, below.x, below.y, below.z);
        if (below_cell == CELL_OBSTACLE) {
            return 0;  /* Can't descend here */
        }
        
        shm_release_floor(ctx, *current_floor);
        cell_release(ctx, robot->pos.x, robot->pos.y, robot->pos.z, robot_id);
        robot->pos = below;
        *current_floor = below.z;
        shm_claim_floor(ctx, *current_floor);
        robot_update_position(ctx, robot_id, below.x, below.y, below.z);
        shm_mark_visited(ctx, below.x, below.y, below.z);
        robot_record_step(ctx, robot_id, *steps_taken, below.x, below.y, below.z,
                         0, 0, *survivors_fed, robot->has_food, "descend_hole");
        MOVE_PRINT(robot_id, robot->pos.x, robot->pos.y, old_z, below.x, below.y, below.z, "descend_hole");
        (*steps_taken)++;
        return 1;
    } else if (at_pos == CELL_ENTRY) {
        /* Descend through entry - find entry on floor below */
        Position entry_below, adjacent_cell;
        if (find_usable_entry_on_floor(b, *current_floor - 1, &entry_below, &adjacent_cell)) {
            int old_z = robot->pos.z;
            shm_release_floor(ctx, *current_floor);
            cell_release(ctx, robot->pos.x, robot->pos.y, robot->pos.z, robot_id);
            robot->pos = entry_below;
            *current_floor = entry_below.z;
            robot->has_food = 1;  /* Refill at entry */
            shm_claim_floor(ctx, *current_floor);
            robot_update_position(ctx, robot_id, entry_below.x, entry_below.y, entry_below.z);
            shm_mark_visited(ctx, entry_below.x, entry_below.y, entry_below.z);
            robot_record_step(ctx, robot_id, *steps_taken, entry_below.x, entry_below.y, entry_below.z,
                             0, 0, *survivors_fed, robot->has_food, "descend_entry");
            MOVE_PRINT(robot_id, robot->pos.x, robot->pos.y, old_z, entry_below.x, entry_below.y, entry_below.z, "descend_entry");
            (*steps_taken)++;
            
            /* Move to adjacent walkable cell */
            if (robot_cell_is_walkable(b, adjacent_cell.x, adjacent_cell.y, adjacent_cell.z)) {
                int old_x = robot->pos.x, old_y = robot->pos.y;
                robot->pos = adjacent_cell;
                robot_update_position(ctx, robot_id, adjacent_cell.x, adjacent_cell.y, adjacent_cell.z);
                shm_mark_visited(ctx, adjacent_cell.x, adjacent_cell.y, adjacent_cell.z);
                robot_record_step(ctx, robot_id, *steps_taken, adjacent_cell.x, adjacent_cell.y, adjacent_cell.z,
                                 0, 0, *survivors_fed, robot->has_food, "move");
                MOVE_PRINT(robot_id, old_x, old_y, *current_floor, adjacent_cell.x, adjacent_cell.y, adjacent_cell.z, "entry_adj");
                (*steps_taken)++;
            }
            return 1;
        }
    }
    
    return 0;
}

/* Navigate robot to entry and refill food - returns steps used */
static int pool_refill_food(IPCContext *ctx, Robot *robot, Building *b, int robot_id,
                            int *current_floor, int *survivors_fed, int max_steps)
{
    int steps_used = 0;
    
    /* Find nearest entry on current floor */
    Position entry;
    if (find_nearest_entry_on_floor(b, robot->pos, &entry)) {
        /* Navigate to entry */
        int nav_steps = pool_navigate_to(ctx, robot, b, robot_id, entry, max_steps, survivors_fed);
        steps_used += nav_steps;
        
        /* Check if we reached the entry */
        if (robot->pos.x == entry.x && robot->pos.y == entry.y && robot->pos.z == entry.z) {
            robot->life_state = ROBOT_LIFE_OUTSIDE;
            printf("[R%d] EXIT building at entry (%d,%d,%d)\n", robot_id, entry.x, entry.y, entry.z);
            robot->has_food = 1;
            robot->served_since_refill = 0;
            printf("[R%d] REFILLED food at entry (%d,%d,%d)\n", robot_id, entry.x, entry.y, entry.z);
            robot->life_state = ROBOT_LIFE_INSIDE;
            printf("[R%d] RE-ENTER building from entry (%d,%d,%d)\n", robot_id, entry.x, entry.y, entry.z);
            return steps_used;
        }
    }
    
    /* If no entry on current floor, try descending to find one */
    while (*current_floor > 0 && steps_used < max_steps) {
        int desc_result = pool_descend_one_floor(ctx, robot, b, robot_id, current_floor, 
                                                  survivors_fed, &steps_used, max_steps - steps_used);
        if (!desc_result) break;
        
        /* Check for entry on new floor */
        if (find_nearest_entry_on_floor(b, robot->pos, &entry)) {
            int nav_steps = pool_navigate_to(ctx, robot, b, robot_id, entry, max_steps - steps_used, survivors_fed);
            steps_used += nav_steps;
            
            if (robot->pos.x == entry.x && robot->pos.y == entry.y && robot->pos.z == entry.z) {
                robot->life_state = ROBOT_LIFE_OUTSIDE;
                printf("[R%d] EXIT building at entry (%d,%d,%d)\n", robot_id, entry.x, entry.y, entry.z);
                robot->has_food = 1;
                robot->served_since_refill = 0;
                printf("[R%d] REFILLED food at entry (%d,%d,%d)\n", robot_id, entry.x, entry.y, entry.z);
                robot->life_state = ROBOT_LIFE_INSIDE;
                printf("[R%d] RE-ENTER building from entry (%d,%d,%d)\n", robot_id, entry.x, entry.y, entry.z);
                return steps_used;
            }
        }
    }
    
    /* Fallback: auto-refill if we can't reach an entry */
    robot->life_state = ROBOT_LIFE_OUTSIDE;
    robot->has_food = 1;
    robot->served_since_refill = 0;
    robot->life_state = ROBOT_LIFE_INSIDE;
    printf("[R%d] FALLBACK auto-refill (couldn't reach entry)\n", robot_id);
    return steps_used;
}

/* Navigate robot to a target floor using holes/entries (no teleportation)
 * Returns 1 if reached target floor, 0 if navigation failed
 * Uses pool_descend_one_floor for descending and proper entry navigation for ascending */
static int pool_navigate_to_floor(IPCContext *ctx, Building *b, Robot *robot, int robot_id,
                                   int target_floor, int *survivors_fed, int *steps_used, int max_steps)
{
    int current_floor = robot->pos.z;
    *steps_used = 0;
    
    if (target_floor == current_floor) {
        return 1;  /* Already on target floor */
    }
    
    if (target_floor < current_floor) {
        /* Descending - use holes/entries */
        while (robot->pos.z > target_floor && *steps_used < max_steps) {
            int local_floor = robot->pos.z;
            int desc_result = pool_descend_one_floor(ctx, robot, b, robot_id, 
                                                      &local_floor, survivors_fed, 
                                                      steps_used, max_steps - *steps_used);
            if (!desc_result) {
                /* Couldn't descend further */
                return (robot->pos.z == target_floor) ? 1 : 0;
            }
        }
        return (robot->pos.z == target_floor) ? 1 : 0;
    } else {
        /* Ascending - need to find entries that span floors */
        /* For simplicity, find an entry on current floor and use it to reach ground,
         * then find entry system to ascend (buildings typically have entries on each floor) */
        while (robot->pos.z < target_floor && *steps_used < max_steps) {
            /* Find an entry or ascending hole on current floor */
            Position ascent_point;
            int found_ascent = 0;
            
            /* Search for HOLE_ASC (indicates we can ascend here) */
            for (int y = 0; y < b->depth && !found_ascent; y++) {
                for (int x = 0; x < b->width && !found_ascent; x++) {
                    CellType cell = building_get_cell(b, x, y, robot->pos.z);
                    if (cell == CELL_HOLE_ASC || cell == CELL_ENTRY) {
                        ascent_point.x = x;
                        ascent_point.y = y;
                        ascent_point.z = robot->pos.z;
                        found_ascent = 1;
                    }
                }
            }
            
            if (!found_ascent) {
                return 0;  /* No way to ascend from this floor */
            }
            
            /* Navigate to ascent point */
            int nav_steps = pool_navigate_to(ctx, robot, b, robot_id, ascent_point, 
                                              max_steps - *steps_used, survivors_fed);
            *steps_used += nav_steps;
            
            if (robot->pos.x != ascent_point.x || robot->pos.y != ascent_point.y) {
                return 0;  /* Couldn't reach ascent point */
            }
            
            /* Ascend one floor */
            CellType at_pos = building_get_cell(b, robot->pos.x, robot->pos.y, robot->pos.z);
            if (at_pos == CELL_HOLE_ASC) {
                Position above = robot->pos;
                above.z++;
                
                CellType above_cell = building_get_cell(b, above.x, above.y, above.z);
                if (above_cell != CELL_OBSTACLE) {
                    int old_z = robot->pos.z;
                    cell_release(ctx, robot->pos.x, robot->pos.y, robot->pos.z, robot_id);
                    robot->pos = above;
                    robot_update_position(ctx, robot_id, above.x, above.y, above.z);
                    shm_mark_visited(ctx, above.x, above.y, above.z);
                    robot_record_step(ctx, robot_id, *steps_used, above.x, above.y, above.z,
                                     0, 0, *survivors_fed, robot->has_food, "ascend");
                    MOVE_PRINT(robot_id, robot->pos.x, robot->pos.y, old_z, 
                               above.x, above.y, above.z, "ascend_hole");
                    (*steps_used)++;
                }
            } else if (at_pos == CELL_ENTRY) {
                /* Find entry on next floor up */
                Position entry_above, adjacent;
                if (find_usable_entry_on_floor(b, robot->pos.z + 1, &entry_above, &adjacent)) {
                    int old_z = robot->pos.z;
                    cell_release(ctx, robot->pos.x, robot->pos.y, robot->pos.z, robot_id);
                    robot->pos = entry_above;
                    robot->life_state = ROBOT_LIFE_OUTSIDE;
                    robot->has_food = 1;  /* Refill at entry (one stock) */
                    robot->served_since_refill = 0;
                    robot->life_state = ROBOT_LIFE_INSIDE;
                    robot_update_position(ctx, robot_id, entry_above.x, entry_above.y, entry_above.z);
                    shm_mark_visited(ctx, entry_above.x, entry_above.y, entry_above.z);
                    robot_record_step(ctx, robot_id, *steps_used, entry_above.x, entry_above.y, entry_above.z,
                                     0, 0, *survivors_fed, robot->has_food, "ascend_entry");
                    MOVE_PRINT(robot_id, robot->pos.x, robot->pos.y, old_z, 
                               entry_above.x, entry_above.y, entry_above.z, "ascend_entry");
                    (*steps_used)++;
                    
                    /* Move to adjacent walkable cell */
                    if (robot_cell_is_walkable(b, adjacent.x, adjacent.y, adjacent.z)) {
                        robot->pos = adjacent;
                        robot_update_position(ctx, robot_id, adjacent.x, adjacent.y, adjacent.z);
                        shm_mark_visited(ctx, adjacent.x, adjacent.y, adjacent.z);
                        (*steps_used)++;
                    }
                } else {
                    return 0;  /* No usable entry above */
                }
            }
        }
        return (robot->pos.z == target_floor) ? 1 : 0;
    }
}

/* Navigate to entry and refill food - returns 1 if successful */
static int pool_navigate_to_entry_and_refill(IPCContext *ctx, Building *b, Robot *robot, int robot_id,
                                              int current_floor, int *steps_used, int max_steps)
{
    *steps_used = 0;
    int survivors_fed_dummy = 0;  /* We don't track survivors during refill */
    (void)current_floor; /* currently unused - kept for future policy constraints */
    
    /* Find nearest entry on current floor */
    Position entry;
    if (find_nearest_entry_on_floor(b, robot->pos, &entry)) {
        /* Navigate to entry */
        int nav_steps = pool_navigate_to(ctx, robot, b, robot_id, entry, max_steps, &survivors_fed_dummy);
        *steps_used += nav_steps;
        
        /* Check if we reached the entry */
        if (robot->pos.x == entry.x && robot->pos.y == entry.y && robot->pos.z == entry.z) {
            robot->life_state = ROBOT_LIFE_OUTSIDE;
            printf("[R%d] EXIT building at entry (%d,%d,%d)\n", robot_id, entry.x, entry.y, entry.z);
            robot->has_food = 1;
            robot->served_since_refill = 0;
            printf("[R%d] REFILLED food at entry (%d,%d,%d)\n", robot_id, entry.x, entry.y, entry.z);
            robot->life_state = ROBOT_LIFE_INSIDE;
            printf("[R%d] RE-ENTER building from entry (%d,%d,%d)\n", robot_id, entry.x, entry.y, entry.z);
            return 1;
        }
    }
    
    /* If no entry on current floor, try descending to ground floor (floor 0 has entry) */
    if (robot->pos.z > 0) {
        int temp_floor = robot->pos.z;
        int nav_result = pool_navigate_to_floor(ctx, b, robot, robot_id, 0, &survivors_fed_dummy, 
                                                 steps_used, max_steps - *steps_used);
        if (nav_result && robot->pos.z == 0) {
            /* Now on ground floor, find entry */
            if (find_nearest_entry_on_floor(b, robot->pos, &entry)) {
                int nav_steps = pool_navigate_to(ctx, robot, b, robot_id, entry, 
                                                  max_steps - *steps_used, &survivors_fed_dummy);
                *steps_used += nav_steps;
                
                if (robot->pos.x == entry.x && robot->pos.y == entry.y && robot->pos.z == entry.z) {
                    robot->life_state = ROBOT_LIFE_OUTSIDE;
                    printf("[R%d] EXIT building at entry (%d,%d,%d)\n", robot_id, entry.x, entry.y, entry.z);
                    robot->has_food = 1;
                    robot->served_since_refill = 0;
                    printf("[R%d] REFILLED food at entry (%d,%d,%d) after descending\n", 
                           robot_id, entry.x, entry.y, entry.z);
                    robot->life_state = ROBOT_LIFE_INSIDE;
                    printf("[R%d] RE-ENTER building from entry (%d,%d,%d)\n", robot_id, entry.x, entry.y, entry.z);
                    return 1;
                }
            }
        }
    }
    
    return 0;  /* Couldn't reach an entry */
}

/* Robot task function - executed by pool workers
 * HYBRID A* COVERAGE: Uses A* coverage plan with shared visited tracking.
 * Robots dynamically claim floors and use shared visited to avoid duplication. */
static void robot_pool_task(IPCContext *ctx, void *arg, int worker_id)
{
    (void)arg;  /* Unused - all data comes from shared memory */
    
    if (!ctx || !ctx->shm) return;
    
    /* Get config from shared memory (safe after fork) */
    int use_ga = ctx->shm->use_ga;
    int max_steps = ctx->shm->astar_max_steps;
    int robot_id = worker_id;
    int num_robots = ctx->shm->num_robots;
    int quiet = 1;  /* Reduce noise in multi-robot mode */

    PlannerConfig cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.algorithm_choice = use_ga ? 1 : 0;
    cfg.astar_max_steps = max_steps;
    cfg.num_robots = num_robots;
    cfg.ga_population = ctx->shm->ga_population;
    cfg.ga_generations = ctx->shm->ga_generations;
    cfg.ga_mutation_rate = ctx->shm->ga_mutation_rate;
    cfg.ga_crossover_rate = ctx->shm->ga_crossover_rate;
    cfg.ga_elitism_rate = ctx->shm->ga_elitism_rate;
    cfg.ga_waypoints = ctx->shm->ga_waypoints;
    cfg.w1_survivors = ctx->shm->w1_survivors;
    cfg.w2_coverage = ctx->shm->w2_coverage;
    cfg.w3_length = ctx->shm->w3_length;
    cfg.w4_risk = ctx->shm->w4_risk;
    
    /* Reconstruct building from shared memory (each worker gets its own copy) */
    Building *local_building = building_from_shm(ctx);
    if (!local_building) {
        DEBUG_PRINT("[Robot %d] Failed to reconstruct building from shared memory\n", robot_id);
        return;
    }
    
    int top_floor = local_building->height - 1;
    int num_floors = local_building->height;
    
        DEBUG_PRINT("[Robot %d] Starting %s - %d floors, %d robots\n", 
            robot_id, use_ga ? "GA SENSOR EXPLORATION" : "A* COVERAGE", num_floors, num_robots);
    fflush(stdout);
    
    /* Create local robot instance */
    Robot *robot = robot_create();
    if (!robot) {
        DEBUG_PRINT("[Robot %d] Failed to create robot\n", robot_id);
        building_destroy(local_building);
        return;
    }
    
    /* Dynamic floor assignment: spread robots across floors */
    int assigned_floor;
    if (num_robots >= num_floors) {
        /* More robots than floors: multiple robots per floor */
        assigned_floor = top_floor - (robot_id % num_floors);
    } else {
        /* More floors than robots: each robot gets unique starting floor */
        assigned_floor = top_floor - robot_id;
    }
    if (assigned_floor < 0) assigned_floor = 0;
    
    /* Find entry point on assigned floor (or nearest floor with entry) */
    SharedPosition start = {0, 0, 0, 0};
    shm_lock(ctx);
    /* First try assigned floor */
    for (int y = 0; y < ctx->shm->depth && !start.valid; y++) {
        for (int x = 0; x < ctx->shm->width && !start.valid; x++) {
            int idx = assigned_floor * (ctx->shm->width * ctx->shm->depth) + y * ctx->shm->width + x;
            if (ctx->shm->cells[idx] == CELL_ENTRY) {
                start.x = x;
                start.y = y;
                start.z = assigned_floor;
                start.valid = 1;
            }
        }
    }
    /* If no entry on assigned floor, search from top */
    if (!start.valid) {
        for (int z = top_floor; z >= 0 && !start.valid; z--) {
            for (int y = 0; y < ctx->shm->depth && !start.valid; y++) {
                for (int x = 0; x < ctx->shm->width && !start.valid; x++) {
                    int idx = z * (ctx->shm->width * ctx->shm->depth) + y * ctx->shm->width + x;
                    if (ctx->shm->cells[idx] == CELL_ENTRY) {
                        start.x = x;
                        start.y = y;
                        start.z = z;
                        start.valid = 1;
                    }
                }
            }
        }
    }
    shm_unlock(ctx);
    
    if (!start.valid) {
        DEBUG_PRINT("[Robot %d] No entry found!\n", robot_id);
        robot_destroy(robot);
        building_destroy(local_building);
        return;
    }
    
    /* Initialize robot state */
    int survivors_fed = 0;
    int steps_taken = 0;
    int current_floor = start.z;
    
    DEBUG_PRINT("[Robot %d] Starting on floor %d (assigned: %d), entry at (%d,%d,%d)\n",
           robot_id, current_floor, assigned_floor, start.x, start.y, start.z);
    fflush(stdout);
    
    /* Set initial position */
    robot_set_position(robot, start.x, start.y, start.z);
    robot_update_position(ctx, robot_id, start.x, start.y, start.z);

    /* Entry implies a (re)fill and new stock */
    robot->has_food = 1;
    robot->served_since_refill = 0;
    
    /* Get initial sensor readings */
    int heat = shm_get_heat_signal(ctx, start.x, start.y, start.z);
    int co2 = shm_get_co2_signal(ctx, start.x, start.y, start.z);
    robot_record_step(ctx, robot_id, steps_taken, start.x, start.y, start.z,
                      heat, co2, survivors_fed, robot->has_food, "start");
    steps_taken++;
    
    /* Mark starting cell as visited in shared array */
    shm_mark_visited(ctx, start.x, start.y, start.z);
    
    /* Claim the starting floor */
    shm_claim_floor(ctx, current_floor);
    
    int stuck_count = 0;
    int max_stuck = 50;  /* Generous stuck threshold before forced descent */
    int skip_count = 0;  /* Count how many path cells we skipped (already visited) */
    int max_skips = 15;  /* After this many skips, check if better floor available */
    int floor_check_interval = 100;  /* Check for better floor every N steps */
    int steps_since_floor_check = 0;
    int floor_switch_cooldown = 0;  /* Cooldown to prevent oscillation between floors */
    int last_floor = current_floor;  /* Track last floor to prevent immediate switch back */
    
    /* Main robot loop */
    int loop_count = 0;
    int max_loop = max_steps * 10;  /* Safety limit - allow some overhead for floor transitions */
    int no_progress_count = 0;  /* Count iterations without making real moves */
    int max_no_progress = 200;  /* Stop if no progress for this many iterations */
    int last_step_count = 0;  /* Track last steps_taken for progress detection */
    
    Path coverage_path;
    path_init(&coverage_path);
    int path_index = 0;  /* Current position in coverage path */
    
    while (steps_taken < max_steps && current_floor >= 0 && loop_count < max_loop) {
        loop_count++;
        
        /* Decrease cooldown */
        if (floor_switch_cooldown > 0) floor_switch_cooldown--;
        
        /* Check for progress - if making actual steps, reset counter */
        if (steps_taken > last_step_count) {
            last_step_count = steps_taken;
            no_progress_count = 0;
        } else {
            no_progress_count++;
            if (no_progress_count >= max_no_progress) {
                /* No progress for too long - try to break out */
                path_reset(&coverage_path);
                path_index = 0;
                
                /* Use smart floor selection instead of just survivor-based */
                int best_floor = shm_get_best_floor(ctx, current_floor, num_floors);
                if (best_floor < 0) {
                    DEBUG_PRINT("[Robot %d] No more work after %d idle iterations, stopping.\n", 
                           robot_id, max_no_progress);
                    fflush(stdout);
                    break;
                }
                
                /* Need to change floor - descend properly through holes/entries */
                if (best_floor < current_floor) {
                    /* Descend to lower floor */
                    int desc_result = pool_descend_one_floor(ctx, robot, local_building, robot_id, 
                                                              &current_floor, &survivors_fed, &steps_taken,
                                                              max_steps - steps_taken);
                    if (desc_result) {
                        no_progress_count = 0;
                        continue;
                    }
                }
                /* If we can't descend or need to ascend, just regenerate path */
                no_progress_count = 0;
            }
        }
        
        /* Check for ALL_DONE message */
        if (msg_check_all_done(ctx)) {
            DEBUG_PRINT("[Robot %d] Received ALL_DONE. Stopping.\n", robot_id);
            break;
        }
        
        /* Check if all survivors are fed */
        shm_lock(ctx);
        int total_fed = ctx->shm->total_survivors_fed;
        int total_survivors = ctx->shm->num_survivors;
        shm_unlock(ctx);
        
        if (total_fed >= total_survivors) {
            DEBUG_PRINT("[Robot %d] All survivors fed! Stopping.\n", robot_id);
            break;
        }
        
        /* ===== PROACTIVE FLOOR CHECK: Switch floors if current is exhausted ===== */
        steps_since_floor_check++;
        if (steps_since_floor_check >= floor_check_interval && floor_switch_cooldown == 0) {
            steps_since_floor_check = 0;
            
            /* Check how many unvisited cells remain on current floor */
            int unvisited_here = shm_count_unvisited_on_floor(ctx, current_floor);
            
            /* If very few unvisited cells, look for a better floor */
            if (unvisited_here < 10) {
                int best_floor = shm_get_best_floor(ctx, current_floor, num_floors);
                
                /* Don't switch back to the floor we just came from (oscillation prevention) */
                if (best_floor >= 0 && best_floor != current_floor && best_floor != last_floor) {
                    DEBUG_PRINT("[Robot %d] Floor %d exhausted (only %d unvisited), switching to floor %d\n",
                           robot_id, current_floor, unvisited_here, best_floor);
                    
                    /* Release old floor, claim new floor */
                    shm_release_floor(ctx, current_floor);
                    shm_claim_floor(ctx, best_floor);
                    last_floor = current_floor;  /* Remember where we came from */
                    floor_switch_cooldown = 200;  /* Cooldown before allowing another switch */
                    
                    /* Navigate to new floor using proper hole/entry navigation */
                    int nav_steps = 0;
                    if (pool_navigate_to_floor(ctx, local_building, robot, robot_id, 
                                                best_floor, &survivors_fed, &nav_steps, 
                                                max_steps - steps_taken)) {
                        steps_taken += nav_steps;
                        current_floor = robot->pos.z;
                        DEBUG_PRINT("[Robot %d] Arrived at floor %d via navigation\n", robot_id, current_floor);
                    } else {
                        /* Navigation failed - revert floor claim */
                        DEBUG_PRINT("[Robot %d] Floor navigation failed, staying on floor %d\n", robot_id, current_floor);
                        shm_release_floor(ctx, best_floor);
                        shm_claim_floor(ctx, current_floor);
                        steps_taken += nav_steps;
                    }
                    
                    /* Reset path for new floor */
                    path_reset(&coverage_path);
                    path_index = 0;
                    skip_count = 0;
                    stuck_count = 0;
                    continue;
                }
            }
        }
        
        /* ===== PATH PHASE: Generate coverage/exploration plan for current floor ===== */
        
        /* Generate or continue coverage path for current floor */
        if (path_index >= coverage_path.length) {
            /* Need a new coverage path */
            path_reset(&coverage_path);
            path_index = 0;
            
            if (use_ga) {
                /* GA: evolve exploration paths guided by sensors + shared visited */
                if (ga_explore_sensors(ctx, local_building, &cfg, robot->pos,
                                       ctx->shm->shared_visited, &coverage_path)) {
                    if (!quiet) {
                        DEBUG_PRINT("[Robot %d] Generated GA exploration path with %d steps for floor %d\n",
                                   robot_id, coverage_path.length, current_floor);
                    }
                }
            } else {
                /* A*: systematic coverage plan */
                if (astar_coverage_plan(local_building, robot->pos, 
                                        max_steps - steps_taken, &coverage_path)) {
                    if (!quiet) {
                        DEBUG_PRINT("[Robot %d] Generated coverage path with %d steps for floor %d\n",
                                   robot_id, coverage_path.length, current_floor);
                    }
                }
            }

            if (coverage_path.length == 0) {
                /* No coverage path available - floor might be fully explored */
                if (!quiet) {
                    DEBUG_PRINT("[Robot %d] No coverage path for floor %d, checking for descent\n",
                           robot_id, current_floor);
                }
                
                /* Try to descend to next floor */
                if (current_floor > 0) {
                    Position descent_point;
                    if (find_descent_point(local_building, robot->pos, &descent_point)) {
                        /* Navigate to descent point using A* */
                        Path descent_path;
                        path_init(&descent_path);
                        
                        if (astar_search(local_building, robot->pos, descent_point, &descent_path)) {
                            /* Follow path to descent point */
                            for (int i = 1; i < descent_path.length && steps_taken < max_steps; i++) {
                                Position step = descent_path.nodes[i];

                                /* Try to acquire cell */
                                if (!try_acquire_cell_with_retries(ctx, step.x, step.y, step.z, robot_id, 5, 20000)) {
                                    stuck_count++;
                                    steps_taken++;
                                    break;
                                }
                                
                                cell_release(ctx, robot->pos.x, robot->pos.y, robot->pos.z, robot_id);
                                robot->pos = step;
                                robot_update_position(ctx, robot_id, step.x, step.y, step.z);
                                shm_mark_visited(ctx, step.x, step.y, step.z);
                                
                                /* Check if stepping onto entry - refill food */
                                CellType step_type = building_get_cell(local_building, step.x, step.y, step.z);
                                if (step_type == CELL_ENTRY) {
                                    robot->has_food = 1;  /* Proper refill at entry */
                                    robot->served_since_refill = 0;
                                }
                                
                                /* Check for survivor at this position */
                                int cell_idx = step.z * (ctx->shm->width * ctx->shm->depth) +
                                               step.y * ctx->shm->width + step.x;
                                if (ctx->shm->cells[cell_idx] == CELL_SURVIVOR) {
                                    int surv_idx = survivor_find_at_position(ctx, step.x, step.y, step.z);
                                    if (surv_idx >= 0 && !survivor_is_fed(ctx, surv_idx) && robot->has_food && !robot->served_since_refill) {
                                        /* Use return value to prevent race condition - only consume food if we actually fed */
                                        if (survivor_mark_fed(ctx, surv_idx, robot_id)) {
                                            robot->has_food = 0;
                                            robot->served_since_refill = 1;
                                            survivors_fed++;
                                            shm_decrement_floor_survivors(ctx, step.z);
                                            msg_send_event(ctx, MSG_TYPE_SURVIVOR_FED,
                                                          step.x, step.y, step.z, surv_idx);
                                            robot_record_step(ctx, robot_id, steps_taken, step.x, step.y, step.z,
                                                             0, 0, survivors_fed, robot->has_food, "feed");
                                            DEBUG_PRINT("[Robot %d] FED survivor at (%d,%d,%d)! Total: %d\n",
                                                   robot_id, step.x, step.y, step.z, survivors_fed);
                                            fflush(stdout);
                                            /* Robot no longer has food - will need to refill at next entry */
                                        }
                                    }
                                }
                                
                                robot_record_step(ctx, robot_id, steps_taken, step.x, step.y, step.z,
                                                 0, 0, survivors_fed, robot->has_food, "move_to_descent");
                                steps_taken++;
                            }
                            robot->pos = descent_point;

                            /* Now descend through hole or entry - ONLY after successfully reaching descent_point */
                            CellType at_descent = building_get_cell(local_building, 
                                                                    descent_point.x, descent_point.y, descent_point.z);
                            if (at_descent == CELL_HOLE_DESC || at_descent == CELL_HOLE_ASC) {
                                Position below = descent_point;
                                below.z--;
                                if (below.z >= 0) {
                                    /* Release old floor, claim new floor */
                                    shm_release_floor(ctx, current_floor);
                                    shm_claim_floor(ctx, below.z);
                                    
                                    cell_release(ctx, robot->pos.x, robot->pos.y, robot->pos.z, robot_id);
                                    robot->pos = below;
                                    current_floor = below.z;
                                    robot_update_position(ctx, robot_id, below.x, below.y, below.z);
                                    shm_mark_visited(ctx, below.x, below.y, below.z);
                                    robot_record_step(ctx, robot_id, steps_taken, below.x, below.y, below.z,
                                                     0, 0, survivors_fed, robot->has_food, "descend_hole");
                                    steps_taken++;
                                    DEBUG_PRINT("[Robot %d] Descended through hole to floor %d\n", robot_id, current_floor);
                                    fflush(stdout);
                                }
                            } else if (at_descent == CELL_ENTRY) {
                                /* Use entry to descend - also refill food */
                                Position entry_below, adjacent_cell;
                                if (find_usable_entry_on_floor(local_building, current_floor - 1, 
                                                              &entry_below, &adjacent_cell)) {
                                    /* Release old floor, claim new floor */
                                    shm_release_floor(ctx, current_floor);
                                    shm_claim_floor(ctx, entry_below.z);
                                    
                                    cell_release(ctx, robot->pos.x, robot->pos.y, robot->pos.z, robot_id);
                                    robot->pos = entry_below;
                                    current_floor = entry_below.z;
                                    robot->has_food = 1;  /* Refill at entry */
                                    robot_update_position(ctx, robot_id, entry_below.x, entry_below.y, entry_below.z);
                                    shm_mark_visited(ctx, entry_below.x, entry_below.y, entry_below.z);
                                    robot_record_step(ctx, robot_id, steps_taken, entry_below.x, entry_below.y, entry_below.z,
                                                     0, 0, survivors_fed, robot->has_food, "descend_entry");
                                    steps_taken++;
                                    
                                    /* Move to adjacent walkable cell */
                                    if (robot_cell_is_walkable(local_building, adjacent_cell.x, adjacent_cell.y, adjacent_cell.z)) {
                                        robot->pos = adjacent_cell;
                                        robot_update_position(ctx, robot_id, adjacent_cell.x, adjacent_cell.y, adjacent_cell.z);
                                        shm_mark_visited(ctx, adjacent_cell.x, adjacent_cell.y, adjacent_cell.z);
                                        robot_record_step(ctx, robot_id, steps_taken, adjacent_cell.x, adjacent_cell.y, adjacent_cell.z,
                                                         0, 0, survivors_fed, robot->has_food, "move");
                                        steps_taken++;
                                    }
                                    DEBUG_PRINT("[Robot %d] Descended through entry to floor %d (refilled food)\n", robot_id, current_floor);
                                    fflush(stdout);
                                }
                            }
                        }
                        path_free(&descent_path);
                        
                        stuck_count = 0;
                        continue;  /* Start new iteration with new floor */
                    } else {
                        /* No descent point found - use proper navigation */
                        shm_release_floor(ctx, current_floor);
                        int target_floor = current_floor - 1;
                        shm_claim_floor(ctx, target_floor);
                        int nav_steps = 0;
                        if (pool_navigate_to_floor(ctx, local_building, robot, robot_id, 
                                                    target_floor, &survivors_fed, &nav_steps, 
                                                    max_steps - steps_taken)) {
                            steps_taken += nav_steps;
                            current_floor = robot->pos.z;
                            DEBUG_PRINT("[Robot %d] Navigated to floor %d\n", robot_id, current_floor);
                        } else {
                            /* Navigation truly failed - revert */
                            shm_release_floor(ctx, target_floor);
                            shm_claim_floor(ctx, current_floor);
                            steps_taken += nav_steps;
                        }
                        fflush(stdout);
                        continue;
                    }
                } else {
                    /* On ground floor with no coverage path - check for better floor */
                    int best_floor = shm_get_best_floor(ctx, current_floor, num_floors);
                    if (best_floor >= 0 && best_floor != current_floor) {
                        /* There's work to do on another floor - use proper navigation */
                        shm_release_floor(ctx, current_floor);
                        shm_claim_floor(ctx, best_floor);
                        int nav_steps = 0;
                        if (pool_navigate_to_floor(ctx, local_building, robot, robot_id, 
                                                    best_floor, &survivors_fed, &nav_steps, 
                                                    max_steps - steps_taken)) {
                            steps_taken += nav_steps;
                            current_floor = robot->pos.z;
                            DEBUG_PRINT("[Robot %d] Navigated to floor %d\n", robot_id, current_floor);
                        } else {
                            /* Navigation truly failed - revert */
                            shm_release_floor(ctx, best_floor);
                            shm_claim_floor(ctx, current_floor);
                            steps_taken += nav_steps;
                        }
                        path_reset(&coverage_path);
                        path_index = 0;
                        continue;
                    }
                    DEBUG_PRINT("[Robot %d] All floors explored, stopping.\n", robot_id);
                    fflush(stdout);
                    break;
                }
            }
        }
        
        /* Follow coverage path step by step */
        if (path_index < coverage_path.length) {
            Position next_pos = coverage_path.nodes[path_index];
            path_index++;
            
            /* Check if this cell is already visited - we still walk through it, just track for later */
            int already_visited = shm_is_visited(ctx, next_pos.x, next_pos.y, next_pos.z);
            if (already_visited) {
                skip_count++;
            } else {
                skip_count = 0;  /* Reset skip count when we find unvisited cells */
            }
            
            /* If too many consecutive visited cells, check if we should change floors */
            if (skip_count >= max_skips && floor_switch_cooldown == 0) {
                skip_count = 0;
                
                /* Use the smarter floor selection - but don't go back to last floor */
                int best_floor = shm_get_best_floor(ctx, current_floor, num_floors);
                if (best_floor >= 0 && best_floor != current_floor && best_floor != last_floor) {
                    /* There's a better floor to work on - use proper navigation */
                    DEBUG_PRINT("[Robot %d] Too many visited cells, switching from floor %d to %d\n",
                           robot_id, current_floor, best_floor);
                    shm_release_floor(ctx, current_floor);
                    shm_claim_floor(ctx, best_floor);
                    last_floor = current_floor;
                    floor_switch_cooldown = 200;
                    
                    int nav_steps = 0;
                    if (pool_navigate_to_floor(ctx, local_building, robot, robot_id, 
                                                best_floor, &survivors_fed, &nav_steps, 
                                                max_steps - steps_taken)) {
                        steps_taken += nav_steps;
                        current_floor = robot->pos.z;
                    } else {
                        /* Navigation failed - revert */
                        shm_release_floor(ctx, best_floor);
                        shm_claim_floor(ctx, current_floor);
                        current_floor = robot->pos.z;
                        steps_taken += nav_steps;
                    }
                    path_reset(&coverage_path);
                    path_index = 0;
                    continue;
                } else if (best_floor < 0) {
                    /* No good floors - regenerate path for current floor */
                    path_reset(&coverage_path);
                    path_index = 0;
                    continue;
                }
                /* Otherwise keep exploring current floor */
            }
            
            /* Always try to move to the next cell in path (don't skip/teleport) */
            
            /* Try to acquire the cell */
            int cell_acquired = 0;
            Position move_target = next_pos;
            
            if (try_acquire_cell_with_retries(ctx, next_pos.x, next_pos.y, next_pos.z, robot_id, 3, 10000)) {
                cell_acquired = 1;
            } else {
                /* Cell blocked - try alternate neighbors to avoid collision */
                Position neighbors[10];
                int neighbor_count = robot_generate_neighbors(local_building, robot->pos, neighbors);
                
                /* Shuffle neighbors to randomize alternate direction */
                for (int i = neighbor_count - 1; i > 0; i--) {
                    int j = rand() % (i + 1);
                    Position tmp = neighbors[i];
                    neighbors[i] = neighbors[j];
                    neighbors[j] = tmp;
                }
                
                for (int n = 0; n < neighbor_count && !cell_acquired; n++) {
                    Position alt = neighbors[n];
                    /* Skip if same as blocked target */
                    if (alt.x == next_pos.x && alt.y == next_pos.y && alt.z == next_pos.z) continue;
                    
                    /* Try to acquire alternate cell */
                    if (try_acquire_cell_with_retries(ctx, alt.x, alt.y, alt.z, robot_id, 2, 5000)) {
                        cell_acquired = 1;
                        move_target = alt;
                        /* Update path: insert alternate cell or regenerate later */
                        break;
                    }
                }
            }
            
            if (!cell_acquired) {
                /* All cells blocked - increment stuck counter */
                stuck_count++;
                
                if (stuck_count >= max_stuck) {
                    /* Force regenerate coverage path from current position */
                    path_reset(&coverage_path);
                    path_index = 0;
                    stuck_count = 0;
                    
                    /* If repeatedly stuck, try switching to a better floor using proper navigation */
                    int best_floor = shm_get_best_floor(ctx, current_floor, num_floors);
                    if (best_floor >= 0 && best_floor != current_floor) {
                        shm_release_floor(ctx, current_floor);
                        shm_claim_floor(ctx, best_floor);
                        int nav_steps = 0;
                        if (pool_navigate_to_floor(ctx, local_building, robot, robot_id, 
                                                    best_floor, &survivors_fed, &nav_steps, 
                                                    max_steps - steps_taken)) {
                            steps_taken += nav_steps;
                            current_floor = robot->pos.z;
                        } else {
                            /* Navigation failed - revert */
                            shm_release_floor(ctx, best_floor);
                            shm_claim_floor(ctx, current_floor);
                            steps_taken += nav_steps;
                        }
                    } else if (current_floor > 0) {
                        int target_floor = current_floor - 1;
                        shm_release_floor(ctx, current_floor);
                        shm_claim_floor(ctx, target_floor);
                        int nav_steps = 0;
                        if (pool_navigate_to_floor(ctx, local_building, robot, robot_id, 
                                                    target_floor, &survivors_fed, &nav_steps, 
                                                    max_steps - steps_taken)) {
                            steps_taken += nav_steps;
                            current_floor = robot->pos.z;
                        } else {
                            /* Navigation failed - revert */
                            shm_release_floor(ctx, target_floor);
                            shm_claim_floor(ctx, current_floor);
                            steps_taken += nav_steps;
                        }
                    }
                }
                steps_taken++;
                continue;
            }
            
            /* Successfully acquired - move to cell */
            {
                int old_x = robot->pos.x, old_y = robot->pos.y, old_z = robot->pos.z;
                cell_release(ctx, robot->pos.x, robot->pos.y, robot->pos.z, robot_id);
                robot->pos = move_target;
                robot_update_position(ctx, robot_id, move_target.x, move_target.y, move_target.z);
                shm_mark_visited(ctx, move_target.x, move_target.y, move_target.z);
                stuck_count = 0;
                MOVE_PRINT(robot_id, old_x, old_y, old_z, move_target.x, move_target.y, move_target.z, "coverage");
                
                /* If we moved to an alternate cell, regenerate path from new position */
                if (move_target.x != next_pos.x || move_target.y != next_pos.y || move_target.z != next_pos.z) {
                    path_reset(&coverage_path);
                    path_index = 0;
                }
            }
            
            /* Check for survivor at this position */
            int cell_idx = move_target.z * (ctx->shm->width * ctx->shm->depth) +
                           move_target.y * ctx->shm->width + move_target.x;
            CellType current_cell = ctx->shm->cells[cell_idx];
            
            if (current_cell == CELL_SURVIVOR) {
                int surv_idx = survivor_find_at_position(ctx, move_target.x, move_target.y, move_target.z);
                
                if (surv_idx >= 0 && !survivor_is_fed(ctx, surv_idx)) {
                    if (robot->has_food && !robot->served_since_refill) {
                        /* Feed survivor - use return value to prevent race condition */
                        if (survivor_mark_fed(ctx, surv_idx, robot_id)) {
                            robot->has_food = 0;
                            robot->served_since_refill = 1;
                            survivors_fed++;
                            shm_decrement_floor_survivors(ctx, move_target.z);
                            
                            msg_send_event(ctx, MSG_TYPE_SURVIVOR_FED,
                                          move_target.x, move_target.y, move_target.z, surv_idx);
                            
                            robot_record_step(ctx, robot_id, steps_taken, move_target.x, move_target.y, move_target.z,
                                             0, 0, survivors_fed, robot->has_food, "feed");
                            
                            printf("[R%d] FED survivor #%d at (%d,%d,%d) - Total fed: %d\n",
                                   robot_id, surv_idx, move_target.x, move_target.y, move_target.z, survivors_fed);
                            fflush(stdout);
                            
                            /* Check if all done */
                            shm_lock(ctx);
                            int all_fed = (ctx->shm->total_survivors_fed >= ctx->shm->num_survivors);
                            shm_unlock(ctx);
                            
                            if (all_fed) {
                                msg_broadcast_all_done(ctx);
                                break;
                            }
                            
                            /* Navigate to entry to refill food */
                            int refill_steps = 0;
                            if (pool_navigate_to_entry_and_refill(ctx, local_building, robot, robot_id,
                                                                   current_floor, &refill_steps,
                                                                   max_steps - steps_taken)) {
                                steps_taken += refill_steps;
                                printf("[R%d] Refilled at entry after %d steps\n", robot_id, refill_steps);
                            } else {
                                /* Couldn't reach entry - robot continues without food
                                 * No emergency refill: robot must physically reach an entry!
                                 * Will refill when passing through an entry cell later */
                                steps_taken += refill_steps;
                                printf("[R%d] Couldn't reach entry - will refill when passing through one\n", robot_id);
                            }
                            
                            /* CRITICAL: Reset path after refilling - robot is at a new position!
                             * Must regenerate coverage path from current position to avoid teleportation */
                            path_reset(&coverage_path);
                            path_index = 0;
                            current_floor = robot->pos.z;  /* Update floor in case we descended to refill */
                            
                            steps_taken++;
                            continue;
                        }
                    } else {
                        /* Need food - record and continue (will refill at entry) */
                        robot_record_step(ctx, robot_id, steps_taken, move_target.x, move_target.y, move_target.z,
                                         0, 0, survivors_fed, robot->has_food, "need_food");
                    }
                }
            }
            
            /* Refill at entry */
            if (current_cell == CELL_ENTRY) {
                robot->has_food = 1;
                robot->served_since_refill = 0;
            }
            
            heat = shm_get_heat_signal(ctx, move_target.x, move_target.y, move_target.z);
            co2 = shm_get_co2_signal(ctx, move_target.x, move_target.y, move_target.z);
            robot_record_step(ctx, robot_id, steps_taken, move_target.x, move_target.y, move_target.z,
                             heat, co2, survivors_fed, robot->has_food, "coverage");
            steps_taken++;
        }
    }
    
    /* Mark robot as done */
    DEBUG_PRINT("[Robot %d] Exiting: steps=%d, floor=%d, fed=%d, loop=%d\n", 
           robot_id, steps_taken, current_floor, survivors_fed, loop_count);
    fflush(stdout);
    
    /* Release floor before exiting */
    shm_release_floor(ctx, current_floor);
    
    robot_set_done(ctx, robot_id, survivors_fed, steps_taken);
    
    DEBUG_PRINT("[Robot %d] Finished: fed %d survivors in %d steps (hybrid A* coverage)\n", 
           robot_id, survivors_fed, steps_taken);
    fflush(stdout);
    
    /* Cleanup */
    path_free(&coverage_path);
    robot_destroy(robot);
    building_destroy(local_building);
}

/* Multi-robot comparison using Process Pool */
int run_multi_robot_comparison(Building *b, PlannerConfig *cfg, SimulationComparison *out_cmp)
{
    if (!b || !cfg || !out_cmp) return 0;
    
    int num_robots = cfg->num_robots;
    if (num_robots < 1) num_robots = 1;
    if (num_robots > MAX_SIM_ROBOTS) num_robots = MAX_SIM_ROBOTS;
    
    /* If only 1 robot, use original single-robot implementation */
    if (num_robots == 1) {
        printf("Single robot mode - using original implementation.\n");
        return run_algorithm_comparison(b, cfg, out_cmp);
    }
    
    memset(out_cmp, 0, sizeof(SimulationComparison));
    out_cmp->num_robots = num_robots;
    
    /* Initialize traces */
    trace_init(&out_cmp->astar_trace);
    trace_init(&out_cmp->ga_trace);
    
    /* Determine which algorithms to run based on user choice:
     * 0 = A* only, 1 = GA only, 2 = Both */
    int run_astar = (cfg->algorithm_choice == 0 || cfg->algorithm_choice == 2);
    int run_ga = (cfg->algorithm_choice == 1 || cfg->algorithm_choice == 2);
    
    printf("\n╔════════════════════════════════════════════════╗\n");
    printf("║   MULTI-ROBOT POOL SIMULATION (%d robots)       ║\n", num_robots);
    printf("╠════════════════════════════════════════════════╣\n");
    printf("║   Algorithm: %s                              ║\n",
           cfg->algorithm_choice == 0 ? "A* Only" : 
           (cfg->algorithm_choice == 1 ? "GA Only" : "Both (A* & GA)"));
    printf("╚════════════════════════════════════════════════╝\n\n");
    fflush(stdout);
    
    /* ==== RUN A* WITH PROCESS POOL ==== */
    if (run_astar) {
    printf("Running A* with %d robots (pool)...\n", num_robots);
    fflush(stdout);

    double t0 = now_ms();
    
    IPCContext *astar_ctx = ipc_init(num_robots, 0);  /* 0 = A* */
    if (!astar_ctx) {
        printf("Failed to initialize IPC for A*\n");
        return 0;
    }
    
    /* Initialize shared memory with building data */
    ipc_init_building(astar_ctx, b);
    ipc_init_survivors(astar_ctx, b);
    ipc_init_sensors(astar_ctx, b);  /* Sensors for navigation (robots don't know survivor locations!) */
    shm_init_floor_survivors(astar_ctx, b);  /* Initialize floor survivor counts */
    
    /* Set config in shared memory BEFORE pool_create so workers can access it */
    shm_lock(astar_ctx);
    astar_ctx->shm->astar_max_steps = cfg->astar_max_steps;
    astar_ctx->shm->use_ga = 0;  /* A* gradient-following */
    astar_ctx->shm->ga_population = cfg->ga_population;
    astar_ctx->shm->ga_generations = cfg->ga_generations;
    astar_ctx->shm->ga_mutation_rate = cfg->ga_mutation_rate;
    astar_ctx->shm->ga_crossover_rate = cfg->ga_crossover_rate;
    astar_ctx->shm->ga_elitism_rate = cfg->ga_elitism_rate;
    astar_ctx->shm->ga_waypoints = cfg->ga_waypoints;
    astar_ctx->shm->w1_survivors = cfg->w1_survivors;
    astar_ctx->shm->w2_coverage = cfg->w2_coverage;
    astar_ctx->shm->w3_length = cfg->w3_length;
    astar_ctx->shm->w4_risk = cfg->w4_risk;
    shm_unlock(astar_ctx);
    fflush(stdout);
    
    /* Create process pool for A* */
    ProcessPool *astar_pool = pool_create(astar_ctx, num_robots, robot_pool_task, NULL);
    if (!astar_pool) {
        printf("Failed to create A* process pool\n");
        ipc_cleanup(astar_ctx);
        return 0;
    }
    
    /* Execute and wait */
    pool_execute(astar_pool);
    pool_wait(astar_pool);

    double t1 = now_ms();
    
    /* Collect A* statistics */
    shm_lock(astar_ctx);
    out_cmp->astar_stats.survivors_total = astar_ctx->shm->num_survivors;
    out_cmp->astar_stats.survivors_fed = astar_ctx->shm->total_survivors_fed;
    out_cmp->astar_stats.num_robots = num_robots;
    out_cmp->astar_stats.runtime_ms = t1 - t0;
    
    int astar_total_steps = 0;
    int astar_sum_steps = 0;
    int astar_acquire_attempts = 0;
    int astar_acquire_failures = 0;
    int astar_blocked_moves = 0;
    for (int i = 0; i < num_robots; i++) {
        int robot_steps = astar_ctx->shm->robots[i].steps_taken;
        astar_sum_steps += robot_steps;
        if (robot_steps > astar_total_steps) astar_total_steps = robot_steps;

        astar_acquire_attempts += astar_ctx->shm->robots[i].acquire_attempts;
        astar_acquire_failures += astar_ctx->shm->robots[i].acquire_failures;
        astar_blocked_moves += astar_ctx->shm->robots[i].blocked_moves;
        
        /* Copy trace from shared memory */
        trace_init(&out_cmp->astar_traces[i]);
        SharedRobotTrace *src = &astar_ctx->shm->traces[i];
        for (int s = 0; s < src->step_count; s++) {
            SharedTraceStep *step = &src->steps[s];
            trace_add_step(&out_cmp->astar_traces[i], step->time_step, step->x, step->y, step->z,
                          step->heat_signal, step->co2_signal, step->survivors_fed,
                          step->food_stock, step->action);
        }
    }
    int astar_walkable_cells = 0;
    int astar_total_cells = astar_ctx->shm->width * astar_ctx->shm->depth * astar_ctx->shm->height;
    int astar_visited_cells = 0;
    for (int i = 0; i < astar_total_cells; i++) {
        if (astar_ctx->shm->shared_visited[i]) astar_visited_cells++;
        if (astar_ctx->shm->cells[i] != CELL_OBSTACLE) astar_walkable_cells++;
    }
    out_cmp->astar_stats.steps_taken = astar_total_steps;
    out_cmp->astar_stats.steps_makespan = astar_total_steps;
    out_cmp->astar_stats.steps_sum = astar_sum_steps;
    out_cmp->astar_stats.visited_cells = astar_visited_cells;
    out_cmp->astar_stats.walkable_cells = astar_walkable_cells;
    out_cmp->astar_stats.coverage_ratio = (astar_walkable_cells > 0)
        ? ((double)astar_visited_cells / (double)astar_walkable_cells)
        : 0.0;
    out_cmp->astar_stats.acquire_attempts = astar_acquire_attempts;
    out_cmp->astar_stats.acquire_failures = astar_acquire_failures;
    out_cmp->astar_stats.blocked_moves = astar_blocked_moves;
    out_cmp->astar_stats.unreachable_survivors = out_cmp->astar_stats.survivors_total - out_cmp->astar_stats.survivors_fed;
    shm_unlock(astar_ctx);
    
    printf("A* complete: fed %d/%d survivors in %d time steps\n\n",
           out_cmp->astar_stats.survivors_fed, out_cmp->astar_stats.survivors_total, 
           out_cmp->astar_stats.steps_taken);
    
    /* Destroy A* pool and cleanup */
    pool_destroy(astar_pool);
    ipc_cleanup(astar_ctx);
    } /* end if (run_astar) */
    
    /* ==== RUN GA WITH PROCESS POOL ==== */
    if (run_ga) {
    printf("Running GA with %d robots (pool)...\n", num_robots);
    fflush(stdout);

    double t0 = now_ms();
    
    IPCContext *ga_ctx = ipc_init(num_robots, 1);  /* 1 = GA */
    if (!ga_ctx) {
        printf("Failed to initialize IPC for GA\n");
        return 0;
    }
    
    /* Initialize shared memory with building data */
    ipc_init_building(ga_ctx, b);
    ipc_init_survivors(ga_ctx, b);
    ipc_init_sensors(ga_ctx, b);  /* Sensors for navigation (robots don't know survivor locations!) */
    shm_init_floor_survivors(ga_ctx, b);  /* Initialize floor survivor counts */
    
    /* Set config in shared memory BEFORE pool_create so workers can access it */
    shm_lock(ga_ctx);
    ga_ctx->shm->astar_max_steps = cfg->astar_max_steps;
    ga_ctx->shm->use_ga = 1;  /* GA exploration */
    ga_ctx->shm->ga_population = cfg->ga_population;
    ga_ctx->shm->ga_generations = cfg->ga_generations;
    ga_ctx->shm->ga_mutation_rate = cfg->ga_mutation_rate;
    ga_ctx->shm->ga_crossover_rate = cfg->ga_crossover_rate;
    ga_ctx->shm->ga_elitism_rate = cfg->ga_elitism_rate;
    ga_ctx->shm->ga_waypoints = cfg->ga_waypoints;
    ga_ctx->shm->w1_survivors = cfg->w1_survivors;
    ga_ctx->shm->w2_coverage = cfg->w2_coverage;
    ga_ctx->shm->w3_length = cfg->w3_length;
    ga_ctx->shm->w4_risk = cfg->w4_risk;
    shm_unlock(ga_ctx);
    fflush(stdout);
    
    /* Create process pool for GA */
    ProcessPool *ga_pool = pool_create(ga_ctx, num_robots, robot_pool_task, NULL);
    if (!ga_pool) {
        printf("Failed to create GA process pool\n");
        ipc_cleanup(ga_ctx);
        return 0;
    }
    
    /* Execute and wait */
    pool_execute(ga_pool);
    pool_wait(ga_pool);

    double t1 = now_ms();
    
    /* Collect GA statistics */
    shm_lock(ga_ctx);
    out_cmp->ga_stats.survivors_total = ga_ctx->shm->num_survivors;
    out_cmp->ga_stats.survivors_fed = ga_ctx->shm->total_survivors_fed;
    out_cmp->ga_stats.num_robots = num_robots;
    out_cmp->ga_stats.runtime_ms = t1 - t0;
    
    int ga_total_steps = 0;
    int ga_sum_steps = 0;
    int ga_acquire_attempts = 0;
    int ga_acquire_failures = 0;
    int ga_blocked_moves = 0;
    for (int i = 0; i < num_robots; i++) {
        int robot_steps = ga_ctx->shm->robots[i].steps_taken;
        ga_sum_steps += robot_steps;
        if (robot_steps > ga_total_steps) ga_total_steps = robot_steps;

        ga_acquire_attempts += ga_ctx->shm->robots[i].acquire_attempts;
        ga_acquire_failures += ga_ctx->shm->robots[i].acquire_failures;
        ga_blocked_moves += ga_ctx->shm->robots[i].blocked_moves;
        
        /* Copy trace from shared memory */
        trace_init(&out_cmp->ga_traces[i]);
        SharedRobotTrace *src = &ga_ctx->shm->traces[i];
        for (int s = 0; s < src->step_count; s++) {
            SharedTraceStep *step = &src->steps[s];
            trace_add_step(&out_cmp->ga_traces[i], step->time_step, step->x, step->y, step->z,
                          step->heat_signal, step->co2_signal, step->survivors_fed,
                          step->food_stock, step->action);
        }
    }
    out_cmp->ga_stats.steps_taken = ga_total_steps;
    out_cmp->ga_stats.steps_makespan = ga_total_steps;
    out_cmp->ga_stats.steps_sum = ga_sum_steps;
    int ga_total_cells = ga_ctx->shm->width * ga_ctx->shm->depth * ga_ctx->shm->height;
    int ga_visited_cells = 0;
    int ga_walkable_cells = 0;
    for (int i = 0; i < ga_total_cells; i++) {
        if (ga_ctx->shm->shared_visited[i]) ga_visited_cells++;
        if (ga_ctx->shm->cells[i] != CELL_OBSTACLE) ga_walkable_cells++;
    }
    out_cmp->ga_stats.visited_cells = ga_visited_cells;
    out_cmp->ga_stats.walkable_cells = ga_walkable_cells;
    out_cmp->ga_stats.coverage_ratio = (ga_walkable_cells > 0)
        ? ((double)ga_visited_cells / (double)ga_walkable_cells)
        : 0.0;
    out_cmp->ga_stats.acquire_attempts = ga_acquire_attempts;
    out_cmp->ga_stats.acquire_failures = ga_acquire_failures;
    out_cmp->ga_stats.blocked_moves = ga_blocked_moves;
    out_cmp->ga_stats.unreachable_survivors = out_cmp->ga_stats.survivors_total - out_cmp->ga_stats.survivors_fed;
    shm_unlock(ga_ctx);
    
    printf("GA complete: fed %d/%d survivors in %d time steps\n\n",
           out_cmp->ga_stats.survivors_fed, out_cmp->ga_stats.survivors_total,
           out_cmp->ga_stats.steps_taken);
    
    /* Destroy GA pool and cleanup */
    pool_destroy(ga_pool);
    ipc_cleanup(ga_ctx);
    } /* end if (run_ga) */
    
    /* Create placeholder robots for visualization */
    out_cmp->astar_robot = robot_create();
    out_cmp->ga_robot = robot_create();
    
    return 1;
}
