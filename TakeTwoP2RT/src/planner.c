#include "planner.h"
#include "process_pool.h"
#include <stdlib.h>
#include <string.h>
#include <limits.h>
#include <stdint.h>

#define PATH_INIT_CAP 64

static void ensure_path_capacity(Path *p)
{
    if (!p) return;
    if (p->length >= p->capacity) {
        int new_cap = p->capacity ? p->capacity * 2 : PATH_INIT_CAP;
        Position *new_buf = (Position *)realloc(p->nodes, new_cap * sizeof(Position));
        if (!new_buf) return;
        p->nodes = new_buf;
        p->capacity = new_cap;
    }
}

void path_init(Path *p)
{
    if (!p) return;
    p->nodes = NULL;
    p->length = 0;
    p->capacity = 0;
}

void path_reset(Path *p)
{
    if (!p) return;
    p->length = 0;
}

void path_free(Path *p)
{
    if (!p) return;
    free(p->nodes);
    p->nodes = NULL;
    p->length = 0;
    p->capacity = 0;
}

int path_append(Path *p, Position pos)
{
    if (!p) return 0;
    ensure_path_capacity(p);
    if (p->length < p->capacity) {
        p->nodes[p->length] = pos;
        p->length++;
        return 1;
    }
    return 0;
}

void path_copy(Path *dst, const Path *src)
{
    if (!dst || !src) return;
    if (dst->capacity < src->length) {
        Position *new_buf = (Position *)realloc(dst->nodes, src->length * sizeof(Position));
        if (!new_buf) return;
        dst->nodes = new_buf;
        dst->capacity = src->length;
    }
    memcpy(dst->nodes, src->nodes, src->length * sizeof(Position));
    dst->length = src->length;
}

int manhattan3d(Position a, Position b)
{
    int dx = a.x - b.x; if (dx < 0) dx = -dx;
    int dy = a.y - b.y; if (dy < 0) dy = -dy;
    int dz = a.z - b.z; if (dz < 0) dz = -dz;
    return dx + dy + dz;
}

static int index_from_pos(Building *b, Position p)
{
    return (p.z * b->depth + p.y) * b->width + p.x;
}

static Position pos_from_index(Building *b, int idx)
{
    Position p;
    int plane = b->width * b->depth;
    p.z = idx / plane;
    int rem = idx % plane;
    p.y = rem / b->width;
    p.x = rem % b->width;
    return p;
}

static int is_walkable_or_goal(Building *b, Position p, Position goal)
{
    if (p.x == goal.x && p.y == goal.y && p.z == goal.z) return 1;
    return robot_cell_is_walkable(b, p.x, p.y, p.z);
}

static void reconstruct_path(Building *b, int *parents, int goal_idx, Path *out)
{
    int capacity_hint = 0;
    int cur = goal_idx;
    while (cur != -1) {
        capacity_hint++;
        cur = parents[cur];
    }
    /* Ensure capacity upfront */
    if (out->capacity < capacity_hint) {
        Position *new_buf = (Position *)realloc(out->nodes, capacity_hint * sizeof(Position));
        if (!new_buf) return;
        out->nodes = new_buf;
        out->capacity = capacity_hint;
    }

    int stack_len = 0;
    cur = goal_idx;
    while (cur != -1) {
        Position p = pos_from_index(b, cur);
        out->nodes[stack_len++] = p;
        cur = parents[cur];
    }
    /* reverse into place */
    for (int i = 0; i < stack_len / 2; i++) {
        Position tmp = out->nodes[i];
        out->nodes[i] = out->nodes[stack_len - 1 - i];
        out->nodes[stack_len - 1 - i] = tmp;
    }
    out->length = stack_len;
}

int astar_search(Building *b, Position start, Position goal, Path *out_path)
{
    if (!b || !out_path) return 0;

    if (start.x == goal.x && start.y == goal.y && start.z == goal.z) {
        path_reset(out_path);
        path_append(out_path, start);
        return 1;
    }

    int total_cells = b->width * b->depth * b->height;
    int *g = (int *)malloc(sizeof(int) * total_cells);
    int *f = (int *)malloc(sizeof(int) * total_cells);
    int *parents = (int *)malloc(sizeof(int) * total_cells);
    int *open_indices = (int *)malloc(sizeof(int) * total_cells);
    uint8_t *in_open = (uint8_t *)malloc(sizeof(uint8_t) * total_cells);
    uint8_t *closed = (uint8_t *)malloc(sizeof(uint8_t) * total_cells);
    if (!g || !f || !parents || !open_indices || !in_open || !closed) {
        free(g); free(f); free(parents); free(open_indices); free(in_open); free(closed);
        return 0;
    }

    for (int i = 0; i < total_cells; i++) {
        g[i] = INT_MAX / 4;
        f[i] = INT_MAX / 4;
        parents[i] = -1;
        in_open[i] = 0;
        closed[i] = 0;
    }

    int start_idx = index_from_pos(b, start);
    int goal_idx = index_from_pos(b, goal);

    g[start_idx] = 0;
    f[start_idx] = manhattan3d(start, goal);
    open_indices[0] = start_idx;
    in_open[start_idx] = 1;
    int open_count = 1;

    Position neighbors[10];

    while (open_count > 0) {
        /* find best f */
        int best_i = 0;
        int best_f = f[open_indices[0]];
        for (int i = 1; i < open_count; i++) {
            int idx = open_indices[i];
            if (f[idx] < best_f) {
                best_f = f[idx];
                best_i = i;
            }
        }
        int current_idx = open_indices[best_i];
        /* remove from open */
        open_indices[best_i] = open_indices[open_count - 1];
        open_count--;
        in_open[current_idx] = 0;

        if (current_idx == goal_idx) {
            path_reset(out_path);
            reconstruct_path(b, parents, goal_idx, out_path);
            free(g); free(f); free(parents); free(open_indices); free(in_open); free(closed);
            return 1;
        }

        closed[current_idx] = 1;
        Position cur_pos = pos_from_index(b, current_idx);
        int neighbor_count = robot_generate_neighbors(b, cur_pos, neighbors);
        for (int n = 0; n < neighbor_count; n++) {
            Position np = neighbors[n];
            int n_idx = index_from_pos(b, np);
            if (!is_walkable_or_goal(b, np, goal)) continue;
            if (closed[n_idx]) continue;

            int tentative_g = g[current_idx] + 1; /* uniform cost */
            if (tentative_g < g[n_idx]) {
                parents[n_idx] = current_idx;
                g[n_idx] = tentative_g;
                f[n_idx] = tentative_g + manhattan3d(np, goal);
                if (!in_open[n_idx]) {
                    open_indices[open_count++] = n_idx;
                    in_open[n_idx] = 1;
                }
            }
        }
    }

    free(g); free(f); free(parents); free(open_indices); free(in_open); free(closed);
    return 0; /* no path */
}

/* A* search on same floor only (no hole descent) */
static int astar_search_same_floor(Building *b, Position start, Position goal, Path *out_path)
{
    if (!b || !out_path) return 0;

    if (start.x == goal.x && start.y == goal.y && start.z == goal.z) {
        path_reset(out_path);
        path_append(out_path, start);
        return 1;
    }

    int total_cells = b->width * b->depth * b->height;
    int *g = (int *)malloc(sizeof(int) * total_cells);
    int *f = (int *)malloc(sizeof(int) * total_cells);
    int *parents = (int *)malloc(sizeof(int) * total_cells);
    int *open_indices = (int *)malloc(sizeof(int) * total_cells);
    uint8_t *in_open = (uint8_t *)malloc(sizeof(uint8_t) * total_cells);
    uint8_t *closed = (uint8_t *)malloc(sizeof(uint8_t) * total_cells);
    if (!g || !f || !parents || !open_indices || !in_open || !closed) {
        free(g); free(f); free(parents); free(open_indices); free(in_open); free(closed);
        return 0;
    }

    for (int i = 0; i < total_cells; i++) {
        g[i] = INT_MAX / 4;
        f[i] = INT_MAX / 4;
        parents[i] = -1;
        in_open[i] = 0;
        closed[i] = 0;
    }

    int start_idx = index_from_pos(b, start);
    int goal_idx = index_from_pos(b, goal);

    g[start_idx] = 0;
    f[start_idx] = manhattan3d(start, goal);
    open_indices[0] = start_idx;
    in_open[start_idx] = 1;
    int open_count = 1;

    Position neighbors[10];

    while (open_count > 0) {
        /* find best f */
        int best_i = 0;
        int best_f = f[open_indices[0]];
        for (int i = 1; i < open_count; i++) {
            int idx = open_indices[i];
            if (f[idx] < best_f) {
                best_f = f[idx];
                best_i = i;
            }
        }
        int current_idx = open_indices[best_i];
        /* remove from open */
        open_indices[best_i] = open_indices[open_count - 1];
        open_count--;
        in_open[current_idx] = 0;

        if (current_idx == goal_idx) {
            path_reset(out_path);
            reconstruct_path(b, parents, goal_idx, out_path);
            free(g); free(f); free(parents); free(open_indices); free(in_open); free(closed);
            return 1;
        }

        closed[current_idx] = 1;
        Position cur_pos = pos_from_index(b, current_idx);
        /* Use same-floor neighbors only */
        int neighbor_count = robot_generate_neighbors_same_floor(b, cur_pos, neighbors);
        for (int n = 0; n < neighbor_count; n++) {
            Position np = neighbors[n];
            int n_idx = index_from_pos(b, np);
            if (!is_walkable_or_goal(b, np, goal)) continue;
            if (closed[n_idx]) continue;

            int tentative_g = g[current_idx] + 1; /* uniform cost */
            if (tentative_g < g[n_idx]) {
                parents[n_idx] = current_idx;
                g[n_idx] = tentative_g;
                f[n_idx] = tentative_g + manhattan3d(np, goal);
                if (!in_open[n_idx]) {
                    open_indices[open_count++] = n_idx;
                    in_open[n_idx] = 1;
                }
            }
        }
    }

    free(g); free(f); free(parents); free(open_indices); free(in_open); free(closed);
    return 0; /* no path */
}

/* Floor-only survivor search */
int find_closest_survivor_on_floor(Building *b, Position start, Position *out_survivor)
{
    if (!b || !out_survivor) return 0;
    int best_dist = INT_MAX;
    Position best = start;
    int z = start.z;
    for (int y = 0; y < b->depth; y++) {
        for (int x = 0; x < b->width; x++) {
            if (building_get_cell(b, x, y, z) == CELL_SURVIVOR) {
                int dx = x - start.x; if (dx < 0) dx = -dx;
                int dy = y - start.y; if (dy < 0) dy = -dy;
                int dist = dx + dy;
                if (dist < best_dist) {
                    best_dist = dist;
                    best.x = x; best.y = y; best.z = z;
                }
            }
        }
    }
    if (best_dist == INT_MAX) return 0;
    *out_survivor = best;
    return 1;
}

int plan_to_closest_survivor_on_floor(Building *b, Position start, Path *out_path)
{
    if (!b || !out_path) return 0;
    Position survivor;
    if (!find_closest_survivor_on_floor(b, start, &survivor)) return 0;

    /* Evaluate walkable neighbors around survivor and pick shortest path */
    Position adj[10];
    Position surv_pos = survivor;
    int adj_count = robot_generate_neighbors(b, surv_pos, adj);
    if (adj_count == 0) return 0;

    int best_len = INT_MAX;
    Path tmp;
    path_init(&tmp);

    for (int i = 0; i < adj_count; i++) {
        path_reset(&tmp);
        if (astar_search(b, start, adj[i], &tmp)) {
            if (tmp.length < best_len) {
                best_len = tmp.length;
                path_copy(out_path, &tmp);
            }
        }
    }

    path_free(&tmp);
    return (best_len != INT_MAX) ? 1 : 0;
}

/* Entry location helpers */
int find_entry_on_floor(Building *b, int floor, Position *out_entry)
{
    if (!b || !out_entry || floor < 0 || floor >= b->height) return 0;
    for (int y = 0; y < b->depth; y++) {
        for (int x = 0; x < b->width; x++) {
            if (building_get_cell(b, x, y, floor) == CELL_ENTRY) {
                out_entry->x = x;
                out_entry->y = y;
                out_entry->z = floor;
                return 1;
            }
        }
    }
    return 0;
}

int find_adjacent_entries(Building *b, Position pos, int target_floor, Position out_entries[10])
{
    (void)pos; /* position on current floor; target_floor is the destination */
    if (!b || !out_entries || target_floor < 0 || target_floor >= b->height) return 0;
    int count = 0;
    for (int y = 0; y < b->depth && count < 10; y++) {
        for (int x = 0; x < b->width && count < 10; x++) {
            if (building_get_cell(b, x, y, target_floor) == CELL_ENTRY) {
                out_entries[count].x = x;
                out_entries[count].y = y;
                out_entries[count].z = target_floor;
                count++;
            }
        }
    }
    return count;
}

Position move_via_entry(Position current, Position entry_on_current_floor, int target_floor, Building *b)
{
    /* Find an adjacent walkable cell to an entry on target_floor */
    (void)current;
    (void)entry_on_current_floor; /* used for exiting; now pick adjacent to entry on target */
    Position result = {-1, -1, -1};
    if (!b || target_floor < 0 || target_floor >= b->height) return result;

    Position target_entries[10];
    int entry_count = find_adjacent_entries(b, entry_on_current_floor, target_floor, target_entries);
    if (entry_count == 0) return result;

    /* Pick first entry's adjacent walkable cell */
    Position neighbors[10];
    int neighbor_count = robot_generate_neighbors(b, target_entries[0], neighbors);
    if (neighbor_count > 0) {
        return neighbors[0];
    }
    return result;
}

/* Helper: find nearest unvisited cell from current position using BFS (SAME FLOOR ONLY) */
static int find_nearest_unvisited(Building *b, Position start, uint8_t *visited, Position *out_target)
{
    if (!b || !visited || !out_target) return 0;
    
    int total_cells = b->width * b->depth * b->height;
    uint8_t *bfs_visited = (uint8_t *)calloc((size_t)total_cells, sizeof(uint8_t));
    if (!bfs_visited) return 0;
    
    /* Simple BFS queue */
    Position *queue = (Position *)malloc(total_cells * sizeof(Position));
    if (!queue) {
        free(bfs_visited);
        return 0;
    }
    
    int front = 0, back = 0;
    queue[back++] = start;
    int start_idx = start.z * b->depth * b->width + start.y * b->width + start.x;
    bfs_visited[start_idx] = 1;
    
    while (front < back) {
        Position cur = queue[front++];
        
        Position neighbors[10];
        /* Use same-floor neighbors only to avoid descending through holes */
        int neighbor_count = robot_generate_neighbors_same_floor(b, cur, neighbors);
        
        for (int i = 0; i < neighbor_count; i++) {
            Position np = neighbors[i];
            int n_idx = np.z * b->depth * b->width + np.y * b->width + np.x;
            
            if (!bfs_visited[n_idx]) {
                bfs_visited[n_idx] = 1;
                
                /* Check if this cell is unvisited in main traversal */
                if (!visited[n_idx]) {
                    *out_target = np;
                    free(bfs_visited);
                    free(queue);
                    return 1;
                }
                
                queue[back++] = np;
            }
        }
    }
    
    free(bfs_visited);
    free(queue);
    return 0;
}

/* Coverage planner: DFS with backtracking via A* to unvisited cells */
int astar_coverage_plan(Building *b, Position start, int max_steps, Path *out_path)
{
    if (!b || !out_path || max_steps <= 0) return 0;

    int total_cells = b->width * b->depth * b->height;
    uint8_t *visited = (uint8_t *)calloc((size_t)total_cells, sizeof(uint8_t));
    if (!visited) return 0;

    path_reset(out_path);
    path_append(out_path, start);
    int steps_used = 1;
    int idx = start.z * b->depth * b->width + start.y * b->width + start.x;
    visited[idx] = 1;

    Position current = start;
    
    while (steps_used < max_steps) {
        Position neighbors[10];
        /* Use same-floor neighbors only - don't descend through holes during coverage */
        int neighbor_count = robot_generate_neighbors_same_floor(b, current, neighbors);
        int found_unvisited = 0;

        /* Try to find an unvisited neighbor (DFS step) */
        for (int i = 0; i < neighbor_count; i++) {
            int n_idx = neighbors[i].z * b->depth * b->width + neighbors[i].y * b->width + neighbors[i].x;
            if (!visited[n_idx]) {
                visited[n_idx] = 1;
                path_append(out_path, neighbors[i]);
                current = neighbors[i];
                steps_used++;
                found_unvisited = 1;
                break;
            }
        }
        
        if (!found_unvisited) {
            /* No unvisited neighbors - find nearest unvisited cell and path to it */
            Position target;
            if (find_nearest_unvisited(b, current, visited, &target)) {
                Path backtrack_path;
                path_init(&backtrack_path);
                
                /* Use same-floor A* for backtracking during coverage */
                if (astar_search_same_floor(b, current, target, &backtrack_path)) {
                    /* Add path to reach unvisited area (skip first node = current) */
                    for (int i = 1; i < backtrack_path.length && steps_used < max_steps; i++) {
                        Position step = backtrack_path.nodes[i];
                        int step_idx = step.z * b->depth * b->width + step.y * b->width + step.x;
                        if (!visited[step_idx]) {
                            visited[step_idx] = 1;
                        }
                        path_append(out_path, step);
                        steps_used++;
                    }
                    current = target;
                    path_free(&backtrack_path);
                } else {
                    path_free(&backtrack_path);
                    break; /* No path to unvisited - done with this floor */
                }
            } else {
                break; /* No unvisited cells reachable - done with this floor */
            }
        }
    }

    free(visited);;
    return (out_path->length > 1) ? 1 : 0;
}

/* Collect waypoints on a SINGLE floor only (fast version for multi-robot) */
static int collect_waypoints_single_floor(Building *b, int floor, Position *out_waypoints, int max_waypoints)
{
    int count = 0;
    if (!b || max_waypoints <= 0 || floor < 0 || floor >= b->height) return 0;

    for (int y = 0; y < b->depth && count < max_waypoints; y++) {
        for (int x = 0; x < b->width && count < max_waypoints; x++) {
            CellType c = building_get_cell(b, x, y, floor);
            /* Survivors: add directly; entries/holes as connective nodes */
            if (c == CELL_SURVIVOR || c == CELL_ENTRY || c == CELL_HOLE_DESC || c == CELL_HOLE_ASC) {
                out_waypoints[count].x = x;
                out_waypoints[count].y = y;
                out_waypoints[count].z = floor;
                count++;
            }
        }
    }
    return count;
}

/* Collect all waypoints across floors: survivors, entries, holes */
static int collect_waypoints_all_floors(Building *b, Position *out_waypoints, int max_waypoints)
{
    int count = 0;
    if (!b || max_waypoints <= 0) return 0;

    int total_cells = b->width * b->depth * b->height;
    uint8_t *added = (uint8_t *)calloc((size_t)total_cells, sizeof(uint8_t));
    if (!added) return 0;

    for (int z = 0; z < b->height && count < max_waypoints; z++) {
        for (int y = 0; y < b->depth && count < max_waypoints; y++) {
            for (int x = 0; x < b->width && count < max_waypoints; x++) {
                CellType c = building_get_cell(b, x, y, z);
                int idx = z * b->depth * b->width + y * b->width + x;

                /* Survivors: add directly; entries/holes as connective nodes */
                if ((c == CELL_SURVIVOR || c == CELL_ENTRY || c == CELL_HOLE_DESC || c == CELL_HOLE_ASC) && !added[idx]) {
                    out_waypoints[count].x = x;
                    out_waypoints[count].y = y;
                    out_waypoints[count].z = z;
                    added[idx] = 1;
                    count++;
                }
            }
        }
    }

    free(added);
    return count;
}

/* Check if there are survivors on the given floor */
int has_survivors_on_floor(Building *b, int floor)
{
    if (!b || floor < 0 || floor >= b->height) return 0;
    for (int y = 0; y < b->depth; y++) {
        for (int x = 0; x < b->width; x++) {
            if (building_get_cell(b, x, y, floor) == CELL_SURVIVOR) {
                return 1;
            }
        }
    }
    return 0;
}

/* Find nearest hole or entry for floor descent */
int find_descent_point(Building *b, Position pos, Position *out_descent)
{
    if (!b || !out_descent) return 0;
    int best_dist = INT_MAX;
    Position best = {-1, -1, -1};

    /* Search for holes first (priority) */
    for (int y = 0; y < b->depth; y++) {
        for (int x = 0; x < b->width; x++) {
            CellType c = building_get_cell(b, x, y, pos.z);
            if (c == CELL_HOLE_DESC || c == CELL_HOLE_ASC) {
                int dx = x - pos.x; if (dx < 0) dx = -dx;
                int dy = y - pos.y; if (dy < 0) dy = -dy;
                int dist = dx + dy;
                if (dist < best_dist) {
                    best_dist = dist;
                    best.x = x; best.y = y; best.z = pos.z;
                }
            }
        }
    }

    /* Fallback to entries */
    if (best_dist == INT_MAX) {
        for (int y = 0; y < b->depth; y++) {
            for (int x = 0; x < b->width; x++) {
                if (building_get_cell(b, x, y, pos.z) == CELL_ENTRY) {
                    int dx = x - pos.x; if (dx < 0) dx = -dx;
                    int dy = y - pos.y; if (dy < 0) dy = -dy;
                    int dist = dx + dy;
                    if (dist < best_dist) {
                        best_dist = dist;
                        best.x = x; best.y = y; best.z = pos.z;
                    }
                }
            }
        }
    }

    if (best_dist == INT_MAX) return 0;
    *out_descent = best;
    return 1;
}

/* Evaluate fitness of a waypoint sequence */
static double evaluate_chromosome_fitness(Building *b, GAChromosome *chrom, Position start, PlannerConfig *cfg)
{
    if (!b || !chrom || !cfg) return 0.0;

    double fitness = 0.0;
    int path_length = 0;
    int survivors_reached = 0;  /* Survivors the path goes THROUGH */
    int unique_cells = 0;
    int floor_changes = 0;
    Path tmp;
    path_init(&tmp);

    Position current = start;
    int total_cells = b->width * b->depth * b->height;
    uint8_t *visited = (uint8_t *)calloc((size_t)total_cells, sizeof(uint8_t));
    uint8_t *survivors_counted = (uint8_t *)calloc((size_t)total_cells, sizeof(uint8_t));
    if (!visited || !survivors_counted) {
        free(visited);
        free(survivors_counted);
        path_free(&tmp);
        return 0.0;
    }

    /* Visit each waypoint in order */
    for (int i = 0; i < chrom->waypoint_count; i++) {
        path_reset(&tmp);
        if (astar_search(b, current, chrom->waypoints[i], &tmp)) {
            path_length += tmp.length;

            /* Count unique cells visited and survivors the path passes THROUGH */
            int prev_z = current.z;
            for (int j = 0; j < tmp.length; j++) {
                int px = tmp.nodes[j].x;
                int py = tmp.nodes[j].y;
                int pz = tmp.nodes[j].z;
                int idx = pz * b->depth * b->width + py * b->width + px;
                
                if (!visited[idx]) {
                    visited[idx] = 1;
                    unique_cells++;
                }
                
                /* Check if this cell IS a survivor (robot steps ON survivor to feed) */
                if (building_get_cell(b, px, py, pz) == CELL_SURVIVOR && !survivors_counted[idx]) {
                    survivors_counted[idx] = 1;
                    survivors_reached++;
                }

                if (pz != prev_z) {
                    floor_changes++;
                    prev_z = pz;
                }
            }
            current = chrom->waypoints[i];
        } else {
            /* Unreachable waypoint: penalize heavily */
            path_length += 1000;
        }
    }

    path_free(&tmp);
    free(visited);
    free(survivors_counted);

    /* Fitness calculation with weights:
     * f1: Survivors reached (PRIMARY GOAL - highest weight)
     * f2: Coverage bonus (secondary - explore more area)
     * f3: Path length penalty (shorter paths = faster rescue)
     * f4: Complexity penalty (fewer waypoints = simpler plan)
     */
    double f1 = cfg->w1_survivors * survivors_reached;
    double f2 = cfg->w2_coverage * unique_cells;
    double f3 = -cfg->w3_length * (path_length > 0 ? path_length : 1);
    double floor_penalty = 0.5; /* light penalty per floor change */
    double f4 = -cfg->w4_risk * ((chrom->waypoint_count > 0 ? chrom->waypoint_count : 1) + floor_penalty * floor_changes);

    fitness = f1 + f2 + f3 + f4;
    return (fitness > 0) ? fitness : 0.1; /* avoid zero/negative */
}

/* Validate/sanitize a GA chromosome.
 * This does NOT change the GA's intent; it just guards against malformed offspring
 * (e.g., waypoint_count out of range or out-of-bounds coordinates) so decoding via
 * A* remains safe.
 */
static void ga_validate_chromosome(Building *b, GAChromosome *chrom,
                                  Position *available_waypoints, int available_count,
                                  int max_waypoints)
{
    if (!b || !chrom || !chrom->waypoints || !available_waypoints || available_count <= 0) return;
    if (max_waypoints <= 0) return;

    if (chrom->waypoint_count < 1) chrom->waypoint_count = 1;
    if (chrom->waypoint_count > max_waypoints) chrom->waypoint_count = max_waypoints;

    for (int i = 0; i < chrom->waypoint_count; i++) {
        Position p = chrom->waypoints[i];
        int in_bounds = (p.x >= 0 && p.x < b->width && p.y >= 0 && p.y < b->depth && p.z >= 0 && p.z < b->height);
        if (!in_bounds) {
            chrom->waypoints[i] = available_waypoints[rand() % available_count];
        }
    }
}

/* GA crossover: blend two chromosome waypoint sequences */
static void ga_crossover(GAChromosome *parent1, GAChromosome *parent2, GAChromosome *child, int max_waypoints)
{
    if (!parent1 || !parent2 || !child) return;

    int len1 = parent1->waypoint_count;
    int len2 = parent2->waypoint_count;
    int crossover_point = (len1 + len2) / 4; /* ~25% of combined length */

    child->waypoint_count = 0;

    /* Copy from parent1 up to crossover point */
    for (int i = 0; i < crossover_point && i < len1 && child->waypoint_count < max_waypoints; i++) {
        child->waypoints[child->waypoint_count++] = parent1->waypoints[i];
    }

    /* Copy from parent2 from crossover point onward */
    int skip = crossover_point;
    for (int i = skip; i < len2 && child->waypoint_count < max_waypoints; i++) {
        child->waypoints[child->waypoint_count++] = parent2->waypoints[i];
    }
}

/* GA mutation: randomly shuffle a few waypoints */
static void ga_mutate(GAChromosome *chrom, Position *available_waypoints, int available_count, double mutation_rate)
{
    if (!chrom || !available_waypoints || available_count == 0) return;

    for (int i = 0; i < chrom->waypoint_count; i++) {
        if ((rand() % 1000) / 1000.0 < mutation_rate) {
            chrom->waypoints[i] = available_waypoints[rand() % available_count];
        }
    }
}

/* Tournament Selection: Pick best chromosome from K random candidates
 * This ensures fitter chromosomes have higher probability of being selected
 * while still maintaining genetic diversity */
static int tournament_select(GAChromosome *population, int pop_size, int tournament_size)
{
    if (!population || pop_size <= 0) return 0;
    
    /* Clamp tournament size to valid range */
    if (tournament_size < 2) tournament_size = 2;
    if (tournament_size > pop_size) tournament_size = pop_size;
    
    int best_idx = rand() % pop_size;
    double best_fitness = population[best_idx].fitness;
    
    /* Pick tournament_size random candidates, keep the best */
    for (int i = 1; i < tournament_size; i++) {
        int candidate_idx = rand() % pop_size;
        if (population[candidate_idx].fitness > best_fitness) {
            best_fitness = population[candidate_idx].fitness;
            best_idx = candidate_idx;
        }
    }
    
    return best_idx;
}

/* GA survivor-targeting planner */
int ga_plan_survivors(Building *b, PlannerConfig *cfg, Position start, GAResult *out_result)
{
    if (!b || !cfg || !out_result) return 0;

    memset(out_result, 0, sizeof(GAResult));
    path_init(&out_result->best_path);

    int max_waypoints = 512; /* allow cross-floor waypoint set */
    Position *available_waypoints = (Position *)malloc(max_waypoints * sizeof(Position));
    if (!available_waypoints) return 0;

    int waypoint_count = collect_waypoints_all_floors(b, available_waypoints, max_waypoints);
    if (waypoint_count == 0) {
        free(available_waypoints);
        return 0;
    }

    /* Initialize population */
    int pop_size = cfg->ga_population;
    GAChromosome *population = (GAChromosome *)malloc(pop_size * sizeof(GAChromosome));
    if (!population) {
        free(available_waypoints);
        return 0;
    }

    for (int i = 0; i < pop_size; i++) {
        population[i].waypoints = (Position *)malloc(cfg->ga_waypoints * sizeof(Position));
        if (!population[i].waypoints) {
            for (int j = 0; j < i; j++) free(population[j].waypoints);
            free(population);
            free(available_waypoints);
            return 0;
        }

        /* Random initial waypoint sequence */
        population[i].waypoint_count = cfg->ga_waypoints;
        for (int j = 0; j < cfg->ga_waypoints; j++) {
            population[i].waypoints[j] = available_waypoints[rand() % waypoint_count];
        }
        ga_validate_chromosome(b, &population[i], available_waypoints, waypoint_count, cfg->ga_waypoints);
        population[i].fitness = 0.0;
    }

    /* Stagnation detection variables */
    double last_best_fitness = 0.0;
    int stagnation_count = 0;
    const int STAGNATION_LIMIT = 20;  /* Stop if no improvement for 20 generations */

    /* Evolution loop with stagnation check */
    for (int gen = 0; gen < cfg->ga_generations; gen++) {
        /* Evaluate fitness */
        for (int i = 0; i < pop_size; i++) {
            population[i].fitness = evaluate_chromosome_fitness(b, &population[i], start, cfg);
        }

        /* Track best */
        int best_idx = 0;
        for (int i = 1; i < pop_size; i++) {
            if (population[i].fitness > population[best_idx].fitness) {
                best_idx = i;
            }
        }

        /* Check for stagnation (no improvement) */
        if (population[best_idx].fitness > last_best_fitness + 0.001) {
            last_best_fitness = population[best_idx].fitness;
            stagnation_count = 0;
        } else {
            stagnation_count++;
            if (stagnation_count >= STAGNATION_LIMIT) {
                /* Early termination due to stagnation */
                out_result->generations_run = gen + 1;
                break;
            }
        }

        /* Store best result if improved */
        if (population[best_idx].fitness > out_result->best.fitness) {
            /* Free previous best waypoints if any */
            if (out_result->best.waypoints) {
                free(out_result->best.waypoints);
                out_result->best.waypoints = NULL;
            }
            out_result->best.fitness = population[best_idx].fitness;
            out_result->best.waypoint_count = population[best_idx].waypoint_count;
            out_result->best.waypoints = (Position *)malloc(population[best_idx].waypoint_count * sizeof(Position));
            if (out_result->best.waypoints) {
                memcpy(out_result->best.waypoints, population[best_idx].waypoints,
                       population[best_idx].waypoint_count * sizeof(Position));
            }
        }

        /* Selection, crossover, mutation */
        GAChromosome *new_pop = (GAChromosome *)malloc(pop_size * sizeof(GAChromosome));
        if (!new_pop) break;

        for (int i = 0; i < pop_size; i++) {
            new_pop[i].waypoints = (Position *)malloc(cfg->ga_waypoints * sizeof(Position));
            if (!new_pop[i].waypoints) {
                free(new_pop);
                break;
            }
        }

        /* Elitism: preserve top X% of chromosomes (user-defined, default 10%)
         * Sort population by fitness and copy top elite_count chromosomes unchanged */
        int elite_count = (int)(pop_size * cfg->ga_elitism_rate);
        if (elite_count < 1) elite_count = 1;  /* Always keep at least 1 elite */
        if (elite_count > pop_size / 2) elite_count = pop_size / 2;  /* Cap at 50% */
        
        /* Sort population indices by fitness (descending) for elitism */
        int *sorted_indices = (int *)malloc(pop_size * sizeof(int));
        for (int i = 0; i < pop_size; i++) sorted_indices[i] = i;
        for (int i = 0; i < pop_size - 1; i++) {
            for (int j = i + 1; j < pop_size; j++) {
                if (population[sorted_indices[j]].fitness > population[sorted_indices[i]].fitness) {
                    int tmp = sorted_indices[i];
                    sorted_indices[i] = sorted_indices[j];
                    sorted_indices[j] = tmp;
                }
            }
        }
        
        /* Copy elite chromosomes unchanged */
        for (int i = 0; i < elite_count; i++) {
            int src_idx = sorted_indices[i];
            new_pop[i].fitness = population[src_idx].fitness;
            new_pop[i].waypoint_count = population[src_idx].waypoint_count;
            memcpy(new_pop[i].waypoints, population[src_idx].waypoints,
                   population[src_idx].waypoint_count * sizeof(Position));
        }
        free(sorted_indices);

        /* Tournament size: 3 is standard - balances selection pressure and diversity */
        int tournament_size = 3;
        
        /* Generate remaining population through selection, crossover, mutation */
        for (int i = elite_count; i < pop_size; i++) {
            /* Select parents using tournament selection */
            int p1 = tournament_select(population, pop_size, tournament_size);
            int p2 = tournament_select(population, pop_size, tournament_size);
            
            /* Apply crossover with probability crossover_rate
             * Otherwise, child is just a copy of parent1 */
            double roll = (rand() % 1000) / 1000.0;
            if (roll < cfg->ga_crossover_rate) {
                /* Crossover: combine genes from both parents */
                ga_crossover(&population[p1], &population[p2], &new_pop[i], cfg->ga_waypoints);
            } else {
                /* No crossover: child is copy of parent1 */
                new_pop[i].waypoint_count = population[p1].waypoint_count;
                memcpy(new_pop[i].waypoints, population[p1].waypoints,
                       population[p1].waypoint_count * sizeof(Position));
            }
            
            /* Mutation always has a chance to occur */
            ga_mutate(&new_pop[i], available_waypoints, waypoint_count, cfg->ga_mutation_rate);

            /* Safety validation: keep offspring in-bounds and non-empty */
            ga_validate_chromosome(b, &new_pop[i], available_waypoints, waypoint_count, cfg->ga_waypoints);
        }

        /* Replace old population */
        for (int i = 0; i < pop_size; i++) {
            free(population[i].waypoints);
        }
        free(population);
        population = new_pop;

        out_result->generations_run = gen + 1;
    }

    /* Build final path from best chromosome */
    if (out_result->best.waypoint_count > 0) {
        Path tmp;
        path_init(&tmp);
        path_append(&out_result->best_path, start);

        Position current = start;
        for (int i = 0; i < out_result->best.waypoint_count; i++) {
            path_reset(&tmp);
            if (astar_search(b, current, out_result->best.waypoints[i], &tmp)) {
                for (int j = 1; j < tmp.length; j++) {
                    path_append(&out_result->best_path, tmp.nodes[j]);
                }
                current = out_result->best.waypoints[i];
            }
        }
        path_free(&tmp);
    }

    /* Cleanup */
    for (int i = 0; i < pop_size; i++) {
        free(population[i].waypoints);
    }
    free(population);
    free(available_waypoints);

    /* Require at least one move (length > 1) to treat GA as successful */
    return (out_result->best_path.length > 1) ? 1 : 0;
}

/* Fast GA for multi-robot mode: uses single-floor waypoints and minimal params */
int ga_plan_survivors_fast(Building *b, PlannerConfig *cfg, Position start, GAResult *out_result)
{
    if (!b || !cfg || !out_result) return 0;

    memset(out_result, 0, sizeof(GAResult));
    path_init(&out_result->best_path);

    /* Use small fixed params for speed in multi-robot mode */
    const int FAST_POP = 8;
    const int FAST_GENS = 5;
    const int FAST_WAYPOINTS = 4;
    const int max_waypoints = 64;  /* Small buffer */

    Position *available_waypoints = (Position *)malloc(max_waypoints * sizeof(Position));
    if (!available_waypoints) return 0;

    /* Collect waypoints only from current floor for speed */
    int waypoint_count = collect_waypoints_single_floor(b, start.z, available_waypoints, max_waypoints);
    if (waypoint_count == 0) {
        free(available_waypoints);
        return 0;
    }

    /* Initialize small population */
    GAChromosome *population = (GAChromosome *)malloc(FAST_POP * sizeof(GAChromosome));
    if (!population) {
        free(available_waypoints);
        return 0;
    }

    for (int i = 0; i < FAST_POP; i++) {
        population[i].waypoints = (Position *)malloc(FAST_WAYPOINTS * sizeof(Position));
        if (!population[i].waypoints) {
            for (int j = 0; j < i; j++) free(population[j].waypoints);
            free(population);
            free(available_waypoints);
            return 0;
        }

        /* Random initial waypoint sequence */
        population[i].waypoint_count = FAST_WAYPOINTS;
        for (int j = 0; j < FAST_WAYPOINTS; j++) {
            population[i].waypoints[j] = available_waypoints[rand() % waypoint_count];
        }
        population[i].fitness = 0.0;
    }

    /* Quick evolution loop */
    for (int gen = 0; gen < FAST_GENS; gen++) {
        /* Evaluate fitness */
        for (int i = 0; i < FAST_POP; i++) {
            population[i].fitness = evaluate_chromosome_fitness(b, &population[i], start, cfg);
        }

        /* Find best chromosome */
        int best_idx = 0;
        for (int i = 1; i < FAST_POP; i++) {
            if (population[i].fitness > population[best_idx].fitness) {
                best_idx = i;
            }
        }

        /* Store best result so far */
        if (out_result->best.waypoints) {
            free(out_result->best.waypoints);
        }
        out_result->best.fitness = population[best_idx].fitness;
        out_result->best.waypoint_count = population[best_idx].waypoint_count;
        out_result->best.waypoints = (Position *)malloc(population[best_idx].waypoint_count * sizeof(Position));
        if (out_result->best.waypoints) {
            memcpy(out_result->best.waypoints, population[best_idx].waypoints,
                   population[best_idx].waypoint_count * sizeof(Position));
        }

        /* Simple selection + mutation for speed (skip crossover overhead) */
        for (int i = 1; i < FAST_POP; i++) {
            /* Copy from best with mutation */
            memcpy(population[i].waypoints, population[best_idx].waypoints,
                   FAST_WAYPOINTS * sizeof(Position));
            population[i].waypoint_count = population[best_idx].waypoint_count;
            
            /* Mutate 1-2 waypoints */
            int num_mutations = 1 + (rand() % 2);
            for (int m = 0; m < num_mutations; m++) {
                int idx = rand() % FAST_WAYPOINTS;
                population[i].waypoints[idx] = available_waypoints[rand() % waypoint_count];
            }
        }

        out_result->generations_run = gen + 1;
    }

    /* Build final path from best chromosome */
    if (out_result->best.waypoint_count > 0) {
        Path tmp;
        path_init(&tmp);
        path_append(&out_result->best_path, start);

        Position current = start;
        for (int i = 0; i < out_result->best.waypoint_count; i++) {
            path_reset(&tmp);
            if (astar_search(b, current, out_result->best.waypoints[i], &tmp)) {
                for (int j = 1; j < tmp.length; j++) {
                    path_append(&out_result->best_path, tmp.nodes[j]);
                }
                current = out_result->best.waypoints[i];
            }
        }
        path_free(&tmp);
    }

    /* Cleanup */
    for (int i = 0; i < FAST_POP; i++) {
        free(population[i].waypoints);
    }
    free(population);
    free(available_waypoints);

    return (out_result->best_path.length > 1) ? 1 : 0;
}

/* ============ SENSOR-BASED NAVIGATION ============ */
/* Robots navigate using sensor readings only - NO knowledge of survivor locations */

/* Sensor gradient step: move toward neighbor with highest combined signal
 * Returns 1 if a valid next position found, 0 otherwise */
int sensor_gradient_step(IPCContext *ctx, Building *b, Position current, Position *next_pos)
{
    if (!ctx || !b || !next_pos) return 0;
    
    Position neighbors[10];
    int count = robot_generate_neighbors_same_floor(b, current, neighbors);
    if (count == 0) return 0;
    
    int best_signal = -1;
    int best_idx = -1;
    
    for (int i = 0; i < count; i++) {
        /* Only consider walkable cells */
        if (!robot_cell_is_walkable(b, neighbors[i].x, neighbors[i].y, neighbors[i].z)) {
            continue;
        }
        
        /* Skip cells occupied by other robots */
        int n_idx = neighbors[i].z * (ctx->shm->width * ctx->shm->depth) +
                    neighbors[i].y * ctx->shm->width + neighbors[i].x;
        if (ctx->shm->cell_occupancy[n_idx] >= 0) {
            continue;  /* Some robot is there */
        }
        
        int signal = shm_get_combined_signal(ctx, neighbors[i].x, neighbors[i].y, neighbors[i].z);
        if (signal > best_signal) {
            best_signal = signal;
            best_idx = i;
        }
    }
    
    if (best_idx >= 0 && best_signal > 0) {
        *next_pos = neighbors[best_idx];
        return 1;
    }
    
    return 0;  /* No good direction found */
}

/* Find best unvisited cell to explore based on:
 * 1. Prefer cells with some sensor signal (might lead to survivors)
 * 2. Prefer cells closer to current position
 * 3. Avoid already visited cells */
int find_best_exploration_target(IPCContext *ctx, Building *b, Position current, 
                                 uint8_t *visited, Position *target)
{
    if (!ctx || !b || !visited || !target) return 0;
    
    int z = current.z;
    int best_score = -999999;
    Position best = {-1, -1, -1};
    
    for (int y = 0; y < b->depth; y++) {
        for (int x = 0; x < b->width; x++) {
            int idx = z * (b->width * b->depth) + y * b->width + x;
            
            /* Skip visited cells */
            if (visited[idx]) continue;
            
            /* Skip non-walkable cells */
            if (!robot_cell_is_walkable(b, x, y, z)) continue;
            
            /* Calculate exploration score:
             * + sensor signal (prioritize areas with signal)
             * - distance (prefer closer cells)
             * This balances exploration with signal-seeking */
            int signal = shm_get_combined_signal(ctx, x, y, z);
            int dist = abs(x - current.x) + abs(y - current.y);
            
            /* Score: signal bonus - distance penalty */
            int score = signal * 2 - dist;
            
            if (score > best_score) {
                best_score = score;
                best.x = x;
                best.y = y;
                best.z = z;
            }
        }
    }
    
    if (best.x >= 0) {
        *target = best;
        return 1;
    }
    
    return 0;
}

/* Sensor exploration step: explore building looking for sensor signals
 * Uses A* to reach exploration targets, prefers areas with sensor readings
 * Returns number of steps in output path, 0 if nowhere to explore */
int sensor_exploration_step(IPCContext *ctx, Building *b, PlannerConfig *cfg, 
                            Position start, uint8_t *visited, Path *out_path)
{
    (void)cfg;  /* May use cfg for tuning later */
    
    if (!ctx || !b || !visited || !out_path) return 0;
    
    path_reset(out_path);
    
    /* Find best exploration target */
    Position target;
    if (!find_best_exploration_target(ctx, b, start, visited, &target)) {
        return 0;  /* Nowhere to explore on this floor */
    }
    
    /* Use A* to plan path to target */
    if (!astar_search(b, start, target, out_path)) {
        return 0;  /* Can't reach target */
    }
    
    /* Mark cells along path as visited */
    for (int i = 0; i < out_path->length; i++) {
        int idx = out_path->nodes[i].z * (b->width * b->depth) + 
                  out_path->nodes[i].y * b->width + out_path->nodes[i].x;
        visited[idx] = 1;
    }
    
    return out_path->length;
}

/* GA exploration fitness: evaluate how good an exploration path is
 * based on sensor readings encountered, coverage, and efficiency */
static double evaluate_exploration_fitness(IPCContext *ctx, Building *b, 
                                          GAChromosome *chrom, Position start,
                                          uint8_t *visited, PlannerConfig *cfg)
{
    if (!ctx || !b || !chrom || !cfg) return 0.0;
    
    double fitness = 0.0;
    int path_length = 0;
    int total_signal = 0;
    int new_cells = 0;
    int high_signal_cells = 0;
    
    Path tmp;
    path_init(&tmp);
    
    Position current = start;
    int total_cells = b->width * b->depth * b->height;
    
    /* Temporary visited map for this evaluation */
    uint8_t *temp_visited = (uint8_t *)calloc((size_t)total_cells, sizeof(uint8_t));
    if (!temp_visited) {
        path_free(&tmp);
        return 0.0;
    }
    
    /* Copy existing visited cells */
    memcpy(temp_visited, visited, (size_t)total_cells);
    
    /* Visit each waypoint in order */
    for (int i = 0; i < chrom->waypoint_count; i++) {
        path_reset(&tmp);
        if (astar_search(b, current, chrom->waypoints[i], &tmp)) {
            path_length += tmp.length;
            
            /* Evaluate cells along path */
            for (int j = 0; j < tmp.length; j++) {
                int px = tmp.nodes[j].x;
                int py = tmp.nodes[j].y;
                int pz = tmp.nodes[j].z;
                int idx = pz * b->depth * b->width + py * b->width + px;
                
                /* Sensor signal at this cell */
                int signal = shm_get_combined_signal(ctx, px, py, pz);
                total_signal += signal;
                
                if (signal >= SIGNAL_STRONG) {
                    high_signal_cells++;
                }
                
                if (!temp_visited[idx]) {
                    temp_visited[idx] = 1;
                    new_cells++;
                }
            }
            current = chrom->waypoints[i];
        } else {
            /* Unreachable waypoint: penalize */
            path_length += 500;
        }
    }
    
    path_free(&tmp);
    free(temp_visited);
    
    /* Fitness calculation for exploration:
     * f1: Total sensor signal encountered (find survivors!)
     * f2: High-signal cells (very close to survivors)
     * f3: New cells discovered (coverage)
     * f4: Path length penalty (efficiency) */
    double f1 = cfg->w1_survivors * total_signal * 0.1;        /* Scale down signal */
    double f2 = cfg->w1_survivors * high_signal_cells * 50.0;  /* Bonus for high signal */
    double f3 = cfg->w2_coverage * new_cells * 5.0;            /* Coverage bonus */
    double f4 = -cfg->w3_length * (path_length > 0 ? path_length : 1);
    
    fitness = f1 + f2 + f3 + f4;
    return (fitness > 0) ? fitness : 0.1;
}

/* Collect walkable cells as potential exploration waypoints (not survivors!) */
static int collect_exploration_waypoints(Building *b, int floor, Position *out_waypoints, int max_waypoints)
{
    int count = 0;
    if (!b || max_waypoints <= 0 || floor < 0 || floor >= b->height) return 0;
    
    /* Sample every Nth cell to get exploration targets */
    int sample_step = 3;  /* Sample every 3rd cell for efficiency */
    
    for (int y = 0; y < b->depth && count < max_waypoints; y += sample_step) {
        for (int x = 0; x < b->width && count < max_waypoints; x += sample_step) {
            if (robot_cell_is_walkable(b, x, y, floor)) {
                out_waypoints[count].x = x;
                out_waypoints[count].y = y;
                out_waypoints[count].z = floor;
                count++;
            }
        }
    }
    
    /* Also add entries and holes as important waypoints */
    for (int y = 0; y < b->depth && count < max_waypoints; y++) {
        for (int x = 0; x < b->width && count < max_waypoints; x++) {
            CellType c = building_get_cell(b, x, y, floor);
            if (c == CELL_ENTRY || c == CELL_HOLE_DESC || c == CELL_HOLE_ASC) {
                out_waypoints[count].x = x;
                out_waypoints[count].y = y;
                out_waypoints[count].z = floor;
                count++;
            }
        }
    }
    
    return count;
}

/* GA for sensor-based exploration
 * Evolves exploration paths that maximize sensor readings + coverage
 * Robots DON'T know where survivors are - they follow signals! */
int ga_explore_sensors(IPCContext *ctx, Building *b, PlannerConfig *cfg, Position start,
                       uint8_t *visited, Path *out_path)
{
    if (!ctx || !b || !cfg || !visited || !out_path) return 0;

    /* Caller owns path initialization; just reset contents here */
    path_reset(out_path);
    
    /* Collect exploration waypoints on current floor */
    int max_waypoints = 256;
    Position *available_waypoints = (Position *)malloc(max_waypoints * sizeof(Position));
    if (!available_waypoints) return 0;
    
    int waypoint_count = collect_exploration_waypoints(b, start.z, available_waypoints, max_waypoints);
    if (waypoint_count == 0) {
        free(available_waypoints);
        return 0;
    }
    
    /* GA parameters for exploration (derived from cfg, bounded for runtime safety) */
    int explore_pop = cfg->ga_population;
    if (explore_pop < 4) explore_pop = 4;
    if (explore_pop > 60) explore_pop = 60;

    int explore_gens = cfg->ga_generations;
    if (explore_gens < 5) explore_gens = 5;
    if (explore_gens > 120) explore_gens = 120;

    int explore_waypoints = cfg->ga_waypoints;
    if (explore_waypoints < 3) explore_waypoints = 3;
    if (explore_waypoints > 20) explore_waypoints = 20;

    GAChromosome *population = (GAChromosome *)malloc((size_t)explore_pop * sizeof(GAChromosome));
    if (!population) {
        free(available_waypoints);
        return 0;
    }
    
    /* Initialize population with random exploration paths */
    for (int i = 0; i < explore_pop; i++) {
        population[i].waypoints = (Position *)malloc((size_t)explore_waypoints * sizeof(Position));
        if (!population[i].waypoints) {
            for (int j = 0; j < i; j++) free(population[j].waypoints);
            free(population);
            free(available_waypoints);
            return 0;
        }

        population[i].waypoint_count = explore_waypoints;
        for (int j = 0; j < explore_waypoints; j++) {
            population[i].waypoints[j] = available_waypoints[rand() % waypoint_count];
        }
        population[i].fitness = 0.0;
    }
    
    GAChromosome best;
    best.waypoints = (Position *)malloc((size_t)explore_waypoints * sizeof(Position));
    best.waypoint_count = 0;
    best.fitness = 0.0;
    
    /* Evolution loop */
    for (int gen = 0; gen < explore_gens; gen++) {
        /* Evaluate fitness */
        for (int i = 0; i < explore_pop; i++) {
            population[i].fitness = evaluate_exploration_fitness(ctx, b, &population[i], 
                                                                  start, visited, cfg);
        }
        
        /* Find best */
        int best_idx = 0;
        for (int i = 1; i < explore_pop; i++) {
            if (population[i].fitness > population[best_idx].fitness) {
                best_idx = i;
            }
        }
        
        /* Store best */
        if (population[best_idx].fitness > best.fitness) {
            best.fitness = population[best_idx].fitness;
            best.waypoint_count = population[best_idx].waypoint_count;
            memcpy(best.waypoints, population[best_idx].waypoints,
                   (size_t)explore_waypoints * sizeof(Position));
        }
        
        /* Selection + mutation (simple for speed) */
         for (int i = 1; i < explore_pop; i++) {
            memcpy(population[i].waypoints, population[best_idx].waypoints,
                 (size_t)explore_waypoints * sizeof(Position));
            population[i].waypoint_count = population[best_idx].waypoint_count;
            
            /* Mutate 1-2 waypoints */
            int num_mutations = 1 + (rand() % 2);
            for (int m = 0; m < num_mutations; m++) {
                int idx = rand() % explore_waypoints;
                population[i].waypoints[idx] = available_waypoints[rand() % waypoint_count];
            }
        }
    }
    
    /* Build final path from best chromosome */
    if (best.waypoint_count > 0) {
        Path tmp;
        path_init(&tmp);
        path_append(out_path, start);
        
        Position current = start;
        for (int i = 0; i < best.waypoint_count; i++) {
            path_reset(&tmp);
            if (astar_search(b, current, best.waypoints[i], &tmp)) {
                for (int j = 1; j < tmp.length; j++) {
                    path_append(out_path, tmp.nodes[j]);
                    
                    /* Mark as visited */
                    int idx = tmp.nodes[j].z * (b->width * b->depth) + 
                              tmp.nodes[j].y * b->width + tmp.nodes[j].x;
                    visited[idx] = 1;
                }
                current = best.waypoints[i];
            }
        }
        path_free(&tmp);
    }
    
    /* Cleanup */
    free(best.waypoints);
    for (int i = 0; i < explore_pop; i++) {
        free(population[i].waypoints);
    }
    free(population);
    free(available_waypoints);
    
    return out_path->length;
}