#include "robot.h"
#include <stdlib.h>
#include <string.h>

#define INITIAL_CAPACITY 64

static void ensure_path_capacity(Robot *r)
{
    if (r->path_size >= r->path_capacity) {
        size_t new_cap = r->path_capacity ? r->path_capacity * 2 : INITIAL_CAPACITY;
        Position *new_buf = (Position *)realloc(r->path_history, new_cap * sizeof(Position));
        if (!new_buf) return; /* fail silently; callers should handle */
        r->path_history = new_buf;
        r->path_capacity = new_cap;
    }
}

static void ensure_fed_capacity(Robot *r)
{
    if (r->fed_count >= r->fed_capacity) {
        size_t new_cap = r->fed_capacity ? r->fed_capacity * 2 : INITIAL_CAPACITY;
        Position *new_buf = (Position *)realloc(r->fed_survivors, new_cap * sizeof(Position));
        if (!new_buf) return;
        r->fed_survivors = new_buf;
        r->fed_capacity = new_cap;
    }
}

Robot* robot_create(void)
{
    Robot *r = (Robot *)calloc(1, sizeof(Robot));
    if (!r) return NULL;
    r->has_food = 1; /* start with food */
    r->life_state = ROBOT_LIFE_OUTSIDE;
    r->served_since_refill = 0;
    r->time_ticks = 0;
    r->steps_taken = 0;
    r->path_history = NULL;
    r->path_size = 0;
    r->path_capacity = 0;
    r->fed_survivors = NULL;
    r->fed_count = 0;
    r->fed_capacity = 0;
    r->sensors.heat_signal = 0;
    r->sensors.co2_signal = 0;
    return r;
}

void robot_destroy(Robot *r)
{
    if (!r) return;
    free(r->path_history);
    free(r->fed_survivors);
    free(r);
}

void robot_reset_paths(Robot *r)
{
    if (!r) return;
    r->path_size = 0;
    r->steps_taken = 0;
    r->time_ticks = 0;
}

void robot_reset_fed(Robot *r)
{
    if (!r) return;
    r->fed_count = 0;
    r->served_since_refill = 0;
}

void robot_set_position(Robot *r, int x, int y, int z)
{
    if (!r) return;
    r->pos.x = x;
    r->pos.y = y;
    r->pos.z = z;
}

void robot_log_step(Robot *r, int x, int y, int z)
{
    if (!r) return;
    ensure_path_capacity(r);
    if (r->path_size < r->path_capacity) {
        r->path_history[r->path_size].x = x;
        r->path_history[r->path_size].y = y;
        r->path_history[r->path_size].z = z;
        r->path_size++;
    }
    r->steps_taken++;
    r->time_ticks++;
    robot_set_position(r, x, y, z);
}

void robot_mark_fed(Robot *r, int x, int y, int z)
{
    if (!r) return;
    ensure_fed_capacity(r);
    if (r->fed_count < r->fed_capacity) {
        r->fed_survivors[r->fed_count].x = x;
        r->fed_survivors[r->fed_count].y = y;
        r->fed_survivors[r->fed_count].z = z;
        r->fed_count++;
    }
}

int robot_has_fed(Robot *r, int x, int y, int z)
{
    if (!r) return 0;
    for (size_t i = 0; i < r->fed_count; i++) {
        if (r->fed_survivors[i].x == x && r->fed_survivors[i].y == y && r->fed_survivors[i].z == z) {
            return 1;
        }
    }
    return 0;
}

void robot_set_sensors(Robot *r, int heat_signal, int co2_signal)
{
    if (!r) return;
    r->sensors.heat_signal = heat_signal;
    r->sensors.co2_signal = co2_signal;
}

/* Basic walkability: robot may enter empty, entry, hole, or survivor cells.
 * Robot steps ON survivor to feed them, but survivors block movement until fed. */
int robot_cell_is_walkable(Building *b, int x, int y, int z)
{
    if (!b) return 0;
    if (x < 0 || x >= b->width || y < 0 || y >= b->depth || z < 0 || z >= b->height) return 0;
    CellType c = building_get_cell(b, x, y, z);
    return (c == CELL_EMPTY || c == CELL_ENTRY || c == CELL_HOLE_DESC || c == CELL_HOLE_ASC || c == CELL_SURVIVOR);
}

/* Generate up to 5 neighbors: 4 cardinal moves + downward through hole. Returns count. */
int robot_generate_neighbors(Building *b, Position pos, Position out_neighbors[10])
{
    /* 4 cardinal directions only (no diagonals) */
    static const int dx[4] = {1, -1, 0, 0};
    static const int dy[4] = {0, 0, 1, -1};
    int count = 0;
    for (int i = 0; i < 4; i++) {
        int nx = pos.x + dx[i];
        int ny = pos.y + dy[i];
        int nz = pos.z;
        if (robot_cell_is_walkable(b, nx, ny, nz)) {
            out_neighbors[count].x = nx;
            out_neighbors[count].y = ny;
            out_neighbors[count].z = nz;
            count++;
        }
    }

    /* Allow moving vertically through a hole: both down and up */
    CellType current = building_get_cell(b, pos.x, pos.y, pos.z);
    if (current == CELL_HOLE_DESC || current == CELL_HOLE_ASC) {
        int nz_down = pos.z - 1;
        if (nz_down >= 0 && robot_cell_is_walkable(b, pos.x, pos.y, nz_down)) {
            out_neighbors[count].x = pos.x;
            out_neighbors[count].y = pos.y;
            out_neighbors[count].z = nz_down;
            count++;
        }

        int nz_up = pos.z + 1;
        if (nz_up < b->height && robot_cell_is_walkable(b, pos.x, pos.y, nz_up)) {
            out_neighbors[count].x = pos.x;
            out_neighbors[count].y = pos.y;
            out_neighbors[count].z = nz_up;
            count++;
        }
    }

    return count;
}

/* Generate neighbors on SAME FLOOR only (no vertical movement through holes) */
int robot_generate_neighbors_same_floor(Building *b, Position pos, Position out_neighbors[10])
{
    /* 4 cardinal directions only - stay on same floor */
    static const int dx[4] = {1, -1, 0, 0};
    static const int dy[4] = {0, 0, 1, -1};
    int count = 0;
    for (int i = 0; i < 4; i++) {
        int nx = pos.x + dx[i];
        int ny = pos.y + dy[i];
        int nz = pos.z;
        if (robot_cell_is_walkable(b, nx, ny, nz)) {
            out_neighbors[count].x = nx;
            out_neighbors[count].y = ny;
            out_neighbors[count].z = nz;
            count++;
        }
    }
    return count;
}

/* Compute simple sensor signals on current floor: higher when closer to nearest survivor */
void robot_update_sensors_current_floor(Robot *r, Building *b)
{
    if (!r || !b) return;
    int best_dist = 1e9;
    for (int y = 0; y < b->depth; y++) {
        for (int x = 0; x < b->width; x++) {
            if (building_get_cell(b, x, y, r->pos.z) == CELL_SURVIVOR) {
                int dx = x - r->pos.x;
                int dy = y - r->pos.y;
                int dist = abs(dx) + abs(dy); /* same floor */
                if (dist < best_dist) best_dist = dist;
            }
        }
    }
    if (best_dist == 1e9) {
        r->sensors.heat_signal = 0;
        r->sensors.co2_signal = 0;
    } else {
        /* Simple inverse relation; capped */
        int signal = (best_dist > 0) ? (1000 / best_dist) : 2000; /* stronger when closer */
        r->sensors.heat_signal = signal;
        r->sensors.co2_signal = signal;
    }
}
