#include "building.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

/* Create a new building structure */
Building* building_create(int width, int depth, int height, int num_survivors, int obstacle_ratio)
{
    Building *b = (Building *)malloc(sizeof(Building));
    if (!b) return NULL;
    
    b->width = width;
    b->depth = depth;
    b->height = height;
    b->num_survivors = num_survivors;
    b->obstacle_ratio = obstacle_ratio;
    
    /* Allocate 3D grid [z][y][x] */
    b->grid = (CellType ***)malloc(height * sizeof(CellType **));
    if (!b->grid) {
        free(b);
        return NULL;
    }
    
    for (int z = 0; z < height; z++) {
        b->grid[z] = (CellType **)malloc(depth * sizeof(CellType *));
        if (!b->grid[z]) {
            for (int i = 0; i < z; i++) {
                for (int j = 0; j < depth; j++) free(b->grid[i][j]);
                free(b->grid[i]);
            }
            free(b->grid);
            free(b);
            return NULL;
        }
        
        for (int y = 0; y < depth; y++) {
            b->grid[z][y] = (CellType *)malloc(width * sizeof(CellType));
            if (!b->grid[z][y]) {
                for (int i = 0; i < z; i++) {
                    for (int j = 0; j < depth; j++) free(b->grid[i][j]);
                    free(b->grid[i]);
                }
                for (int j = 0; j < y; j++) free(b->grid[z][j]);
                free(b->grid[z]);
                free(b->grid);
                free(b);
                return NULL;
            }
        }
    }
    
    /* Initialize grid with empty cells */
    for (int z = 0; z < height; z++) {
        for (int y = 0; y < depth; y++) {
            for (int x = 0; x < width; x++) {
                b->grid[z][y][x] = CELL_EMPTY;
            }
        }
    }
    
    /* Allocate sensor grid [z][y][x] */
    b->sensors = (SensorReading ***)malloc(height * sizeof(SensorReading **));
    if (b->sensors) {
        for (int z = 0; z < height; z++) {
            b->sensors[z] = (SensorReading **)malloc(depth * sizeof(SensorReading *));
            if (b->sensors[z]) {
                for (int y = 0; y < depth; y++) {
                    b->sensors[z][y] = (SensorReading *)calloc(width, sizeof(SensorReading));
                }
            }
        }
    }
    
    /* Allocate entry tracking */
    b->entry_count = (int *)malloc(height * sizeof(int));
    b->entries_per_floor = (int **)malloc(height * sizeof(int *));
    for (int z = 0; z < height; z++) {
        b->entries_per_floor[z] = (int *)malloc(width * depth * sizeof(int));
        b->entry_count[z] = 0;
    }
    
    return b;
}

/* Destroy building and free memory */
void building_destroy(Building *b)
{
    if (!b) return;
    
    for (int z = 0; z < b->height; z++) {
        for (int y = 0; y < b->depth; y++) {
            free(b->grid[z][y]);
            if (b->sensors && b->sensors[z]) {
                free(b->sensors[z][y]);
            }
        }
        free(b->grid[z]);
        if (b->sensors) free(b->sensors[z]);
        free(b->entries_per_floor[z]);
    }
    free(b->grid);
    if (b->sensors) free(b->sensors);
    free(b->entries_per_floor);
    free(b->entry_count);
    free(b);
}

/* Check if coordinates are valid */
static int is_valid_coord(Building *b, int x, int y, int z)
{
    return x >= 0 && x < b->width && y >= 0 && y < b->depth && z >= 0 && z < b->height;
}

/* Check if cell is on the edge of a floor */
int building_is_edge_cell(int x, int y, int width, int depth)
{
    return (x == 0 || x == width - 1 || y == 0 || y == depth - 1);
}

/* Get cell type */
CellType building_get_cell(Building *b, int x, int y, int z)
{
    if (!is_valid_coord(b, x, y, z)) return CELL_OBSTACLE;
    return b->grid[z][y][x];
}

/* Set cell type */
void building_set_cell(Building *b, int x, int y, int z, CellType type)
{
    if (!is_valid_coord(b, x, y, z)) return;
    b->grid[z][y][x] = type;
}

/* Generate obstacles randomly */
static void generate_obstacles(Building *b)
{
    int total_cells = b->width * b->depth * b->height;
    int obstacle_count = (total_cells * b->obstacle_ratio) / 100;
    int placed = 0;
    
    while (placed < obstacle_count) {
        int x = rand() % b->width;
        int y = rand() % b->depth;
        int z = rand() % b->height;
        
        /* Don't block entry points on highest floor */
        if (z == b->height - 1 && building_is_edge_cell(x, y, b->width, b->depth)) {
            continue;
        }
        
        if (b->grid[z][y][x] == CELL_EMPTY) {
            b->grid[z][y][x] = CELL_OBSTACLE;
            placed++;
        }
    }
}

/* Generate exactly 1 entry per floor on building edges */
static void generate_entries(Building *b)
{
    /* Place exactly one entry on each floor */
    for (int z = 0; z < b->height; z++) {
        int placed = 0;
        int attempts = 0;
        int max_attempts = b->width * b->depth * 10;
        
        while (!placed && attempts < max_attempts) {
            int x = rand() % b->width;
            int y = rand() % b->depth;
            attempts++;
            
            /* Must be on edge and not an obstacle */
            if (building_is_edge_cell(x, y, b->width, b->depth) && 
                b->grid[z][y][x] != CELL_OBSTACLE) {
                b->grid[z][y][x] = CELL_ENTRY;
                b->entries_per_floor[z][b->entry_count[z]++] = x * b->depth + y;
                placed = 1;
            }
        }
        
        /* Fallback: find any edge cell that's not an obstacle */
        if (!placed) {
            for (int x = 0; x < b->width && !placed; x++) {
                for (int y = 0; y < b->depth && !placed; y++) {
                    if (building_is_edge_cell(x, y, b->width, b->depth) && 
                        b->grid[z][y][x] != CELL_OBSTACLE) {
                        b->grid[z][y][x] = CELL_ENTRY;
                        b->entries_per_floor[z][b->entry_count[z]++] = x * b->depth + y;
                        placed = 1;
                    }
                }
            }
        }
        
        /* Last resort: clear an obstacle on the edge */
        if (!placed) {
            for (int x = 0; x < b->width && !placed; x++) {
                for (int y = 0; y < b->depth && !placed; y++) {
                    if (building_is_edge_cell(x, y, b->width, b->depth)) {
                        b->grid[z][y][x] = CELL_ENTRY;
                        b->entries_per_floor[z][b->entry_count[z]++] = x * b->depth + y;
                        placed = 1;
                    }
                }
            }
        }
    }
}

/* Generate paired holes (descend on upper floor, ascend on lower floor) */
static void generate_holes(Building *b)
{
    for (int z = 1; z < b->height; z++) { /* Place top of hole at z; bottom at z-1 */
        /* ALWAYS place at least 1 hole to ensure floors are connected */
        int hole_count = 1 + rand() % 3; /* 1-3 holes per floor connection */
        int placed = 0;
        int attempts = 0;
        int max_attempts = b->width * b->depth * 2;

        while (placed < hole_count && attempts < max_attempts) {
            int x = rand() % b->width;
            int y = rand() % b->depth;
            attempts++;

            /* Top cell must be empty; bottom must not be an entry to avoid overwriting */
            if (b->grid[z][y][x] == CELL_EMPTY) {
                CellType below = building_get_cell(b, x, y, z - 1);
                if (below == CELL_ENTRY) {
                    continue; /* don't overwrite entries */
                }
                if (below == CELL_OBSTACLE) {
                    b->grid[z - 1][y][x] = CELL_EMPTY; /* clear obstacle below */
                }
                b->grid[z][y][x] = CELL_HOLE_DESC;
                b->grid[z - 1][y][x] = CELL_HOLE_ASC;
                placed++;
            }
        }
    }
}

/* Place survivors randomly */
static void place_survivors(Building *b)
{
    int placed = 0;
    
    while (placed < b->num_survivors) {
        int x = rand() % b->width;
        int y = rand() % b->depth;
        int z = rand() % b->height;
        
        /* Can only place on empty cells */
        if (b->grid[z][y][x] == CELL_EMPTY) {
            b->grid[z][y][x] = CELL_SURVIVOR;
            placed++;
        }
    }
}

/* Check if a cell has at least one walkable neighbor (4-directional) */
static int has_walkable_neighbor(Building *b, int x, int y, int z)
{
    static const int dx[4] = {1, -1, 0, 0};
    static const int dy[4] = {0, 0, 1, -1};
    
    for (int i = 0; i < 4; i++) {
        int nx = x + dx[i];
        int ny = y + dy[i];
        if (nx < 0 || nx >= b->width || ny < 0 || ny >= b->depth) continue;
        CellType c = b->grid[z][ny][nx];
        if (c == CELL_EMPTY || c == CELL_ENTRY || c == CELL_HOLE_DESC || c == CELL_HOLE_ASC) {
            return 1;
        }
    }
    return 0;
}

/* Ensure each entry has at least one walkable neighbor by clearing obstacles if needed */
static void ensure_usable_entries(Building *b)
{
    static const int dx[4] = {1, -1, 0, 0};
    static const int dy[4] = {0, 0, 1, -1};
    
    for (int z = 0; z < b->height; z++) {
        for (int y = 0; y < b->depth; y++) {
            for (int x = 0; x < b->width; x++) {
                if (b->grid[z][y][x] == CELL_ENTRY) {
                    if (!has_walkable_neighbor(b, x, y, z)) {
                        /* Entry is blocked - clear one adjacent obstacle */
                        for (int i = 0; i < 4; i++) {
                            int nx = x + dx[i];
                            int ny = y + dy[i];
                            if (nx < 0 || nx >= b->width || ny < 0 || ny >= b->depth) continue;
                            if (b->grid[z][ny][nx] == CELL_OBSTACLE) {
                                b->grid[z][ny][nx] = CELL_EMPTY;
                                break; /* Only need to clear one */
                            }
                        }
                    }
                }
            }
        }
    }
}

/* Main building generation function */
void building_generate(Building *b)
{
    srand((unsigned int)time(NULL));
    
    generate_obstacles(b);
    generate_entries(b);
    generate_holes(b);
    place_survivors(b);
    ensure_usable_entries(b); /* Ensure no entry is completely blocked */
    building_compute_sensor_grid(b); /* Pre-compute sensor readings for all cells */
}

/* Print building information */
void building_print_info(Building *b)
{
    printf("\n=== BUILDING INFORMATION ===\n");
    printf("Dimensions: %d x %d x %d (Width x Depth x Height)\n", b->width, b->depth, b->height);
    printf("Survivors: %d\n", b->num_survivors);
    printf("Obstacle Ratio: %d%%\n", b->obstacle_ratio);
    printf("Total Cells: %d\n", b->width * b->depth * b->height);
    printf("\nEntry Points by Floor:\n");
    for (int z = b->height - 1; z >= 0; z--) {
        printf("  Floor %d: %d entries\n", z, b->entry_count[z]);
    }
    printf("============================\n\n");
}

/* Compute sensor readings for every cell in the building
 * Sensor values are based on Manhattan distance to nearest survivor on SAME FLOOR
 * Higher values = closer to survivor */
void building_compute_sensor_grid(Building *b)
{
    if (!b || !b->sensors) return;
    
    for (int z = 0; z < b->height; z++) {
        /* Find all survivors on this floor first */
        int survivor_count = 0;
        int survivor_x[100], survivor_y[100]; /* Max 100 survivors per floor */
        
        for (int y = 0; y < b->depth; y++) {
            for (int x = 0; x < b->width; x++) {
                if (b->grid[z][y][x] == CELL_SURVIVOR && survivor_count < 100) {
                    survivor_x[survivor_count] = x;
                    survivor_y[survivor_count] = y;
                    survivor_count++;
                }
            }
        }
        
        /* Compute sensor values for each cell on this floor */
        for (int y = 0; y < b->depth; y++) {
            for (int x = 0; x < b->width; x++) {
                if (survivor_count == 0) {
                    /* No survivors on this floor */
                    b->sensors[z][y][x].heat_signal = 0;
                    b->sensors[z][y][x].co2_signal = 0;
                } else {
                    /* Find distance to nearest survivor */
                    int min_dist = 999999;
                    for (int s = 0; s < survivor_count; s++) {
                        int dx = x - survivor_x[s];
                        int dy = y - survivor_y[s];
                        int dist = (dx < 0 ? -dx : dx) + (dy < 0 ? -dy : dy);
                        if (dist < min_dist) min_dist = dist;
                    }
                    
                    /* Sensor signal: inverse of distance
                     * Adjacent (dist=1): signal = 1000
                     * dist=2: signal = 500
                     * dist=10: signal = 100
                     * etc. Capped at 2000 for dist=0 (shouldn't happen) */
                    int signal;
                    if (min_dist == 0) {
                        signal = 2000;  /* At survivor position (shouldn't be walkable) */
                    } else {
                        signal = 1000 / min_dist;
                    }
                    
                    b->sensors[z][y][x].heat_signal = signal;
                    b->sensors[z][y][x].co2_signal = signal;
                }
            }
        }
    }
}

/* Get sensor reading at a specific cell */
SensorReading building_get_sensor(Building *b, int x, int y, int z)
{
    SensorReading empty = {0, 0};
    if (!b || !b->sensors) return empty;
    if (x < 0 || x >= b->width || y < 0 || y >= b->depth || z < 0 || z >= b->height) {
        return empty;
    }
    return b->sensors[z][y][x];
}
