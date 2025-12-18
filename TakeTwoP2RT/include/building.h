#ifndef BUILDING_H
#define BUILDING_H

#include <stdint.h>

/* Cell type definitions */
typedef enum {
    CELL_EMPTY = 0,           /* Non-obstacle walkable cell */
    CELL_OBSTACLE = 1,        /* Wall/blocked cell */
    CELL_ENTRY = 2,           /* Entry/exit point (edge cell) */
    CELL_HOLE_DESC = 3,       /* Hole on upper floor (descend from here) */
    CELL_HOLE_ASC = 4,        /* Hole on lower floor (ascend from here) */
    CELL_SURVIVOR = 5         /* Survivor location */
} CellType;

/* Pre-computed sensor readings for each cell */
typedef struct {
    int heat_signal;          /* Heat sensor value at this cell */
    int co2_signal;           /* CO2 sensor value at this cell */
} SensorReading;

/* 3D Building structure */
typedef struct {
    int width;                 /* X dimension */
    int depth;                 /* Y dimension */
    int height;                /* Z dimension (number of floors) */
    int num_survivors;         /* Total survivors in building */
    int obstacle_ratio;        /* Percentage of obstacle cells (0-100) */
    CellType ***grid;          /* 3D grid [z][y][x] */
    SensorReading ***sensors;  /* Pre-computed sensor readings [z][y][x] */
    int **entries_per_floor;   /* entries_per_floor[z] = array of entry x-coords */
    int *entry_count;          /* entry_count[z] = count of entries on floor z */
} Building;

/* Function declarations */
Building* building_create(int width, int depth, int height, int num_survivors, int obstacle_ratio);
void building_destroy(Building *b);
void building_generate(Building *b);
CellType building_get_cell(Building *b, int x, int y, int z);
void building_set_cell(Building *b, int x, int y, int z, CellType type);
int building_is_edge_cell(int x, int y, int width, int depth);
void building_print_info(Building *b);

/* Sensor grid functions */
void building_compute_sensor_grid(Building *b);
SensorReading building_get_sensor(Building *b, int x, int y, int z);

#endif
