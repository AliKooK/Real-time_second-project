#ifndef GRID_PRINTER_H
#define GRID_PRINTER_H

#include "building.h"
#include "robot.h"
#include "input.h"

/* Print the input building grid (generated, before algorithms run) */
void grid_print_input(Building *b);

/* Print the output grid showing algorithm results: path, visited cells, robot position, fed survivors */
void grid_print_output(Building *b, Robot *r, uint8_t *visited, const char *algorithm_name);

#endif /* GRID_PRINTER_H */
