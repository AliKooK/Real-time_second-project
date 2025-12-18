#include "grid_printer.h"
#include <stdio.h>

#define CELL_CHAR(type, visited, is_path, is_robot) \
    ((is_robot) ? 'R' : (is_path) ? '*' : (visited) ? '.' : \
     (type) == CELL_EMPTY ? ' ' : (type) == CELL_OBSTACLE ? '#' : \
     (type) == CELL_ENTRY ? 'E' : (type) == CELL_HOLE_DESC ? 'D' : \
     (type) == CELL_HOLE_ASC ? 'U' : (type) == CELL_SURVIVOR ? 'S' : '?')

void grid_print_input(Building *b)
{
    if (!b) return;

    printf("\n╔════════════════════════════════════════════════╗\n");
    printf("║          INPUT BUILDING GRID                  ║\n");
    printf("╚════════════════════════════════════════════════╝\n\n");

    printf("Legend: # = Obstacle, E = Entry, D = Descend Hole, U = Ascend Hole, S = Survivor, . = Empty\n\n");

    for (int z = b->height - 1; z >= 0; z--) {
        printf("Floor %d:\n", z);
        for (int y = 0; y < b->depth; y++) {
            printf("  ");
            for (int x = 0; x < b->width; x++) {
                CellType c = building_get_cell(b, x, y, z);
                char ch;
                if (c == CELL_EMPTY) ch = ' ';
                else if (c == CELL_OBSTACLE) ch = '#';
                else if (c == CELL_ENTRY) ch = 'E';
                else if (c == CELL_HOLE_DESC) ch = 'D';
                else if (c == CELL_HOLE_ASC) ch = 'U';
                else if (c == CELL_SURVIVOR) ch = 'S';
                else ch = '?';
                printf("%c", ch);
            }
            printf("\n");
        }
        printf("\n");
    }
}

void grid_print_output(Building *b, Robot *r, uint8_t *visited, const char *algorithm_name)
{
    if (!b || !r) return;

    printf("\n╔════════════════════════════════════════════════╗\n");
    printf("║      OUTPUT GRID: %s                      ║\n", algorithm_name);
    printf("╚════════════════════════════════════════════════╝\n\n");

    printf("Legend: R = Robot, * = Path, . = Visited, # = Obstacle, E = Entry, D = Descend Hole, U = Ascend Hole, S = Survivor, ~ = Empty\n");
    printf("Robot final position: (%d, %d, floor %d)\n", r->pos.x, r->pos.y, r->pos.z);
    printf("Steps taken: %lu, Fed survivors: %lu\n\n", r->steps_taken, r->fed_count);

    for (int z = b->height - 1; z >= 0; z--) {
        printf("Floor %d:\n", z);
        for (int y = 0; y < b->depth; y++) {
            printf("  ");
            for (int x = 0; x < b->width; x++) {
                CellType c = building_get_cell(b, x, y, z);
                int idx = z * b->depth * b->width + y * b->width + x;
                int is_visited = visited ? visited[idx] : 0;
                int is_robot = (r->pos.x == x && r->pos.y == y && r->pos.z == z);
                int is_fed = robot_has_fed(r, x, y, z);

                char ch;
                if (is_robot) ch = 'R';
                else if (is_fed) ch = 'X';  /* marked as fed */
                else if (c == CELL_OBSTACLE) ch = '#';
                else if (c == CELL_ENTRY) ch = 'E';
                else if (c == CELL_HOLE_DESC) ch = 'D';
                else if (c == CELL_HOLE_ASC) ch = 'U';
                else if (c == CELL_SURVIVOR) ch = 'S';
                else if (is_visited) ch = '.';
                else ch = '~';

                printf("%c", ch);
            }
            printf("\n");
        }
        printf("\n");
    }
}
