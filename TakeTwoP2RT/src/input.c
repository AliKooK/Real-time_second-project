#include "input.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

/* Skip comment lines (lines starting with #) and empty lines */
static void skip_comments(void) {
    int c;
    while ((c = getchar()) != EOF) {
        if (c == '#') {
            /* Skip until end of line */
            while ((c = getchar()) != EOF && c != '\n');
        } else if (c == '\n' || c == ' ' || c == '\t' || c == '\r') {
            /* Skip whitespace */
            continue;
        } else {
            /* Put back the non-comment character */
            ungetc(c, stdin);
            break;
        }
    }
}

/* Read an integer, skipping comments */
static int read_int_skip_comments(void) {
    skip_comments();
    int val = 0;
    if (scanf("%d", &val) != 1) {
        return -1;
    }
    return val;
}

void input_print_menu(void)
{
    printf("\n");
    printf("╔════════════════════════════════════════════════╗\n");
    printf("║     RESCUE ROBOT 3D BUILDING EXPLORER          ║\n");
    printf("║              (Take Two P2RT)                   ║\n");
    printf("╚════════════════════════════════════════════════╝\n\n");
}

static int read_int_with_prompt(const char *prompt, int default_val) {
    int val = default_val;
    printf("%s (default %d): ", prompt, default_val);
    fflush(stdout);
    skip_comments();
    if (scanf("%d", &val) != 1) {
        val = default_val;
    }
    return val;
}

/* Get user parameters */
UserInput* input_get_parameters(void)
{
    UserInput *inp = (UserInput *)malloc(sizeof(UserInput));
    if (!inp) return NULL;
    
    input_print_menu();
    
    printf("Enter building dimensions and parameters:\n\n");
    
    printf("Width (X dimension) [5-100]: ");
    inp->width = read_int_skip_comments();
    if (inp->width < 0) {
        fprintf(stderr, "Invalid input for width\n");
        free(inp);
        return NULL;
    }
    
    printf("Depth (Y dimension) [5-100]: ");
    inp->depth = read_int_skip_comments();
    if (inp->depth < 0) {
        fprintf(stderr, "Invalid input for depth\n");
        free(inp);
        return NULL;
    }
    
    printf("Height (# of floors) [2-20]: ");
    inp->height = read_int_skip_comments();
    if (inp->height < 0) {
        fprintf(stderr, "Invalid input for height\n");
        free(inp);
        return NULL;
    }
    
    printf("Obstacle Ratio %% [10-80]: ");
    inp->obstacle_ratio = read_int_skip_comments();
    if (inp->obstacle_ratio < 0) {
        fprintf(stderr, "Invalid input for obstacle ratio\n");
        free(inp);
        return NULL;
    }
    
    printf("Number of Survivors [1-100]: ");
    inp->num_survivors = read_int_skip_comments();
    if (inp->num_survivors < 0) {
        fprintf(stderr, "Invalid input for survivors\n");
        free(inp);
        return NULL;
    }
    
    /* Validate input */
    input_validate(inp);
    
    return inp;
}

static double read_double_with_prompt(const char *prompt, double default_val) {
    double val = default_val;
    printf("%s (default %0.3f): ", prompt, default_val);
    fflush(stdout);
    skip_comments();
    if (scanf("%lf", &val) != 1) {
        val = default_val;
    }
    return val;
}

PlannerConfig input_get_planner_config(UserInput *inp) {
    (void)inp; /* currently unused but kept for future constraints */

    PlannerConfig cfg;
    printf("\n--- Planner Configuration ---\n");
    printf("Choose algorithm: 0 = A*, 1 = GA, 2 = Both: ");
    cfg.algorithm_choice = read_int_skip_comments();
    if (cfg.algorithm_choice < 0 || cfg.algorithm_choice > 2) {
        cfg.algorithm_choice = 0;
    }

    /* Defaults tuned for small grids; user can override. */
    cfg.ga_population = read_int_with_prompt("GA population size", 50);
    if (cfg.ga_population < 4) cfg.ga_population = 4;

    cfg.ga_generations = read_int_with_prompt("GA generations", 100);
    if (cfg.ga_generations < 1) cfg.ga_generations = 1;

    cfg.ga_mutation_rate = read_double_with_prompt("GA mutation rate (0-1)", 0.05);
    if (cfg.ga_mutation_rate < 0.0) cfg.ga_mutation_rate = 0.0;
    if (cfg.ga_mutation_rate > 1.0) cfg.ga_mutation_rate = 1.0;

    cfg.ga_crossover_rate = read_double_with_prompt("GA crossover rate (0-1)", 0.80);
    if (cfg.ga_crossover_rate < 0.0) cfg.ga_crossover_rate = 0.0;
    if (cfg.ga_crossover_rate > 1.0) cfg.ga_crossover_rate = 1.0;

    cfg.ga_elitism_rate = read_double_with_prompt("GA elitism rate (0-1, default 0.10 = top 10%)", 0.10);
    if (cfg.ga_elitism_rate < 0.0) cfg.ga_elitism_rate = 0.0;
    if (cfg.ga_elitism_rate > 0.5) cfg.ga_elitism_rate = 0.5;  /* Cap at 50% to ensure evolution */

    /* Simple heuristic for waypoint count: ~10% of floor cells capped to 50. */
    int floor_cells = 0;
    if (inp) {
        floor_cells = inp->width * inp->depth;
    }
    int suggested_waypoints = floor_cells > 0 ? (floor_cells / 10) : 10;
    if (suggested_waypoints < 5) suggested_waypoints = 5;
    if (suggested_waypoints > 50) suggested_waypoints = 50;
    cfg.ga_waypoints = read_int_with_prompt("GA waypoint count", suggested_waypoints);
    if (cfg.ga_waypoints < 3) cfg.ga_waypoints = 3;

    printf("\n--- Fitness Weights ---\n");
    cfg.w1_survivors = read_double_with_prompt("Weight w1 (survivors fed)", 5.0);
    cfg.w2_coverage = read_double_with_prompt("Weight w2 (coverage)", 2.0);
    cfg.w3_length   = read_double_with_prompt("Weight w3 (path length penalty)", 1.0);
    cfg.w4_risk     = read_double_with_prompt("Weight w4 (risk/time penalty)", 1.0);

    printf("\n--- A* Coverage Time Budget ---\n");
    printf("Recommended: 5 min at ~300 steps/sec = ~90000 steps. (default 100000): ");
    fflush(stdout);
    cfg.astar_max_steps = read_int_skip_comments();
    if (cfg.astar_max_steps < 1000) cfg.astar_max_steps = 1000;
    if (cfg.astar_max_steps > 1000000) cfg.astar_max_steps = 1000000;

    printf("\n--- Multi-Robot Configuration ---\n");
    cfg.num_robots = read_int_with_prompt("Number of robots (1-8, same for A* and GA)", 1);
    if (cfg.num_robots < 1) cfg.num_robots = 1;
    if (cfg.num_robots > 8) cfg.num_robots = 8;

    printf("\nPlanner selection: %s\n", cfg.algorithm_choice == 0 ? "A*" : (cfg.algorithm_choice == 1 ? "GA" : "Both"));
    printf("Number of robots: %d\n", cfg.num_robots);
    printf("GA params -> pop: %d, gens: %d, mutation: %.3f, crossover: %.3f, elitism: %.3f, waypoints: %d\n",
           cfg.ga_population, cfg.ga_generations, cfg.ga_mutation_rate, cfg.ga_crossover_rate, cfg.ga_elitism_rate, cfg.ga_waypoints);
    printf("Weights -> w1: %.2f, w2: %.2f, w3: %.2f, w4: %.2f\n",
           cfg.w1_survivors, cfg.w2_coverage, cfg.w3_length, cfg.w4_risk);

    return cfg;
}

/* Validate input parameters */
void input_validate(UserInput *inp)
{
    if (inp->width < 5) inp->width = 5;
    if (inp->width > 100) inp->width = 100;
    
    if (inp->depth < 5) inp->depth = 5;
    if (inp->depth > 100) inp->depth = 100;
    
    if (inp->height < 2) inp->height = 2;
    if (inp->height > 20) inp->height = 20;
    
    if (inp->obstacle_ratio < 10) inp->obstacle_ratio = 10;
    if (inp->obstacle_ratio > 80) inp->obstacle_ratio = 80;
    
    if (inp->num_survivors < 1) inp->num_survivors = 1;
    if (inp->num_survivors > 100) inp->num_survivors = 100;
    
    /* Ensure survivors don't exceed empty cells */
    int total_cells = inp->width * inp->depth * inp->height;
    int max_survivors = (total_cells * (100 - inp->obstacle_ratio)) / 100;
    if (inp->num_survivors > max_survivors) {
        inp->num_survivors = max_survivors > 0 ? max_survivors : 1;
    }
}

/* Destroy input structure */
void input_destroy(UserInput *inp)
{
    if (inp) free(inp);
}
