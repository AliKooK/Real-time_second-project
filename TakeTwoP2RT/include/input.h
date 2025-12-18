#ifndef INPUT_H
#define INPUT_H

typedef struct {
    int width;
    int depth;
    int height;
    int num_survivors;
    int obstacle_ratio;
} UserInput;

typedef struct {
    /* Algorithm choice: 0 = A*, 1 = GA, 2 = Both */
    int algorithm_choice;
    int ga_population;
    int ga_generations;
    double ga_mutation_rate;
    double ga_crossover_rate;
    double ga_elitism_rate;  /* Percentage of top chromosomes to preserve (0.0-1.0, default 0.10) */
    int ga_waypoints;
    /* Fitness weights */
    double w1_survivors;
    double w2_coverage;
    double w3_length;
    double w4_risk;
    /* A* coverage time budget in steps (5 min ~ 300 steps/sec) */
    int astar_max_steps;
    /* Multi-robot configuration */
    int num_robots;  /* Number of robots (1-8, same for both algorithms) */
} PlannerConfig;

/* Function declarations */
UserInput* input_get_parameters(void);
void input_validate(UserInput *inp);
void input_destroy(UserInput *inp);
void input_print_menu(void);

PlannerConfig input_get_planner_config(UserInput *inp);


#endif
