#include "building.h"
#include "visualization.h"
#include "input.h"
#include "simulation.h"
#include "output.h"
#include "grid_printer.h"
#include <SDL2/SDL.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <time.h>
#include <unistd.h>

static void print_stats_block(const char *name, const SimulationStats *s, int is_multi_robot)
{
    if (!s) return;

    int makespan = s->steps_makespan > 0 ? s->steps_makespan : s->steps_taken;
    int sum_steps = s->steps_sum > 0 ? s->steps_sum : s->steps_taken;

    printf("%s:\n", name);
    printf("  Survivors fed: %d/%d\n", s->survivors_fed, s->survivors_total);
    printf("  Steps (makespan): %d\n", makespan);
    if (is_multi_robot) {
        printf("  Steps (sum): %d\n", sum_steps);
    }
    printf("  Visited cells: %d", s->visited_cells);
    if (s->walkable_cells > 0) {
        printf("/%d (coverage %.3f)", s->walkable_cells, s->coverage_ratio);
    }
    printf("\n");
    if (s->runtime_ms > 0.0) {
        printf("  Runtime: %.2f ms\n", s->runtime_ms);
    }
    printf("  Number of robots: %d\n", s->num_robots ? s->num_robots : 1);
    printf("  Unreachable survivors: %d\n", s->unreachable_survivors);

    if (is_multi_robot) {
        printf("  IPC contention: acquire attempts=%d, failures=%d, blocked moves=%d\n",
               s->acquire_attempts, s->acquire_failures, s->blocked_moves);
    }
    printf("\n");
}

int main(int argc, char *argv[])
{
    srand((unsigned int)time(NULL));

    /* Headless/export controls (non-interactive friendly).
     * - --headless: skip SDL visualization entirely and exit after results
     * - --export:   write p2rt_output artifacts (summary + traces)
     * - --output-dir=DIR: output directory for exports
     * - Positional arg (first non-flag): configuration file path
     * Env vars still supported: P2RT_HEADLESS, P2RT_EXPORT, P2RT_OUTPUT_DIR
     */
    int headless = 0;
    int force_gui = 0;
    int export_enabled = 0;
    const char *output_dir = NULL;
    const char *input_file = NULL;

    int override_max_steps = -1;
    int override_num_robots = -1;
    int override_ga_pop = -1;
    int override_ga_gens = -1;
    int override_ga_waypoints = -1;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--headless") == 0) {
            headless = 1;
        } else if (strcmp(argv[i], "--gui") == 0 || strcmp(argv[i], "--force-gui") == 0) {
            force_gui = 1;
        } else if (strcmp(argv[i], "--export") == 0) {
            export_enabled = 1;
        } else if (strncmp(argv[i], "--output-dir=", 13) == 0) {
            output_dir = argv[i] + 13;
        } else if (strncmp(argv[i], "--input-file=", 13) == 0) {
            input_file = argv[i] + 13;
        } else if (strncmp(argv[i], "--max-steps=", 12) == 0) {
            override_max_steps = atoi(argv[i] + 12);
        } else if (strncmp(argv[i], "--robots=", 9) == 0) {
            override_num_robots = atoi(argv[i] + 9);
        } else if (strncmp(argv[i], "--ga-pop=", 9) == 0) {
            override_ga_pop = atoi(argv[i] + 9);
        } else if (strncmp(argv[i], "--ga-gens=", 10) == 0) {
            override_ga_gens = atoi(argv[i] + 10);
        } else if (strncmp(argv[i], "--ga-waypoints=", 15) == 0) {
            override_ga_waypoints = atoi(argv[i] + 15);
        } else if (argv[i][0] != '-' && !input_file) {
            /* Positional argument: treat as config file path */
            input_file = argv[i];
        }
    }

    const char *headless_env = getenv("P2RT_HEADLESS");
    if (!headless && headless_env && headless_env[0] != '\0') headless = 1;
    if (!headless && !isatty(STDIN_FILENO) && !input_file) {
        /* Only auto-enable headless when stdin is piped AND no input file given.
         * If input file is provided as argument, we can still show visualization. */
        headless = 1;
    }
    if (force_gui) headless = 0;
    
    /* If using pipe input without --gui, inform user */
    if (headless && !isatty(STDIN_FILENO) && !force_gui) {
        fprintf(stderr, "Note: Running in headless mode (stdin is not a terminal).\n");
        fprintf(stderr, "      To enable visualization, use: ./bin/p2rt <config_file>\n");
        fprintf(stderr, "      Or add --gui flag: ./bin/p2rt --gui < input.txt\n\n");
    }

    if (!export_enabled && output_should_export()) export_enabled = 1;
    if (!output_dir) output_dir = output_get_dir();

    /* Optional input file: redirect stdin from file, but allow --gui to still show SDL. */
    if (input_file && input_file[0] != '\0') {
        if (!freopen(input_file, "r", stdin)) {
            fprintf(stderr, "Failed to open input file '%s': %s\n", input_file, strerror(errno));
            return EXIT_FAILURE;
        }
    }
    
    int sdl_inited = 0;
    if (!headless) {
        /* Initialize SDL only when visualization is needed */
        if (SDL_Init(SDL_INIT_VIDEO) < 0) {
            fprintf(stderr, "Failed to initialize SDL: %s\n", SDL_GetError());
            return EXIT_FAILURE;
        }
        sdl_inited = 1;
    }
    
    /* Get user input */
    UserInput *input = input_get_parameters();
    if (!input) {
        fprintf(stderr, "Failed to get user input\n");
        if (sdl_inited) SDL_Quit();
        return EXIT_FAILURE;
    }

    /* Planner configuration */
    PlannerConfig planner_cfg = input_get_planner_config(input);
    (void)planner_cfg; /* placeholder until planners are wired in */

    /* Optional CLI overrides (useful for quick headless runs/grading scripts) */
    if (override_max_steps > 0) {
        planner_cfg.astar_max_steps = override_max_steps;
    }
    if (override_num_robots > 0) {
        planner_cfg.num_robots = override_num_robots;
        if (planner_cfg.num_robots < 1) planner_cfg.num_robots = 1;
        if (planner_cfg.num_robots > 8) planner_cfg.num_robots = 8;
    }
    if (override_ga_pop > 0) {
        planner_cfg.ga_population = override_ga_pop;
        if (planner_cfg.ga_population < 4) planner_cfg.ga_population = 4;
    }
    if (override_ga_gens > 0) {
        planner_cfg.ga_generations = override_ga_gens;
        if (planner_cfg.ga_generations < 1) planner_cfg.ga_generations = 1;
    }
    if (override_ga_waypoints > 0) {
        planner_cfg.ga_waypoints = override_ga_waypoints;
        if (planner_cfg.ga_waypoints < 3) planner_cfg.ga_waypoints = 3;
    }
    
    printf("\n");
    printf("╔════════════════════════════════════════════════╗\n");
    printf("║         GENERATING BUILDING STRUCTURE          ║\n");
    printf("╚════════════════════════════════════════════════╝\n\n");
    printf("Creating %d x %d x %d building with %d%% obstacles...\n",
           input->width, input->depth, input->height, input->obstacle_ratio);
    printf("Placing %d survivors...\n", input->num_survivors);
    
    /* Create building */
    Building *building = building_create(
        input->width,
        input->depth,
        input->height,
        input->num_survivors,
        input->obstacle_ratio
    );
    
    if (!building) {
        fprintf(stderr, "Failed to create building\n");
        input_destroy(input);
        if (sdl_inited) SDL_Quit();
        return EXIT_FAILURE;
    }
    
    /* Generate building structure */
    building_generate(building);
    
    /* Print building info */
    building_print_info(building);

    /* Print input grid */
    grid_print_input(building);

    /* Run algorithm comparison (single or multi-robot) */
    SimulationComparison cmp;
    int comparison_success = 0;
    
    if (planner_cfg.num_robots > 1) {
        /* Multi-robot mode */
        printf("Using multi-robot mode with %d robots...\n\n", planner_cfg.num_robots);
        comparison_success = run_multi_robot_comparison(building, &planner_cfg, &cmp);
    } else {
        /* Single robot mode (original) */
        comparison_success = run_algorithm_comparison(building, &planner_cfg, &cmp);
    }
    
    if (comparison_success) {
        printf("╔════════════════════════════════════════════════╗\n");
        printf("║         ALGORITHM COMPARISON RESULTS           ║\n");
        printf("╚════════════════════════════════════════════════╝\n\n");
        int is_multi = (planner_cfg.num_robots > 1);
        print_stats_block("A* (Exhaustive Coverage)", &cmp.astar_stats, is_multi);
        print_stats_block(is_multi ? "GA (Sensor Exploration)" : "GA (Survivor-Seeking)", &cmp.ga_stats, is_multi);

        /* Determine winner */
        const char *winner;
        if (cmp.astar_stats.survivors_fed > cmp.ga_stats.survivors_fed) {
            winner = "A*";
        } else if (cmp.ga_stats.survivors_fed > cmp.astar_stats.survivors_fed) {
            winner = "GA";
        } else {
            /* Tie - smaller makespan wins (multi-robot: makespan is the fairer metric) */
            int a_ms = cmp.astar_stats.steps_makespan > 0 ? cmp.astar_stats.steps_makespan : cmp.astar_stats.steps_taken;
            int g_ms = cmp.ga_stats.steps_makespan > 0 ? cmp.ga_stats.steps_makespan : cmp.ga_stats.steps_taken;
            if (a_ms < g_ms) {
                winner = "A* (lower makespan)";
            } else if (g_ms < a_ms) {
                winner = "GA (lower makespan)";
            } else {
                /* Second tie-break: runtime */
                if (cmp.astar_stats.runtime_ms > 0.0 && cmp.ga_stats.runtime_ms > 0.0) {
                    winner = (cmp.astar_stats.runtime_ms <= cmp.ga_stats.runtime_ms)
                        ? "A* (faster)" : "GA (faster)";
                } else {
                    winner = "Tie";
                }
            }
        }
        printf("Winner: %s\n\n", winner);

        /* Print output grids for both algorithms (single-robot only) */
        if (planner_cfg.num_robots == 1) {
            grid_print_output(building, cmp.astar_robot, cmp.astar_visited, "A* (Exhaustive Coverage)");
            grid_print_output(building, cmp.ga_robot, cmp.ga_visited, "GA (Survivor-Seeking)");
            
            /* Print step-by-step traces with time and sensor readings (terminal) */
            print_algorithm_trace("A* (Exhaustive Coverage)", &cmp.astar_trace);
            print_algorithm_trace("GA (Survivor-Seeking)", &cmp.ga_trace);
        } else {
            printf("(Multi-robot output grids shown in visualization)\n\n");
        }

        /* Optional: export results/traces to files (no prompts; controlled via env vars) */
        if (export_enabled) {
            if (output_export_all(output_dir, building, &planner_cfg, &cmp)) {
                printf("Exported run artifacts to: %s\n\n", output_dir);
            } else {
                printf("Warning: failed to export run artifacts (dir: %s)\n\n", output_dir);
            }
        }
    } else {
        printf("Algorithm comparison failed.\n\n");
    }

    /* Headless mode: stop here (no SDL window / replay loop) */
    if (headless) {
        cleanup_comparison(&cmp, building);
        building_destroy(building);
        input_destroy(input);
        if (sdl_inited) SDL_Quit();
        return comparison_success ? EXIT_SUCCESS : EXIT_FAILURE;
    }
    
    printf("Initializing visual replay...\n\n");
    
    /* Create visualizer */
    Visualizer *visualizer = visualizer_create(1600, 1000, building);
    if (!visualizer) {
        fprintf(stderr, "Failed to create visualizer\n");
        cleanup_comparison(&cmp, building);
        building_destroy(building);
        input_destroy(input);
        if (sdl_inited) SDL_Quit();
        return EXIT_FAILURE;
    }
    
    /* Set traces for visual replay */
    if (planner_cfg.num_robots > 1) {
        /* Multi-robot mode */
        visualizer_set_multi_traces(visualizer, 
                                   cmp.astar_traces, cmp.ga_traces, 
                                   planner_cfg.num_robots);
        printf("Multi-robot visualization enabled (%d robots)\n", planner_cfg.num_robots);
    } else {
        /* Single-robot mode */
        visualizer_set_traces(visualizer, &cmp.astar_trace, &cmp.ga_trace);
    }
    
    /* Print controls */
    printf("╔════════════════════════════════════════════════╗\n");
    printf("║           STEP-BY-STEP REPLAY CONTROLS         ║\n");
    printf("╠════════════════════════════════════════════════╣\n");
    printf("║ RIGHT Arrow        : Next step                 ║\n");
    printf("║ LEFT Arrow         : Previous step             ║\n");
    printf("║ SPACE              : Play / Pause auto-replay  ║\n");
    printf("║ TAB                : Switch A* <-> GA          ║\n");
    printf("║ HOME               : Jump to first step        ║\n");
    printf("║ END                : Jump to last step         ║\n");
    printf("║ +/-                : Speed up/down             ║\n");
    printf("║ UP/DOWN Arrow      : Change floor              ║\n");
    if (planner_cfg.num_robots > 1) {
    printf("╠════════════════════════════════════════════════╣\n");
    printf("║ 1-8                : Follow Robot 1-8          ║\n");
    printf("║ 0                  : View All Robots           ║\n");
    }
    printf("╠════════════════════════════════════════════════╣\n");
    printf("║ ESC / Close Window : Exit                      ║\n");
    printf("╚════════════════════════════════════════════════╝\n\n");
    
    /* Main loop */
    int running = 1;
    int frame_count = 0;
    
    while (running) {
        visualizer_handle_input(visualizer, &running);
        visualizer_render(visualizer);
        
        frame_count++;
        if (frame_count % 60 == 0) {
            char title[256];
            snprintf(title, sizeof(title), "P2RT - Floor %d/%d | %.1f FPS",
                    visualizer->current_floor, building->height - 1, 60.0f);
            SDL_SetWindowTitle(visualizer->window, title);
        }
    }
    
    /* Cleanup */
    printf("\n");
    printf("╔════════════════════════════════════════════════╗\n");
    printf("║         SHUTTING DOWN VISUALIZER               ║\n");
    printf("╚════════════════════════════════════════════════╝\n\n");
    
    visualizer_destroy(visualizer);
    building_destroy(building);
    input_destroy(input);

    if (sdl_inited) SDL_Quit();
    
    return EXIT_SUCCESS;
}
