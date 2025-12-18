#include "output.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <sys/stat.h>
#include <sys/types.h>

static int mkdir_if_missing(const char *dir)
{
    if (!dir || !dir[0]) return 0;
    if (mkdir(dir, 0777) == 0) return 1;
    if (errno == EEXIST) return 1;
    return 0;
}

int output_should_export(void)
{
    const char *v = getenv("P2RT_EXPORT");
    return (v && v[0] != '\0');
}

const char *output_get_dir(void)
{
    const char *d = getenv("P2RT_OUTPUT_DIR");
    if (d && d[0] != '\0') return d;
    return "p2rt_output";
}

static void join_path(char *out, size_t out_sz, const char *dir, const char *file)
{
    if (!out || out_sz == 0) return;
    if (!dir) dir = ".";
    if (!file) file = "";

    size_t len = strlen(dir);
    if (len > 0 && dir[len - 1] == '/') {
        snprintf(out, out_sz, "%s%s", dir, file);
    } else {
        snprintf(out, out_sz, "%s/%s", dir, file);
    }
}

static int write_trace_csv(const char *path, const AlgorithmTrace *trace)
{
    if (!path || !trace) return 0;

    FILE *f = fopen(path, "w");
    if (!f) return 0;

    fprintf(f, "time_step,robot_id,x,y,z,heat,co2,survivors_fed,food_stock,action\n");
    for (int i = 0; i < trace->step_count; i++) {
        const StepRecord *s = &trace->steps[i];
        fprintf(f, "%d,%d,%d,%d,%d,%d,%d,%d,%d,%s\n",
                s->time_step,
                s->robot_id,
                s->x, s->y, s->z,
                s->heat_signal,
                s->co2_signal,
                s->survivors_fed,
                s->food_stock,
                s->action);
    }

    fclose(f);
    return 1;
}

static const char *winner_from_stats(const SimulationStats *a, const SimulationStats *g)
{
    if (!a || !g) return "Unknown";
    if (a->survivors_fed > g->survivors_fed) return "A*";
    if (g->survivors_fed > a->survivors_fed) return "GA";

    int a_ms = a->steps_makespan > 0 ? a->steps_makespan : a->steps_taken;
    int g_ms = g->steps_makespan > 0 ? g->steps_makespan : g->steps_taken;
    if (a_ms < g_ms) return "A* (lower makespan)";
    if (g_ms < a_ms) return "GA (lower makespan)";

    if (a->runtime_ms > 0.0 && g->runtime_ms > 0.0) {
        return (a->runtime_ms <= g->runtime_ms) ? "A* (faster)" : "GA (faster)";
    }

    return "Tie";
}

static void write_stats(FILE *f, const char *name, const SimulationStats *s, int is_multi)
{
    if (!f || !name || !s) return;

    int makespan = s->steps_makespan > 0 ? s->steps_makespan : s->steps_taken;
    int sum_steps = s->steps_sum > 0 ? s->steps_sum : s->steps_taken;

    fprintf(f, "[%s]\n", name);
    fprintf(f, "survivors_fed=%d\n", s->survivors_fed);
    fprintf(f, "survivors_total=%d\n", s->survivors_total);
    fprintf(f, "unreachable_survivors=%d\n", s->unreachable_survivors);
    fprintf(f, "num_robots=%d\n", s->num_robots ? s->num_robots : 1);
    fprintf(f, "steps_makespan=%d\n", makespan);
    if (is_multi) fprintf(f, "steps_sum=%d\n", sum_steps);
    fprintf(f, "visited_cells=%d\n", s->visited_cells);
    fprintf(f, "walkable_cells=%d\n", s->walkable_cells);
    fprintf(f, "coverage_ratio=%.6f\n", s->coverage_ratio);
    fprintf(f, "runtime_ms=%.3f\n", s->runtime_ms);

    if (is_multi) {
        fprintf(f, "acquire_attempts=%d\n", s->acquire_attempts);
        fprintf(f, "acquire_failures=%d\n", s->acquire_failures);
        fprintf(f, "blocked_moves=%d\n", s->blocked_moves);
    }

    fprintf(f, "\n");
}

int output_export_all(const char *out_dir, const Building *b, const PlannerConfig *cfg, const SimulationComparison *cmp)
{
    if (!out_dir || !b || !cfg || !cmp) return 0;

    if (!mkdir_if_missing(out_dir)) {
        return 0;
    }

    int is_multi = (cfg->num_robots > 1);

    /* summary.txt */
    char summary_path[512];
    join_path(summary_path, sizeof(summary_path), out_dir, "summary.txt");

    FILE *f = fopen(summary_path, "w");
    if (!f) return 0;

    fprintf(f, "TakeTwoP2RT Export\n");
    fprintf(f, "width=%d\n", b->width);
    fprintf(f, "depth=%d\n", b->depth);
    fprintf(f, "height=%d\n", b->height);
    fprintf(f, "obstacle_ratio=%d\n", b->obstacle_ratio);
    fprintf(f, "survivors=%d\n", b->num_survivors);
    fprintf(f, "algorithm_choice=%d\n", cfg->algorithm_choice);
    fprintf(f, "num_robots=%d\n", cfg->num_robots);
    fprintf(f, "astar_max_steps=%d\n", cfg->astar_max_steps);
    fprintf(f, "ga_population=%d\n", cfg->ga_population);
    fprintf(f, "ga_generations=%d\n", cfg->ga_generations);
    fprintf(f, "ga_mutation_rate=%.6f\n", cfg->ga_mutation_rate);
    fprintf(f, "ga_crossover_rate=%.6f\n", cfg->ga_crossover_rate);
    fprintf(f, "ga_waypoints=%d\n", cfg->ga_waypoints);
    fprintf(f, "w1_survivors=%.6f\n", cfg->w1_survivors);
    fprintf(f, "w2_coverage=%.6f\n", cfg->w2_coverage);
    fprintf(f, "w3_length=%.6f\n", cfg->w3_length);
    fprintf(f, "w4_risk=%.6f\n", cfg->w4_risk);
    fprintf(f, "winner=%s\n\n", winner_from_stats(&cmp->astar_stats, &cmp->ga_stats));

    write_stats(f, "A_STAR", &cmp->astar_stats, is_multi);
    write_stats(f, "GA", &cmp->ga_stats, is_multi);

    fclose(f);

    /* Traces */
    if (!is_multi) {
        char p1[512];
        char p2[512];
        join_path(p1, sizeof(p1), out_dir, "trace_astar.csv");
        join_path(p2, sizeof(p2), out_dir, "trace_ga.csv");
        (void)write_trace_csv(p1, &cmp->astar_trace);
        (void)write_trace_csv(p2, &cmp->ga_trace);
    } else {
        for (int r = 0; r < cfg->num_robots; r++) {
            char name_a[64];
            char name_g[64];
            snprintf(name_a, sizeof(name_a), "trace_astar_r%d.csv", r + 1);
            snprintf(name_g, sizeof(name_g), "trace_ga_r%d.csv", r + 1);

            char p1[512];
            char p2[512];
            join_path(p1, sizeof(p1), out_dir, name_a);
            join_path(p2, sizeof(p2), out_dir, name_g);
            (void)write_trace_csv(p1, &cmp->astar_traces[r]);
            (void)write_trace_csv(p2, &cmp->ga_traces[r]);
        }
    }

    return 1;
}
