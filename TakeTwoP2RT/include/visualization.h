#ifndef VISUALIZATION_H
#define VISUALIZATION_H

#include "building.h"
#include "simulation.h"
#include <SDL2/SDL.h>

/* Multi-robot replay state */
typedef struct {
    AlgorithmTrace *traces[MAX_SIM_ROBOTS];  /* Traces for each robot */
    int num_robots;                           /* Number of robots */
    int current_step;                         /* Global step index */
    int max_steps;                            /* Maximum steps across all robots */
    int playing;                              /* Auto-play mode */
    int play_speed;                           /* Steps per second when playing */
    Uint32 last_step_time;                    /* For auto-play timing */
    const char *algo_name;                    /* Algorithm name for display */
} MultiReplayState;

/* Legacy single-robot replay state (for backwards compat) */
typedef struct {
    AlgorithmTrace *trace;      /* Trace data to replay */
    int current_step;           /* Current step index (0 to step_count-1) */
    int playing;                /* Auto-play mode */
    int play_speed;             /* Steps per second when playing */
    Uint32 last_step_time;      /* For auto-play timing */
    const char *algo_name;      /* Algorithm name for display */
} ReplayState;

typedef struct {
    SDL_Window *window;
    SDL_Renderer *renderer;
    int window_width;
    int window_height;
    
    /* Current floor being displayed */
    int current_floor;
    
    /* Building reference */
    Building *building;
    
    /* Replay states for A* and GA (single robot) */
    ReplayState astar_replay;
    ReplayState ga_replay;
    
    /* Multi-robot replay states */
    MultiReplayState astar_multi;
    MultiReplayState ga_multi;
    int multi_robot_mode;       /* 1 if multi-robot visualization */
    
    int active_replay;          /* 0 = A*, 1 = GA */
    int replay_mode;            /* 0 = normal view, 1 = replay mode */
    
    /* Robot selection for multi-robot mode */
    int selected_robot;         /* -1 = show all, 0-7 = follow specific robot */
    int follow_robot_floor;     /* 1 = auto-switch floor to follow selected robot */
} Visualizer;

/* Function declarations */
Visualizer* visualizer_create(int width, int height, Building *b);
void visualizer_destroy(Visualizer *v);
void visualizer_render(Visualizer *v);
void visualizer_handle_input(Visualizer *v, int *running);
void visualizer_next_floor(Visualizer *v);
void visualizer_prev_floor(Visualizer *v);

/* Replay functions */
void visualizer_set_traces(Visualizer *v, AlgorithmTrace *astar_trace, AlgorithmTrace *ga_trace);
void visualizer_set_multi_traces(Visualizer *v, AlgorithmTrace *astar_traces, AlgorithmTrace *ga_traces, int num_robots);
void visualizer_replay_next_step(Visualizer *v);
void visualizer_replay_prev_step(Visualizer *v);
void visualizer_replay_goto_step(Visualizer *v, int step);
void visualizer_toggle_play(Visualizer *v);
void visualizer_switch_algorithm(Visualizer *v);

/* Helper rendering functions */
void visualizer_draw_3d_grid(Visualizer *v);
void visualizer_draw_floor_info(Visualizer *v);
void visualizer_draw_replay_panel(Visualizer *v);

#endif
