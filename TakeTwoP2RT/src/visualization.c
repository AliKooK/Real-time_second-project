#include "visualization.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdint.h>
#include <SDL2/SDL_ttf.h>

#define GRID_CELL_SIZE 24
#define UI_PANEL_WIDTH 280
#define FONT_SIZE 14

typedef struct {
    uint8_t r, g, b, a;
} Color;

/* Color constants */
static inline Color COLOR_EMPTY(void) { return (Color){220, 220, 220, 255}; }
static inline Color COLOR_OBSTACLE(void) { return (Color){40, 40, 40, 255}; }
static inline Color COLOR_ENTRY(void) { return (Color){0, 200, 0, 255}; }
static inline Color COLOR_HOLE_DESC(void) { return (Color){255, 140, 0, 255}; }
static inline Color COLOR_HOLE_ASC(void)  { return (Color){0, 140, 255, 255}; }
static inline Color COLOR_SURVIVOR(void) { return (Color){255, 30, 30, 255}; }
static inline Color COLOR_GRID_LINE(void) { return (Color){150, 150, 150, 255}; }
static inline Color COLOR_TEXT(void) { return (Color){0, 0, 0, 255}; }
static inline Color COLOR_PANEL_BG(void) { return (Color){240, 240, 240, 255}; }

/* Font for text rendering */
static TTF_Font *g_font = NULL;

/* Forward declarations for replay functions */
static ReplayState* get_active_replay(Visualizer *v);
static MultiReplayState* get_active_multi_replay(Visualizer *v);
static void update_replay_autoplay(Visualizer *v);
static void draw_main_view_replay(Visualizer *v);

/* Create visualizer */
Visualizer* visualizer_create(int width, int height, Building *b)
{
    Visualizer *v = (Visualizer *)malloc(sizeof(Visualizer));
    if (!v) return NULL;
    
    v->window = SDL_CreateWindow(
        "P2RT - 3D Building Explorer",
        SDL_WINDOWPOS_CENTERED,
        SDL_WINDOWPOS_CENTERED,
        width, height,
        SDL_WINDOW_SHOWN | SDL_WINDOW_RESIZABLE
    );
    
    if (!v->window) {
        free(v);
        return NULL;
    }
    
    v->renderer = SDL_CreateRenderer(v->window, -1, SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);
    if (!v->renderer) {
        SDL_DestroyWindow(v->window);
        free(v);
        return NULL;
    }
    
    /* Initialize TTF for text rendering */
    if (TTF_Init() == -1 && !g_font) {
        fprintf(stderr, "Failed to initialize TTF\n");
        SDL_DestroyRenderer(v->renderer);
        SDL_DestroyWindow(v->window);
        free(v);
        return NULL;
    }
    
    /* Try to load a default font */
    if (!g_font) {
        g_font = TTF_OpenFont("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", FONT_SIZE);
        if (!g_font) {
            /* Try alternative paths */
            g_font = TTF_OpenFont("/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf", FONT_SIZE);
            if (!g_font) {
                fprintf(stderr, "Warning: Could not load font. Text will not be rendered.\n");
            }
        }
    }
    
    v->window_width = width;
    v->window_height = height;
    v->current_floor = b->height - 1; /* Start at highest floor */
    v->building = b;
    
    /* Initialize replay states */
    v->astar_replay.trace = NULL;
    v->astar_replay.current_step = 0;
    v->astar_replay.playing = 0;
    v->astar_replay.play_speed = 2;  /* 2 steps per second */
    v->astar_replay.last_step_time = 0;
    v->astar_replay.algo_name = "A* (Exhaustive Coverage)";
    
    v->ga_replay.trace = NULL;
    v->ga_replay.current_step = 0;
    v->ga_replay.playing = 0;
    v->ga_replay.play_speed = 2;
    v->ga_replay.last_step_time = 0;
    v->ga_replay.algo_name = "GA (Survivor-Seeking)";
    
    v->active_replay = 0;  /* Start with A* */
    v->replay_mode = 0;    /* Start in normal mode */
    
    /* Robot selection for multi-robot mode */
    v->selected_robot = -1;        /* -1 = show all robots */
    v->follow_robot_floor = 1;     /* Auto-follow selected robot's floor */
    
    SDL_SetRenderDrawBlendMode(v->renderer, SDL_BLENDMODE_BLEND);
    
    return v;
}

/* Destroy visualizer */
void visualizer_destroy(Visualizer *v)
{
    if (!v) return;
    
    if (g_font) {
        TTF_CloseFont(g_font);
        g_font = NULL;
    }
    TTF_Quit();
    
    if (v->renderer) SDL_DestroyRenderer(v->renderer);
    if (v->window) SDL_DestroyWindow(v->window);
    free(v);
}

/* Helper to draw filled rectangle */
static void draw_rect(SDL_Renderer *r, int x, int y, int w, int h, Color c)
{
    SDL_SetRenderDrawColor(r, c.r, c.g, c.b, c.a);
    SDL_Rect rect = {x, y, w, h};
    SDL_RenderFillRect(r, &rect);
}

/* Helper to draw line */
static void draw_line(SDL_Renderer *r, int x1, int y1, int x2, int y2, Color c)
{
    SDL_SetRenderDrawColor(r, c.r, c.g, c.b, c.a);
    SDL_RenderDrawLine(r, x1, y1, x2, y2);
}

/* Helper to render text */
static void draw_text(SDL_Renderer *r, TTF_Font *font, const char *text, int x, int y, Color c)
{
    if (!font) return;
    
    SDL_Color sdl_color = {c.r, c.g, c.b, c.a};
    SDL_Surface *surface = TTF_RenderText_Solid(font, text, sdl_color);
    if (!surface) return;
    
    SDL_Texture *texture = SDL_CreateTextureFromSurface(r, surface);
    if (texture) {
        SDL_Rect rect = {x, y, surface->w, surface->h};
        SDL_RenderCopy(r, texture, NULL, &rect);
        SDL_DestroyTexture(texture);
    }
    SDL_FreeSurface(surface);
}

/* Get color for cell type */
static Color get_cell_color(CellType type)
{
    switch (type) {
        case CELL_EMPTY:     return COLOR_EMPTY();
        case CELL_OBSTACLE:  return COLOR_OBSTACLE();
        case CELL_ENTRY:     return COLOR_ENTRY();
        case CELL_HOLE_DESC: return COLOR_HOLE_DESC();
        case CELL_HOLE_ASC:  return COLOR_HOLE_ASC();
        case CELL_SURVIVOR:  return COLOR_SURVIVOR();
        default:             return COLOR_EMPTY();
    }
    return COLOR_EMPTY();
}

/* Draw floor grid clearly */
static void draw_floor_grid(Visualizer *v, int floor_z, int start_x, int start_y)
{
    Building *b = v->building;
    int grid_x = start_x;
    int grid_y = start_y;
    
    /* Draw title for this floor */
    char floor_title[50];
    snprintf(floor_title, sizeof(floor_title), "Floor %d", floor_z);
    draw_text(v->renderer, g_font, floor_title, grid_x, grid_y - 25, COLOR_TEXT());
    
    /* Draw all cells in a clear grid */
    for (int y = 0; y < b->depth; y++) {
        for (int x = 0; x < b->width; x++) {
            CellType cell = building_get_cell(b, x, y, floor_z);
            Color color = get_cell_color(cell);
            
            int px = grid_x + x * GRID_CELL_SIZE;
            int py = grid_y + y * GRID_CELL_SIZE;
            
            /* Draw filled cell */
            draw_rect(v->renderer, px, py, GRID_CELL_SIZE - 1, GRID_CELL_SIZE - 1, color);
            
            /* Draw grid lines around each cell */
            Color grid_line = COLOR_GRID_LINE();
            draw_line(v->renderer, px, py, px + GRID_CELL_SIZE - 1, py, grid_line);
            draw_line(v->renderer, px, py, px, py + GRID_CELL_SIZE - 1, grid_line);
            draw_line(v->renderer, px + GRID_CELL_SIZE - 1, py, px + GRID_CELL_SIZE - 1, py + GRID_CELL_SIZE - 1, grid_line);
            draw_line(v->renderer, px, py + GRID_CELL_SIZE - 1, px + GRID_CELL_SIZE - 1, py + GRID_CELL_SIZE - 1, grid_line);
        }
    }
}

/* Draw main floor view */
static void draw_main_view(Visualizer *v)
{
    int view_width = v->window_width - UI_PANEL_WIDTH - 20;
    int view_height = v->window_height - 20;
    int view_x = 10;
    int view_y = 10;
    
    /* Draw background */
    draw_rect(v->renderer, view_x, view_y, view_width, view_height, COLOR_PANEL_BG());
    
    /* Draw border */
    Color border = {0, 0, 0, 255};
    draw_line(v->renderer, view_x, view_y, view_x + view_width, view_y, border);
    draw_line(v->renderer, view_x + view_width, view_y, view_x + view_width, view_y + view_height, border);
    draw_line(v->renderer, view_x + view_width, view_y + view_height, view_x, view_y + view_height, border);
    draw_line(v->renderer, view_x, view_y + view_height, view_x, view_y, border);
    
    /* Draw the current floor as a clear grid */
    int grid_start_x = view_x + 15;
    int grid_start_y = view_y + 40;
    
    draw_floor_grid(v, v->current_floor, grid_start_x, grid_start_y);
}

/* Draw UI panel with legend */
static void draw_ui_panel(Visualizer *v)
{
    Building *b = v->building;
    int panel_x = v->window_width - UI_PANEL_WIDTH;
    int panel_y = 0;
    
    /* Panel background */
    draw_rect(v->renderer, panel_x, panel_y, UI_PANEL_WIDTH, v->window_height, COLOR_PANEL_BG());
    
    /* Panel border */
    Color border = {0, 0, 0, 255};
    draw_line(v->renderer, panel_x, panel_y, panel_x, v->window_height, border);
    
    int y_pos = 15;
    
    /* Title */
    draw_text(v->renderer, g_font, "LEGEND", panel_x + 10, y_pos, COLOR_TEXT());
    y_pos += 30;
    
    /* Cell type legend */
    struct {
        Color color;
        const char *label;
    } legend[] = {
        {COLOR_EMPTY(), "Empty"},
        {COLOR_OBSTACLE(), "Obstacle"},
        {COLOR_ENTRY(), "Entry"},
        {COLOR_HOLE_DESC(), "Hole (Descend)"},
        {COLOR_HOLE_ASC(), "Hole (Ascend)"},
        {COLOR_SURVIVOR(), "Survivor"}
    };
    
    for (int i = 0; i < 6; i++) {
        /* Draw color box - filled with actual color */
        draw_rect(v->renderer, panel_x + 10, y_pos, 18, 18, legend[i].color);
        /* Draw border around color box */
        Color border_dark = {0, 0, 0, 255};
        draw_line(v->renderer, panel_x + 10, y_pos, panel_x + 28, y_pos, border_dark);
        draw_line(v->renderer, panel_x + 28, y_pos, panel_x + 28, y_pos + 18, border_dark);
        draw_line(v->renderer, panel_x + 28, y_pos + 18, panel_x + 10, y_pos + 18, border_dark);
        draw_line(v->renderer, panel_x + 10, y_pos + 18, panel_x + 10, y_pos, border_dark);
        
        /* Draw label */
        draw_text(v->renderer, g_font, legend[i].label, panel_x + 35, y_pos + 1, COLOR_TEXT());
        y_pos += 28;
    }
    
    /* Floor info section */
    y_pos += 20;
    draw_text(v->renderer, g_font, "FLOOR INFO", panel_x + 10, y_pos, COLOR_TEXT());
    y_pos += 30;
    
    /* Current floor display */
    char floor_str[60];
    snprintf(floor_str, sizeof(floor_str), "Floor: %d / %d", v->current_floor, b->height - 1);
    draw_text(v->renderer, g_font, floor_str, panel_x + 10, y_pos, COLOR_TEXT());
    y_pos += 25;
    
    /* Entry points count */
    char entries_str[60];
    snprintf(entries_str, sizeof(entries_str), "Entries: %d", b->entry_count[v->current_floor]);
    draw_text(v->renderer, g_font, entries_str, panel_x + 10, y_pos, COLOR_TEXT());
    y_pos += 25;
    
    /* Survivors on floor */
    int survivors_on_floor = 0;
    for (int x = 0; x < b->width; x++) {
        for (int y = 0; y < b->depth; y++) {
            if (building_get_cell(b, x, y, v->current_floor) == CELL_SURVIVOR) {
                survivors_on_floor++;
            }
        }
    }
    char surv_str[60];
    snprintf(surv_str, sizeof(surv_str), "Survivors: %d", survivors_on_floor);
    draw_text(v->renderer, g_font, surv_str, panel_x + 10, y_pos, COLOR_TEXT());
    y_pos += 25;
    
    /* Total survivors */
    char total_surv[60];
    snprintf(total_surv, sizeof(total_surv), "Total: %d", b->num_survivors);
    draw_text(v->renderer, g_font, total_surv, panel_x + 10, y_pos, COLOR_TEXT());
    y_pos += 40;
    
    /* Controls section */
    draw_text(v->renderer, g_font, "CONTROLS", panel_x + 10, y_pos, COLOR_TEXT());
    y_pos += 25;
    
    draw_text(v->renderer, g_font, "UP : Higher Floor", panel_x + 10, y_pos, COLOR_TEXT());
    y_pos += 20;
    draw_text(v->renderer, g_font, "DOWN : Lower Floor", panel_x + 10, y_pos, COLOR_TEXT());
    y_pos += 20;
    draw_text(v->renderer, g_font, "ESC : Exit", panel_x + 10, y_pos, COLOR_TEXT());
}

/* Render everything */
void visualizer_render(Visualizer *v)
{
    /* Clear with white background */
    SDL_SetRenderDrawColor(v->renderer, 255, 255, 255, 255);
    SDL_RenderClear(v->renderer);
    
    int has_replay_data = 0;
    if (v->multi_robot_mode) {
        has_replay_data = (v->astar_multi.num_robots > 0 || v->ga_multi.num_robots > 0);
    } else {
        has_replay_data = (v->astar_replay.trace || v->ga_replay.trace);
    }
    
    if (v->replay_mode && has_replay_data) {
        /* Update auto-play */
        update_replay_autoplay(v);
        
        /* Draw replay view */
        draw_main_view_replay(v);
        
        /* Draw replay panel */
        visualizer_draw_replay_panel(v);
    } else {
        /* Draw normal floor view */
        draw_main_view(v);
        
        /* Draw UI panel */
        draw_ui_panel(v);
    }
    
    /* Present */
    SDL_RenderPresent(v->renderer);
}

/* Handle input */
void visualizer_handle_input(Visualizer *v, int *running)
{
    SDL_Event event;
    
    while (SDL_PollEvent(&event)) {
        switch (event.type) {
            case SDL_QUIT:
                *running = 0;
                break;
            
            case SDL_KEYDOWN:
                switch (event.key.keysym.sym) {
                    case SDLK_ESCAPE:
                        *running = 0;
                        break;
                    case SDLK_UP:
                        visualizer_next_floor(v);
                        break;
                    case SDLK_DOWN:
                        visualizer_prev_floor(v);
                        break;
                    
                    /* Replay controls */
                    case SDLK_RIGHT:
                        if (v->replay_mode) visualizer_replay_next_step(v);
                        break;
                    case SDLK_LEFT:
                        if (v->replay_mode) visualizer_replay_prev_step(v);
                        break;
                    case SDLK_SPACE:
                        if (v->replay_mode) visualizer_toggle_play(v);
                        break;
                    case SDLK_TAB:
                        if (v->replay_mode) visualizer_switch_algorithm(v);
                        break;
                    case SDLK_HOME:
                        if (v->replay_mode) visualizer_replay_goto_step(v, 0);
                        break;
                    case SDLK_END:
                        if (v->replay_mode) {
                            if (v->multi_robot_mode) {
                                MultiReplayState *mrs = get_active_multi_replay(v);
                                if (mrs) visualizer_replay_goto_step(v, mrs->max_steps - 1);
                            } else {
                                ReplayState *rs = get_active_replay(v);
                                if (rs->trace) visualizer_replay_goto_step(v, rs->trace->step_count - 1);
                            }
                        }
                        break;
                    case SDLK_PLUS:
                    case SDLK_EQUALS:  /* + without shift */
                    case SDLK_KP_PLUS:
                        if (v->replay_mode) {
                            if (v->multi_robot_mode) {
                                MultiReplayState *mrs = get_active_multi_replay(v);
                                if (mrs && mrs->play_speed < 20) mrs->play_speed++;
                            } else {
                                ReplayState *rs = get_active_replay(v);
                                if (rs->play_speed < 20) rs->play_speed++;
                            }
                        }
                        break;
                    case SDLK_MINUS:
                    case SDLK_KP_MINUS:
                        if (v->replay_mode) {
                            if (v->multi_robot_mode) {
                                MultiReplayState *mrs = get_active_multi_replay(v);
                                if (mrs && mrs->play_speed > 1) mrs->play_speed--;
                            } else {
                                ReplayState *rs = get_active_replay(v);
                                if (rs->play_speed > 1) rs->play_speed--;
                            }
                        }
                        break;
                    
                    /* Robot selection keys 1-8 (multi-robot mode) */
                    case SDLK_1: case SDLK_2: case SDLK_3: case SDLK_4:
                    case SDLK_5: case SDLK_6: case SDLK_7: case SDLK_8:
                    case SDLK_KP_1: case SDLK_KP_2: case SDLK_KP_3: case SDLK_KP_4:
                    case SDLK_KP_5: case SDLK_KP_6: case SDLK_KP_7: case SDLK_KP_8:
                        {
                            int robot_num = -1;
                            SDL_Keycode key = event.key.keysym.sym;
                            if (key >= SDLK_1 && key <= SDLK_8) {
                                robot_num = key - SDLK_1;  /* 0-7 */
                            } else if (key >= SDLK_KP_1 && key <= SDLK_KP_8) {
                                robot_num = key - SDLK_KP_1;  /* 0-7 for keypad */
                            }
                            
                            if (robot_num >= 0 && v->multi_robot_mode && v->replay_mode) {
                                MultiReplayState *mrs = get_active_multi_replay(v);
                                if (mrs && robot_num < mrs->num_robots) {
                                    v->selected_robot = robot_num;
                                    printf("Selected Robot %d\n", robot_num + 1);
                                    /* Auto-switch to the robot's current floor */
                                    AlgorithmTrace *trace = mrs->traces[robot_num];
                                    if (trace && trace->steps) {
                                        int step_idx = (mrs->current_step < trace->step_count) ? 
                                                       mrs->current_step : trace->step_count - 1;
                                        v->current_floor = trace->steps[step_idx].z;
                                    }
                                }
                            }
                        }
                        break;
                    
                    /* Key 0 or backtick to show all robots */
                    case SDLK_0:
                    case SDLK_KP_0:
                    case SDLK_BACKQUOTE:
                        if (v->multi_robot_mode && v->replay_mode) {
                            v->selected_robot = -1;  /* Show all robots */
                            printf("Viewing all robots\n");
                        }
                        break;
                    
                    default:
                        break;
                }
                break;
        }
    }
}

/* Navigate floors */
void visualizer_next_floor(Visualizer *v)
{
    if (v->current_floor < v->building->height - 1) {
        v->current_floor++;
    }
}

void visualizer_prev_floor(Visualizer *v)
{
    if (v->current_floor > 0) {
        v->current_floor--;
    }
}

/* ============== REPLAY MODE FUNCTIONS ============== */

/* Set traces for replay (single robot) */
void visualizer_set_traces(Visualizer *v, AlgorithmTrace *astar_trace, AlgorithmTrace *ga_trace)
{
    if (!v) return;
    v->astar_replay.trace = astar_trace;
    v->ga_replay.trace = ga_trace;
    v->astar_replay.current_step = 0;
    v->ga_replay.current_step = 0;
    v->multi_robot_mode = 0;
    
    /* Enable replay mode if we have traces */
    if (astar_trace || ga_trace) {
        v->replay_mode = 1;
    }
}

/* Set traces for multi-robot replay */
void visualizer_set_multi_traces(Visualizer *v, AlgorithmTrace *astar_traces, AlgorithmTrace *ga_traces, int num_robots)
{
    if (!v || num_robots < 1 || num_robots > MAX_SIM_ROBOTS) return;
    
    v->multi_robot_mode = 1;
    v->astar_multi.num_robots = num_robots;
    v->ga_multi.num_robots = num_robots;
    v->astar_multi.current_step = 0;
    v->ga_multi.current_step = 0;
    v->astar_multi.max_steps = 0;
    v->ga_multi.max_steps = 0;
    v->astar_multi.algo_name = "A* (Multi-Robot)";
    v->ga_multi.algo_name = "GA (Multi-Robot)";
    v->astar_multi.playing = 0;
    v->ga_multi.playing = 0;
    v->astar_multi.play_speed = 5;
    v->ga_multi.play_speed = 5;
    
    for (int i = 0; i < num_robots; i++) {
        v->astar_multi.traces[i] = &astar_traces[i];
        v->ga_multi.traces[i] = &ga_traces[i];
        if (astar_traces[i].step_count > v->astar_multi.max_steps) {
            v->astar_multi.max_steps = astar_traces[i].step_count;
        }
        if (ga_traces[i].step_count > v->ga_multi.max_steps) {
            v->ga_multi.max_steps = ga_traces[i].step_count;
        }
    }
    
    v->replay_mode = 1;
}

/* Get active replay state */
static ReplayState* get_active_replay(Visualizer *v)
{
    return v->active_replay == 0 ? &v->astar_replay : &v->ga_replay;
}

/* Get active multi-replay state */
static MultiReplayState* get_active_multi_replay(Visualizer *v)
{
    return v->active_replay == 0 ? &v->astar_multi : &v->ga_multi;
}

/* Navigate replay steps */
void visualizer_replay_next_step(Visualizer *v)
{
    if (v->multi_robot_mode) {
        MultiReplayState *mrs = get_active_multi_replay(v);
        if (mrs->current_step < mrs->max_steps - 1) {
            mrs->current_step++;
            
            /* If a specific robot is selected, follow its floor */
            if (v->selected_robot >= 0 && v->selected_robot < mrs->num_robots && v->follow_robot_floor) {
                AlgorithmTrace *trace = mrs->traces[v->selected_robot];
                if (trace && trace->steps) {
                    int step_idx = (mrs->current_step < trace->step_count) ? 
                                   mrs->current_step : trace->step_count - 1;
                    v->current_floor = trace->steps[step_idx].z;
                }
            }
        }
        return;
    }
    
    ReplayState *rs = get_active_replay(v);
    if (!rs->trace) return;
    
    if (rs->current_step < rs->trace->step_count - 1) {
        rs->current_step++;
        /* Auto-switch floor to match robot position */
        if (rs->trace->steps) {
            v->current_floor = rs->trace->steps[rs->current_step].z;
        }
    }
}

void visualizer_replay_prev_step(Visualizer *v)
{
    if (v->multi_robot_mode) {
        MultiReplayState *mrs = get_active_multi_replay(v);
        if (mrs->current_step > 0) {
            mrs->current_step--;
            
            /* If a specific robot is selected, follow its floor */
            if (v->selected_robot >= 0 && v->selected_robot < mrs->num_robots && v->follow_robot_floor) {
                AlgorithmTrace *trace = mrs->traces[v->selected_robot];
                if (trace && trace->steps) {
                    int step_idx = (mrs->current_step < trace->step_count) ? 
                                   mrs->current_step : trace->step_count - 1;
                    v->current_floor = trace->steps[step_idx].z;
                }
            }
        }
        return;
    }
    
    ReplayState *rs = get_active_replay(v);
    if (!rs->trace) return;
    
    if (rs->current_step > 0) {
        rs->current_step--;
        /* Auto-switch floor to match robot position */
        if (rs->trace->steps) {
            v->current_floor = rs->trace->steps[rs->current_step].z;
        }
    }
}

void visualizer_replay_goto_step(Visualizer *v, int step)
{
    if (v->multi_robot_mode) {
        MultiReplayState *mrs = get_active_multi_replay(v);
        if (step >= 0 && step < mrs->max_steps) {
            mrs->current_step = step;
        }
        return;
    }
    
    ReplayState *rs = get_active_replay(v);
    if (!rs->trace) return;
    
    if (step >= 0 && step < rs->trace->step_count) {
        rs->current_step = step;
        if (rs->trace->steps) {
            v->current_floor = rs->trace->steps[rs->current_step].z;
        }
    }
}

void visualizer_toggle_play(Visualizer *v)
{
    if (v->multi_robot_mode) {
        MultiReplayState *mrs = get_active_multi_replay(v);
        mrs->playing = !mrs->playing;
        mrs->last_step_time = SDL_GetTicks();
        return;
    }
    ReplayState *rs = get_active_replay(v);
    rs->playing = !rs->playing;
    rs->last_step_time = SDL_GetTicks();
}

void visualizer_switch_algorithm(Visualizer *v)
{
    v->active_replay = 1 - v->active_replay;  /* Toggle 0/1 */
    
    if (v->multi_robot_mode) {
        /* In multi-robot mode, don't change floor - user controls it manually */
        /* This allows viewing all robots across floors independently */
    } else {
        /* Update floor to match new algorithm's current position */
        ReplayState *rs = get_active_replay(v);
        if (rs->trace && rs->trace->steps) {
            v->current_floor = rs->trace->steps[rs->current_step].z;
        }
    }
}

/* Draw robot position marker */
static void draw_robot_marker(Visualizer *v, int grid_x, int grid_y, int rx, int ry, int current)
{
    int px = grid_x + rx * GRID_CELL_SIZE + GRID_CELL_SIZE / 2;
    int py = grid_y + ry * GRID_CELL_SIZE + GRID_CELL_SIZE / 2;
    int size = GRID_CELL_SIZE / 2 - 2;
    
    /* Draw robot as a filled circle (approximated with rectangle for simplicity) */
    Color robot_color = current ? (Color){0, 100, 255, 255} : (Color){100, 100, 255, 128};
    
    /* Draw filled diamond shape for robot */
    for (int dy = -size; dy <= size; dy++) {
        int width = size - (dy < 0 ? -dy : dy);
        draw_rect(v->renderer, px - width, py + dy, width * 2, 1, robot_color);
    }
}

/* Robot colors for multi-robot mode */
static Color get_robot_color(int robot_id)
{
    static const Color robot_colors[] = {
        {0, 100, 255, 255},   /* Robot 0: Blue */
        {255, 80, 80, 255},   /* Robot 1: Red */
        {80, 200, 80, 255},   /* Robot 2: Green */
        {255, 180, 0, 255},   /* Robot 3: Orange */
        {180, 80, 255, 255},  /* Robot 4: Purple */
        {0, 200, 200, 255},   /* Robot 5: Cyan */
        {255, 100, 180, 255}, /* Robot 6: Pink */
        {180, 180, 0, 255},   /* Robot 7: Yellow-Green */
    };
    return robot_colors[robot_id % 8];
}

/* Draw numbered robot marker for multi-robot mode */
static void draw_robot_marker_numbered(Visualizer *v, int grid_x, int grid_y, int cell_x, int cell_y, int robot_id)
{
    int px = grid_x + cell_x * GRID_CELL_SIZE + GRID_CELL_SIZE / 2;
    int py = grid_y + cell_y * GRID_CELL_SIZE + GRID_CELL_SIZE / 2;
    int size = GRID_CELL_SIZE / 2 - 2;
    
    Color robot_color = get_robot_color(robot_id);
    
    /* Draw filled diamond shape for robot */
    for (int dy = -size; dy <= size; dy++) {
        int width = size - (dy < 0 ? -dy : dy);
        draw_rect(v->renderer, px - width, py + dy, width * 2, 1, robot_color);
    }
    
    /* Draw robot number in center */
    char num_str[4];
    snprintf(num_str, sizeof(num_str), "%d", robot_id + 1);
    Color text_color = {255, 255, 255, 255};
    draw_text(v->renderer, g_font, num_str, px - 4, py - 6, text_color);
}

/* Draw path trail up to current step */
static void draw_path_trail(Visualizer *v, int grid_x, int grid_y, int floor_z)
{
    ReplayState *rs = get_active_replay(v);
    if (!rs->trace || !rs->trace->steps) return;
    
    Color trail_color = {100, 150, 255, 180};
    Color feed_color = {255, 200, 0, 255};  /* Yellow for feed actions */
    
    /* Draw visited cells up to current step */
    for (int i = 0; i <= rs->current_step && i < rs->trace->step_count; i++) {
        StepRecord *s = &rs->trace->steps[i];
        if (s->z != floor_z) continue;  /* Only draw on matching floor */
        
        int px = grid_x + s->x * GRID_CELL_SIZE;
        int py = grid_y + s->y * GRID_CELL_SIZE;
        
        /* Use different color for feed actions */
        Color c = (strcmp(s->action, "feed") == 0) ? feed_color : trail_color;
        
        /* Draw semi-transparent overlay on visited cells */
        if (i < rs->current_step) {
            draw_rect(v->renderer, px + 2, py + 2, GRID_CELL_SIZE - 5, GRID_CELL_SIZE - 5, c);
        }
    }
    
    /* Draw current robot position */
    if (rs->current_step < rs->trace->step_count) {
        StepRecord *curr = &rs->trace->steps[rs->current_step];
        if (curr->z == floor_z) {
            draw_robot_marker(v, grid_x, grid_y, curr->x, curr->y, 1);
        }
    }
}

/* Draw path trails for multiple robots */
static void draw_path_trail_multi(Visualizer *v, int grid_x, int grid_y, int floor_z)
{
    MultiReplayState *mrs = get_active_multi_replay(v);
    if (!mrs) return;
    
    /* Draw trails and robots for each robot */
    for (int r = 0; r < mrs->num_robots; r++) {
        AlgorithmTrace *trace = mrs->traces[r];
        if (!trace || !trace->steps) continue;
        
        Color robot_color = get_robot_color(r);
        /* Create semi-transparent trail color based on robot color */
        Color trail_color = {robot_color.r, robot_color.g, robot_color.b, 120};
        Color feed_color = {255, 200, 0, 255};  /* Yellow for feed actions */
        
        /* Draw visited cells up to current step */
        for (int i = 0; i <= mrs->current_step && i < trace->step_count; i++) {
            StepRecord *s = &trace->steps[i];
            if (s->z != floor_z) continue;  /* Only draw on matching floor */
            
            int px = grid_x + s->x * GRID_CELL_SIZE;
            int py = grid_y + s->y * GRID_CELL_SIZE;
            
            /* Use different color for feed actions */
            Color c = (strcmp(s->action, "feed") == 0) ? feed_color : trail_color;
            
            /* Draw semi-transparent overlay on visited cells */
            if (i < mrs->current_step) {
                draw_rect(v->renderer, px + 2, py + 2, GRID_CELL_SIZE - 5, GRID_CELL_SIZE - 5, c);
            }
        }
        
        /* Draw current robot position - use last position if robot finished early */
        int robot_step = mrs->current_step;
        if (robot_step >= trace->step_count) {
            robot_step = trace->step_count - 1;  /* Show at last known position */
        }
        if (robot_step >= 0 && robot_step < trace->step_count) {
            StepRecord *curr = &trace->steps[robot_step];
            if (curr->z == floor_z) {
                draw_robot_marker_numbered(v, grid_x, grid_y, curr->x, curr->y, r);
            }
        }
    }
}

/* Draw floor grid with replay overlay */
static void draw_floor_grid_replay(Visualizer *v, int floor_z, int start_x, int start_y)
{
    Building *b = v->building;
    int grid_x = start_x;
    int grid_y = start_y;
    
    /* Get algorithm name based on mode */
    const char *algo_name;
    if (v->multi_robot_mode) {
        MultiReplayState *mrs = get_active_multi_replay(v);
        algo_name = mrs ? mrs->algo_name : "Multi-Robot";
    } else {
        ReplayState *rs = get_active_replay(v);
        algo_name = rs->algo_name;
    }
    
    /* Draw title for this floor */
    char floor_title[80];
    snprintf(floor_title, sizeof(floor_title), "Floor %d - %s", floor_z, algo_name);
    draw_text(v->renderer, g_font, floor_title, grid_x, grid_y - 25, COLOR_TEXT());
    
    /* Draw all cells in a clear grid */
    for (int y = 0; y < b->depth; y++) {
        for (int x = 0; x < b->width; x++) {
            CellType cell = building_get_cell(b, x, y, floor_z);
            Color color = get_cell_color(cell);
            
            int px = grid_x + x * GRID_CELL_SIZE;
            int py = grid_y + y * GRID_CELL_SIZE;
            
            /* Draw filled cell */
            draw_rect(v->renderer, px, py, GRID_CELL_SIZE - 1, GRID_CELL_SIZE - 1, color);
            
            /* Draw grid lines */
            Color grid_line = COLOR_GRID_LINE();
            draw_line(v->renderer, px, py, px + GRID_CELL_SIZE - 1, py, grid_line);
            draw_line(v->renderer, px, py, px, py + GRID_CELL_SIZE - 1, grid_line);
            draw_line(v->renderer, px + GRID_CELL_SIZE - 1, py, px + GRID_CELL_SIZE - 1, py + GRID_CELL_SIZE - 1, grid_line);
            draw_line(v->renderer, px, py + GRID_CELL_SIZE - 1, px + GRID_CELL_SIZE - 1, py + GRID_CELL_SIZE - 1, grid_line);
        }
    }
    
    /* Draw path trail and robot position */
    if (v->multi_robot_mode) {
        draw_path_trail_multi(v, grid_x, grid_y, floor_z);
    } else {
        draw_path_trail(v, grid_x, grid_y, floor_z);
    }
}

/* Draw sensor bar visualization */
static void draw_sensor_bar(SDL_Renderer *r, int x, int y, int width, int value, int max_value, const char *label, Color bar_color)
{
    /* Draw label */
    draw_text(r, g_font, label, x, y, COLOR_TEXT());
    
    /* Draw bar background */
    Color bg = {200, 200, 200, 255};
    draw_rect(r, x, y + 18, width, 12, bg);
    
    /* Draw bar fill */
    int fill_width = (value * width) / (max_value > 0 ? max_value : 1);
    if (fill_width > width) fill_width = width;
    draw_rect(r, x, y + 18, fill_width, 12, bar_color);
    
    /* Draw border */
    Color border = {0, 0, 0, 255};
    draw_line(r, x, y + 18, x + width, y + 18, border);
    draw_line(r, x + width, y + 18, x + width, y + 30, border);
    draw_line(r, x + width, y + 30, x, y + 30, border);
    draw_line(r, x, y + 30, x, y + 18, border);
    
    /* Draw value text */
    char val_str[20];
    snprintf(val_str, sizeof(val_str), "%d", value);
    draw_text(r, g_font, val_str, x + width + 5, y + 16, COLOR_TEXT());
}

/* Draw replay info panel */
void visualizer_draw_replay_panel(Visualizer *v)
{
    int panel_x = v->window_width - UI_PANEL_WIDTH;
    int panel_y = 0;
    
    /* Panel background */
    draw_rect(v->renderer, panel_x, panel_y, UI_PANEL_WIDTH, v->window_height, COLOR_PANEL_BG());
    
    /* Panel border */
    Color border = {0, 0, 0, 255};
    draw_line(v->renderer, panel_x, panel_y, panel_x, v->window_height, border);
    
    int y_pos = 15;
    
    /* Handle multi-robot mode vs single-robot mode */
    if (v->multi_robot_mode) {
        /* Multi-robot panel */
        MultiReplayState *mrs = get_active_multi_replay(v);
        if (!mrs) return;
        
        /* Algorithm name */
        Color algo_color = v->active_replay == 0 ? (Color){0, 100, 200, 255} : (Color){200, 100, 0, 255};
        char title[80];
        snprintf(title, sizeof(title), "%s (%d robots)", mrs->algo_name, mrs->num_robots);
        draw_text(v->renderer, g_font, title, panel_x + 10, y_pos, algo_color);
        y_pos += 30;
        
        /* Step counter */
        char step_str[60];
        snprintf(step_str, sizeof(step_str), "Step: %d / %d", mrs->current_step + 1, mrs->max_steps);
        draw_text(v->renderer, g_font, step_str, panel_x + 10, y_pos, COLOR_TEXT());
        y_pos += 25;
        
        /* Selected robot indicator */
        char sel_str[40];
        if (v->selected_robot >= 0) {
            snprintf(sel_str, sizeof(sel_str), "Following: Robot %d", v->selected_robot + 1);
            Color sel_color = get_robot_color(v->selected_robot);
            draw_text(v->renderer, g_font, sel_str, panel_x + 10, y_pos, sel_color);
        } else {
            snprintf(sel_str, sizeof(sel_str), "Viewing: All Robots");
            draw_text(v->renderer, g_font, sel_str, panel_x + 10, y_pos, COLOR_TEXT());
        }
        y_pos += 30;
        
        /* If a specific robot is selected, show detailed info like single-robot mode */
        if (v->selected_robot >= 0 && v->selected_robot < mrs->num_robots) {
            AlgorithmTrace *trace = mrs->traces[v->selected_robot];
            if (trace && trace->steps) {
                int step_idx = (mrs->current_step < trace->step_count) ? mrs->current_step : trace->step_count - 1;
                StepRecord *step = &trace->steps[step_idx];
                Color robot_color = get_robot_color(v->selected_robot);
                
                /* Robot title with color */
                char robot_title[40];
                snprintf(robot_title, sizeof(robot_title), "=== ROBOT %d ===", v->selected_robot + 1);
                draw_text(v->renderer, g_font, robot_title, panel_x + 10, y_pos, robot_color);
                y_pos += 25;
                
                /* Position */
                char pos_str[60];
                snprintf(pos_str, sizeof(pos_str), "Pos: (%d, %d, %d)", step->x, step->y, step->z);
                draw_text(v->renderer, g_font, pos_str, panel_x + 10, y_pos, COLOR_TEXT());
                y_pos += 22;
                
                /* Action */
                char action_str[60];
                snprintf(action_str, sizeof(action_str), "Action: %s", step->action);
                Color action_color = COLOR_TEXT();
                if (strcmp(step->action, "feed") == 0) action_color = (Color){0, 180, 0, 255};
                else if (strcmp(step->action, "refill") == 0) action_color = (Color){0, 150, 255, 255};
                else if (strncmp(step->action, "descend", 7) == 0) action_color = (Color){200, 100, 0, 255};
                draw_text(v->renderer, g_font, action_str, panel_x + 10, y_pos, action_color);
                y_pos += 25;
                
                /* Sensor readings */
                draw_text(v->renderer, g_font, "SENSORS", panel_x + 10, y_pos, COLOR_TEXT());
                y_pos += 20;
                
                /* Heat sensor bar */
                draw_sensor_bar(v->renderer, panel_x + 10, y_pos, 140, step->heat_signal, 1000, "Heat:", (Color){255, 80, 80, 255});
                y_pos += 40;
                
                /* CO2 sensor bar */
                draw_sensor_bar(v->renderer, panel_x + 10, y_pos, 140, step->co2_signal, 1000, "CO2:", (Color){80, 150, 255, 255});
                y_pos += 45;
                
                /* Survivors fed by this robot */
                char fed_str[40];
                snprintf(fed_str, sizeof(fed_str), "Survivors Fed: %d", step->survivors_fed);
                draw_text(v->renderer, g_font, fed_str, panel_x + 10, y_pos, (Color){0, 150, 0, 255});
                y_pos += 22;
                
                /* Food stock */
                char stock_str[40];
                snprintf(stock_str, sizeof(stock_str), "Food Stock: %d", step->food_stock);
                Color stock_color = step->food_stock > 0 ? (Color){0, 150, 0, 255} : (Color){200, 50, 50, 255};
                draw_text(v->renderer, g_font, stock_str, panel_x + 10, y_pos, stock_color);
                y_pos += 30;
            }
        } else {
            /* Show summary for all robots */
            draw_text(v->renderer, g_font, "ROBOTS", panel_x + 10, y_pos, COLOR_TEXT());
            y_pos += 22;
            
            int total_fed = 0;
            for (int r = 0; r < mrs->num_robots; r++) {
                AlgorithmTrace *trace = mrs->traces[r];
                if (!trace || !trace->steps) continue;
                
                Color robot_color = get_robot_color(r);
                char robot_str[80];
                
                int step_idx = (mrs->current_step < trace->step_count) ? mrs->current_step : trace->step_count - 1;
                StepRecord *step = &trace->steps[step_idx];
                
                /* Small colored square for robot */
                draw_rect(v->renderer, panel_x + 10, y_pos + 2, 12, 12, robot_color);
                
                snprintf(robot_str, sizeof(robot_str), "R%d: (%d,%d,%d) Fed:%d", 
                         r + 1, step->x, step->y, step->z, step->survivors_fed);
                draw_text(v->renderer, g_font, robot_str, panel_x + 26, y_pos, COLOR_TEXT());
                y_pos += 20;
                
                total_fed += step->survivors_fed;
            }
            y_pos += 10;
            
            /* Total survivors fed */
            char fed_str[40];
            snprintf(fed_str, sizeof(fed_str), "Total Fed: %d", total_fed);
            draw_text(v->renderer, g_font, fed_str, panel_x + 10, y_pos, (Color){0, 150, 0, 255});
            y_pos += 25;
        }
        
        /* Play status */
        const char *play_status = mrs->playing ? "[PLAYING]" : "[PAUSED]";
        Color play_color = mrs->playing ? (Color){0, 150, 0, 255} : (Color){150, 0, 0, 255};
        draw_text(v->renderer, g_font, play_status, panel_x + 10, y_pos, play_color);
        y_pos += 22;
        
        /* Speed indicator */
        char speed_str[40];
        snprintf(speed_str, sizeof(speed_str), "Speed: %d steps/sec", mrs->play_speed);
        draw_text(v->renderer, g_font, speed_str, panel_x + 10, y_pos, COLOR_TEXT());
        y_pos += 25;
        
    } else {
        /* Single-robot panel (original code) */
        ReplayState *rs = get_active_replay(v);
        
        /* Algorithm name */
        Color algo_color = v->active_replay == 0 ? (Color){0, 100, 200, 255} : (Color){200, 100, 0, 255};
        draw_text(v->renderer, g_font, rs->algo_name, panel_x + 10, y_pos, algo_color);
        y_pos += 30;
        
        /* Step info */
        if (rs->trace && rs->trace->steps && rs->current_step < rs->trace->step_count) {
            StepRecord *step = &rs->trace->steps[rs->current_step];
            
            /* Step counter */
            char step_str[60];
            snprintf(step_str, sizeof(step_str), "Step: %d / %d", rs->current_step + 1, rs->trace->step_count);
            draw_text(v->renderer, g_font, step_str, panel_x + 10, y_pos, COLOR_TEXT());
            y_pos += 25;
            
            /* Time */
            char time_str[40];
            snprintf(time_str, sizeof(time_str), "Time: %d", step->time_step);
            draw_text(v->renderer, g_font, time_str, panel_x + 10, y_pos, COLOR_TEXT());
            y_pos += 30;
            
            /* Position */
            draw_text(v->renderer, g_font, "POSITION", panel_x + 10, y_pos, COLOR_TEXT());
            y_pos += 22;
            
            char pos_str[60];
            snprintf(pos_str, sizeof(pos_str), "X: %d  Y: %d  Z: %d", step->x, step->y, step->z);
            draw_text(v->renderer, g_font, pos_str, panel_x + 10, y_pos, COLOR_TEXT());
            y_pos += 30;
            
            /* Action */
            char action_str[60];
            snprintf(action_str, sizeof(action_str), "Action: %s", step->action);
            Color action_color = COLOR_TEXT();
            if (strcmp(step->action, "feed") == 0) action_color = (Color){0, 180, 0, 255};
            else if (strcmp(step->action, "refill") == 0) action_color = (Color){0, 150, 255, 255};
            else if (strcmp(step->action, "to_entry") == 0 || strcmp(step->action, "from_entry") == 0) 
                action_color = (Color){100, 100, 200, 255};
            else if (strcmp(step->action, "to_hole") == 0 || strcmp(step->action, "ascend_hole") == 0)
                action_color = (Color){200, 150, 50, 255};
            else if (strncmp(step->action, "descend", 7) == 0) action_color = (Color){200, 100, 0, 255};
            draw_text(v->renderer, g_font, action_str, panel_x + 10, y_pos, action_color);
            y_pos += 35;
            
            /* Sensor readings */
            draw_text(v->renderer, g_font, "SENSORS", panel_x + 10, y_pos, COLOR_TEXT());
            y_pos += 25;
            
            /* Heat sensor bar */
            draw_sensor_bar(v->renderer, panel_x + 10, y_pos, 150, step->heat_signal, 1000, "Heat:", (Color){255, 80, 80, 255});
            y_pos += 45;
            
            /* CO2 sensor bar */
            draw_sensor_bar(v->renderer, panel_x + 10, y_pos, 150, step->co2_signal, 1000, "CO2:", (Color){80, 150, 255, 255});
            y_pos += 50;
            
            /* Survivors fed */
            char fed_str[40];
            snprintf(fed_str, sizeof(fed_str), "Survivors Fed: %d", step->survivors_fed);
            draw_text(v->renderer, g_font, fed_str, panel_x + 10, y_pos, COLOR_TEXT());
            y_pos += 25;
            
            /* Food Stock indicator */
            char stock_str[40];
            snprintf(stock_str, sizeof(stock_str), "Food Stock: %d", step->food_stock);
            Color stock_color = step->food_stock > 0 ? (Color){0, 150, 0, 255} : (Color){200, 50, 50, 255};
            draw_text(v->renderer, g_font, stock_str, panel_x + 10, y_pos, stock_color);
            y_pos += 35;
        }
        
        /* Play status */
        const char *play_status = rs->playing ? "[PLAYING]" : "[PAUSED]";
        Color play_color = rs->playing ? (Color){0, 150, 0, 255} : (Color){150, 0, 0, 255};
        draw_text(v->renderer, g_font, play_status, panel_x + 10, y_pos, play_color);
        y_pos += 25;
        
        /* Speed indicator */
        char speed_str[40];
        snprintf(speed_str, sizeof(speed_str), "Speed: %d steps/sec", rs->play_speed);
        draw_text(v->renderer, g_font, speed_str, panel_x + 10, y_pos, COLOR_TEXT());
        y_pos += 30;
    }
    
    /* Controls section (common to both modes) */
    draw_text(v->renderer, g_font, "CONTROLS", panel_x + 10, y_pos, COLOR_TEXT());
    y_pos += 22;
    
    draw_text(v->renderer, g_font, "RIGHT: Next Step", panel_x + 10, y_pos, COLOR_TEXT());
    y_pos += 18;
    draw_text(v->renderer, g_font, "LEFT: Prev Step", panel_x + 10, y_pos, COLOR_TEXT());
    y_pos += 18;
    draw_text(v->renderer, g_font, "SPACE: Play/Pause", panel_x + 10, y_pos, COLOR_TEXT());
    y_pos += 18;
    draw_text(v->renderer, g_font, "TAB: Switch A*/GA", panel_x + 10, y_pos, COLOR_TEXT());
    y_pos += 18;
    draw_text(v->renderer, g_font, "UP/DOWN: Floor", panel_x + 10, y_pos, COLOR_TEXT());
    y_pos += 18;
    draw_text(v->renderer, g_font, "+/-: Speed", panel_x + 10, y_pos, COLOR_TEXT());
    y_pos += 18;
    
    /* Robot selection controls (multi-robot mode only) */
    if (v->multi_robot_mode) {
        draw_text(v->renderer, g_font, "1-8: Follow Robot", panel_x + 10, y_pos, COLOR_TEXT());
        y_pos += 18;
        draw_text(v->renderer, g_font, "0: View All", panel_x + 10, y_pos, COLOR_TEXT());
        y_pos += 18;
    }
    
    draw_text(v->renderer, g_font, "HOME/END: Jump", panel_x + 10, y_pos, COLOR_TEXT());
    y_pos += 18;
    draw_text(v->renderer, g_font, "ESC: Exit", panel_x + 10, y_pos, COLOR_TEXT());
    y_pos += 25;
    
    /* Legend section - CELL TYPES */
    draw_text(v->renderer, g_font, "CELL TYPES", panel_x + 10, y_pos, COLOR_TEXT());
    y_pos += 20;
    
    /* Empty */
    draw_rect(v->renderer, panel_x + 10, y_pos, 16, 16, COLOR_EMPTY());
    draw_text(v->renderer, g_font, "Empty", panel_x + 32, y_pos, COLOR_TEXT());
    y_pos += 18;
    
    /* Obstacle */
    draw_rect(v->renderer, panel_x + 10, y_pos, 16, 16, COLOR_OBSTACLE());
    draw_text(v->renderer, g_font, "Obstacle", panel_x + 32, y_pos, COLOR_TEXT());
    y_pos += 18;
    
    /* Entry */
    draw_rect(v->renderer, panel_x + 10, y_pos, 16, 16, COLOR_ENTRY());
    draw_text(v->renderer, g_font, "Entry", panel_x + 32, y_pos, COLOR_TEXT());
    y_pos += 18;
    
    /* Holes */
    draw_rect(v->renderer, panel_x + 10, y_pos, 16, 16, COLOR_HOLE_DESC());
    draw_text(v->renderer, g_font, "Hole (Descend)", panel_x + 32, y_pos, COLOR_TEXT());
    y_pos += 18;
    draw_rect(v->renderer, panel_x + 10, y_pos, 16, 16, COLOR_HOLE_ASC());
    draw_text(v->renderer, g_font, "Hole (Ascend)", panel_x + 32, y_pos, COLOR_TEXT());
    y_pos += 18;
    
    /* Survivor */
    draw_rect(v->renderer, panel_x + 10, y_pos, 16, 16, COLOR_SURVIVOR());
    draw_text(v->renderer, g_font, "Survivor", panel_x + 32, y_pos, COLOR_TEXT());
    y_pos += 25;
    
    /* PATH MARKERS / ROBOTS legend */
    if (v->multi_robot_mode) {
        MultiReplayState *mrs = get_active_multi_replay(v);
        if (mrs) {
            draw_text(v->renderer, g_font, "ROBOT COLORS", panel_x + 10, y_pos, COLOR_TEXT());
            y_pos += 20;
            
            for (int r = 0; r < mrs->num_robots && r < 8; r++) {
                Color robot_color = get_robot_color(r);
                draw_rect(v->renderer, panel_x + 10, y_pos, 16, 16, robot_color);
                char robot_lbl[20];
                snprintf(robot_lbl, sizeof(robot_lbl), "Robot %d", r + 1);
                draw_text(v->renderer, g_font, robot_lbl, panel_x + 32, y_pos, COLOR_TEXT());
                y_pos += 18;
            }
        }
    } else {
        draw_text(v->renderer, g_font, "PATH MARKERS", panel_x + 10, y_pos, COLOR_TEXT());
        y_pos += 20;
        
        /* Visited cell */
        draw_rect(v->renderer, panel_x + 10, y_pos, 16, 16, (Color){100, 150, 255, 180});
        draw_text(v->renderer, g_font, "Visited", panel_x + 32, y_pos, COLOR_TEXT());
        y_pos += 18;
        
        /* Feed action */
        draw_rect(v->renderer, panel_x + 10, y_pos, 16, 16, (Color){255, 200, 0, 255});
        draw_text(v->renderer, g_font, "Fed Here", panel_x + 32, y_pos, COLOR_TEXT());
        y_pos += 18;
        
        /* Robot */
        draw_rect(v->renderer, panel_x + 10, y_pos, 16, 16, (Color){0, 100, 255, 255});
        draw_text(v->renderer, g_font, "Robot", panel_x + 32, y_pos, COLOR_TEXT());
    }
}

/* Draw main view in replay mode */
static void draw_main_view_replay(Visualizer *v)
{
    int view_width = v->window_width - UI_PANEL_WIDTH - 20;
    int view_height = v->window_height - 20;
    int view_x = 10;
    int view_y = 10;
    
    /* Draw background */
    draw_rect(v->renderer, view_x, view_y, view_width, view_height, COLOR_PANEL_BG());
    
    /* Draw border */
    Color border = {0, 0, 0, 255};
    draw_line(v->renderer, view_x, view_y, view_x + view_width, view_y, border);
    draw_line(v->renderer, view_x + view_width, view_y, view_x + view_width, view_y + view_height, border);
    draw_line(v->renderer, view_x + view_width, view_y + view_height, view_x, view_y + view_height, border);
    draw_line(v->renderer, view_x, view_y + view_height, view_x, view_y, border);
    
    /* Draw the current floor with replay overlay */
    int grid_start_x = view_x + 15;
    int grid_start_y = view_y + 40;
    
    draw_floor_grid_replay(v, v->current_floor, grid_start_x, grid_start_y);
}

/* Update replay auto-play */
static void update_replay_autoplay(Visualizer *v)
{
    if (v->multi_robot_mode) {
        /* Multi-robot autoplay */
        MultiReplayState *mrs = get_active_multi_replay(v);
        if (!mrs || !mrs->playing) return;
        
        Uint32 now = SDL_GetTicks();
        Uint32 interval = 1000 / mrs->play_speed;
        
        if (now - mrs->last_step_time >= interval) {
            visualizer_replay_next_step(v);
            mrs->last_step_time = now;
            
            /* Stop at end */
            if (mrs->current_step >= mrs->max_steps - 1) {
                mrs->playing = 0;
            }
        }
    } else {
        /* Single-robot autoplay */
        ReplayState *rs = get_active_replay(v);
        if (!rs->playing || !rs->trace) return;
        
        Uint32 now = SDL_GetTicks();
        Uint32 interval = 1000 / rs->play_speed;
        
        if (now - rs->last_step_time >= interval) {
            visualizer_replay_next_step(v);
            rs->last_step_time = now;
            
            /* Stop at end */
            if (rs->current_step >= rs->trace->step_count - 1) {
                rs->playing = 0;
            }
        }
    }
}
