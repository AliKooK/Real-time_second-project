#ifndef PROCESS_POOL_H
#define PROCESS_POOL_H

#include <sys/types.h>
#include <sys/ipc.h>
#include <sys/shm.h>
#include <sys/sem.h>
#include <sys/msg.h>
#include <unistd.h>
#include <signal.h>
#include "building.h"

/* ============ Debug Configuration ============ */
/* Set to 1 for verbose debug output, 0 for production */
#define POOL_DEBUG 0

/* Movement tracking debug - set to 1 to see every robot movement */
#define MOVEMENT_DEBUG 0

#if POOL_DEBUG
#define DEBUG_PRINT(...) printf(__VA_ARGS__)
#else
#define DEBUG_PRINT(...) do {} while(0)
#endif

#if MOVEMENT_DEBUG
#define MOVE_PRINT(robot_id, from_x, from_y, from_z, to_x, to_y, to_z, action) \
    printf("[R%d] (%d,%d,%d)->(%d,%d,%d) %s\n", robot_id, from_x, from_y, from_z, to_x, to_y, to_z, action)
#else
#define MOVE_PRINT(...) do {} while(0)
#endif

/* ============ Configuration ============ */
#define MAX_ROBOTS 8
#define MAX_SURVIVORS 100
#define MAX_CELLS (100 * 100 * 20)  /* Max building size */
#define MAX_TRACE_STEPS 20000       /* Max steps per robot trace */
#define MAX_FLOORS 20               /* Max building height */

/* IPC Keys - unique identifiers */
#define SHM_KEY_BASE 0x50325254  /* "P2RT" */
#define SEM_KEY_BASE 0x50325255
#define MSG_KEY_BASE 0x50325256

/* ============ Shared Memory Structures ============ */

/* Position structure for shared memory */
typedef struct {
    int x, y, z;
    int valid;  /* 1 if robot is active, 0 if not */
} SharedPosition;

/* Robot state in shared memory */
typedef struct {
    SharedPosition pos;
    int has_food;
    int survivors_fed;
    int steps_taken;
    int is_done;        /* 1 when robot finishes */
    int target_survivor_idx;  /* Index of survivor being targeted, -1 if none */

    /* IPC contention / coordination metrics */
    int acquire_attempts;   /* Number of cell_try_acquire calls */
    int acquire_failures;   /* Number of failed cell_try_acquire calls */
    int blocked_moves;      /* Times the robot gave up moving due to contention */
} SharedRobotState;

/* Single step in robot trace (compact for shared memory) */
typedef struct {
    int time_step;
    int x, y, z;
    int heat_signal;
    int co2_signal;
    int survivors_fed;
    int food_stock;
    char action[16];
} SharedTraceStep;

/* Robot trace in shared memory */
typedef struct {
    SharedTraceStep steps[MAX_TRACE_STEPS];
    int step_count;
} SharedRobotTrace;

/* Survivor state in shared memory */
typedef struct {
    int x, y, z;
    int is_fed;         /* 1 if fed, 0 if not */
    int targeted_by;    /* Robot ID targeting this, -1 if none */
} SharedSurvivorState;

/* Main shared memory structure */
typedef struct {
    /* Building dimensions (read-only after init) */
    int width, depth, height;
    
    /* Time synchronization */
    int current_time_step;
    int robots_ready_count;  /* Robots ready for next step */
    int all_done;            /* 1 when simulation complete */
    
    /* Robot states */
    int num_robots;
    SharedRobotState robots[MAX_ROBOTS];
    
    /* Robot traces (for visualization) */
    SharedRobotTrace traces[MAX_ROBOTS];
    
    /* Survivor states - HIDDEN from robots, only used for statistics */
    int num_survivors;
    SharedSurvivorState survivors[MAX_SURVIVORS];
    
    /* Cell occupancy - which robot is in each cell (-1 = none) */
    /* Indexed as: z * (width * depth) + y * width + x */
    int cell_occupancy[MAX_CELLS];
    
    /* Building cells (copy for each algorithm) */
    CellType cells[MAX_CELLS];
    
    /* Sensor readings - robots use these to navigate (not survivor locations!) */
    /* Indexed as: z * (width * depth) + y * width + x */
    int heat_sensors[MAX_CELLS];
    int co2_sensors[MAX_CELLS];
    
    /* SHARED visited array - all robots share this to avoid re-exploring */
    uint8_t shared_visited[MAX_CELLS];
    
    /* Floor management for dynamic work distribution */
    int floor_survivors_remaining[MAX_FLOORS];  /* Unfed survivors per floor */
    int floor_robot_count[MAX_FLOORS];          /* Robots currently on each floor */
    
    /* Statistics */
    int total_survivors_fed;
    int total_time_steps;
    
    /* Algorithm configuration (copied from PlannerConfig) */
    int astar_max_steps;      /* Step budget for robots */
    int use_ga;               /* 0 = A*, 1 = GA */

    /* GA configuration (copied from PlannerConfig) */
    int ga_population;
    int ga_generations;
    double ga_mutation_rate;
    double ga_crossover_rate;
    double ga_elitism_rate;
    int ga_waypoints;
    double w1_survivors;
    double w2_coverage;
    double w3_length;
    double w4_risk;

    /* Process pool synchronization */
    int pool_task_ready;      /* 1 = workers should start task */
    int pool_workers_done;    /* Count of workers that completed */
    int pool_shutdown;        /* 1 = workers should exit */
} SharedMemory;

/* ============ Semaphore Operations ============ */

/* Semaphore indices */
#define SEM_SHM_MUTEX    0   /* Protects shared memory access */
#define SEM_POOL_TASK    1   /* Pool: workers wait on this for task */
#define SEM_POOL_DONE    2   /* Pool: parent waits on this for completion */
#define SEM_COUNT        3   /* Total number of semaphores */

/* Semaphore union for semctl */
union semun {
    int val;
    struct semid_ds *buf;
    unsigned short *array;
};

/* ============ IPC Context ============ */

typedef struct IPCContext {
    /* Shared memory */
    int shm_id;
    SharedMemory *shm;
    
    /* Semaphores */
    int sem_id;
    
    /* Message queue for robot events */
    int msg_id;
    
    /* Process info */
    int robot_id;        /* This process's robot ID (0 to num_robots-1) */
    int is_parent;       /* 1 if parent process, 0 if child */
    pid_t child_pids[MAX_ROBOTS];
    
    /* Algorithm type */
    int use_ga;          /* 0 = A*, 1 = GA */
} IPCContext;

/* ============ Function Declarations ============ */

/* Initialization and cleanup */
IPCContext* ipc_init(int num_robots, int use_ga);
void ipc_cleanup(IPCContext *ctx);
int ipc_init_building(IPCContext *ctx, Building *b);
int ipc_init_survivors(IPCContext *ctx, Building *b);
int ipc_init_sensors(IPCContext *ctx, Building *b);

/* Shared memory operations */
int shm_lock(IPCContext *ctx);  /* Returns 1 on success, 0 on failure */
void shm_unlock(IPCContext *ctx);

/* Sensor operations - robots use these to navigate */
int shm_get_heat_signal(IPCContext *ctx, int x, int y, int z);
int shm_get_co2_signal(IPCContext *ctx, int x, int y, int z);
int shm_get_combined_signal(IPCContext *ctx, int x, int y, int z);

/* Shared visited operations - for coordinated exploration */
int shm_mark_visited(IPCContext *ctx, int x, int y, int z);
int shm_is_visited(IPCContext *ctx, int x, int y, int z);
void shm_init_floor_survivors(IPCContext *ctx, Building *b);
int shm_get_floor_with_survivors(IPCContext *ctx, int current_floor);
void shm_decrement_floor_survivors(IPCContext *ctx, int floor);

/* Floor coordination - robots claim floors to spread work */
void shm_claim_floor(IPCContext *ctx, int floor);
void shm_release_floor(IPCContext *ctx, int floor);
int shm_get_best_floor(IPCContext *ctx, int current_floor, int num_floors);
int shm_count_unvisited_on_floor(IPCContext *ctx, int floor);

/* Cell operations */
int cell_try_acquire(IPCContext *ctx, int x, int y, int z, int robot_id);
void cell_release(IPCContext *ctx, int x, int y, int z, int robot_id);
int cell_is_free(IPCContext *ctx, int x, int y, int z);
int cell_is_entry(IPCContext *ctx, int x, int y, int z);

/* Robot state operations */
void robot_update_position(IPCContext *ctx, int robot_id, int x, int y, int z);
SharedPosition robot_get_position(IPCContext *ctx, int robot_id);
void robot_set_done(IPCContext *ctx, int robot_id, int survivors_fed, int steps_taken);
void robot_record_step(IPCContext *ctx, int robot_id, int time_step, int x, int y, int z,
                       int heat, int co2, int fed, int food_stock, const char *action);

/* Survivor operations - for tracking when robots find survivors (not location!) */
int survivor_try_claim(IPCContext *ctx, int survivor_idx, int robot_id);
int survivor_mark_fed(IPCContext *ctx, int survivor_idx, int robot_id);  /* Returns 1 if actually fed, 0 if already fed */
int survivor_is_fed(IPCContext *ctx, int survivor_idx);
int survivor_find_nearest_unclaimed(IPCContext *ctx, int x, int y, int z, int *out_idx);
int survivor_find_at_position(IPCContext *ctx, int x, int y, int z);  /* Find survivor by position */

/* ============ Process Pool ============ */

/* Task function signature for pool workers */
typedef void (*PoolTaskFunc)(IPCContext *ctx, void *arg, int worker_id);

/* Process pool structure */
typedef struct {
    IPCContext *ctx;              /* IPC context for shared memory */
    int num_workers;              /* Number of worker processes */
    pid_t worker_pids[MAX_ROBOTS]; /* Worker PIDs */
    int task_ready;               /* Flag: task is ready to execute */
    int workers_done;             /* Count of workers that finished */
    PoolTaskFunc task_func;       /* Current task function */
    void *task_arg;               /* Current task argument */
} ProcessPool;

/* Pool management */
ProcessPool* pool_create(IPCContext *ctx, int num_workers, PoolTaskFunc task_func, void *task_arg);
void pool_destroy(ProcessPool *pool);
int pool_execute(ProcessPool *pool);
void pool_wait(ProcessPool *pool);

/* ============ Message Queue for Robot Events ============ */

/* Message types for robot coordination */
#define MSG_TYPE_SURVIVOR_FED   1   /* Robot fed a survivor */
#define MSG_TYPE_ALL_DONE       2   /* All survivors fed, stop searching */

/* Message structure for robot events */
typedef struct {
    long mtype;           /* Message type (required by System V) */
    int robot_id;         /* Robot that sent the message */
    int event_type;       /* MSG_TYPE_* constant */
    int x, y, z;          /* Location related to event */
    int survivor_idx;     /* Survivor index (if applicable) */
    int extra_data;       /* Additional data (e.g., floor number) */
} RobotMessage;

/* Message queue operations */
int msg_send_event(IPCContext *ctx, int event_type, int x, int y, int z, int survivor_idx);
int msg_broadcast_all_done(IPCContext *ctx);
int msg_check_all_done(IPCContext *ctx);

#endif /* PROCESS_POOL_H */
