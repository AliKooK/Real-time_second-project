#include "process_pool.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <errno.h>
#include <sys/wait.h>

/* ============ Initialization and Cleanup ============ */

IPCContext* ipc_init(int num_robots, int use_ga)
{
    if (num_robots < 1 || num_robots > MAX_ROBOTS) {
        fprintf(stderr, "Invalid robot count: %d (must be 1-%d)\n", num_robots, MAX_ROBOTS);
        return NULL;
    }
    
    IPCContext *ctx = (IPCContext *)calloc(1, sizeof(IPCContext));
    if (!ctx) return NULL;
    
    ctx->is_parent = 1;
    ctx->robot_id = -1;  /* Parent has no robot ID */
    ctx->use_ga = use_ga;
    
    /* Create unique keys based on algorithm type */
    key_t shm_key = SHM_KEY_BASE + use_ga;
    key_t sem_key = SEM_KEY_BASE + use_ga;
    key_t msg_key = MSG_KEY_BASE + use_ga;
    
    /* Create shared memory */
    ctx->shm_id = shmget(shm_key, sizeof(SharedMemory), IPC_CREAT | IPC_EXCL | 0666);
    if (ctx->shm_id == -1) {
        /* Maybe already exists - try to remove and recreate */
        int old_shm = shmget(shm_key, sizeof(SharedMemory), 0666);
        if (old_shm != -1) {
            shmctl(old_shm, IPC_RMID, NULL);
        }
        ctx->shm_id = shmget(shm_key, sizeof(SharedMemory), IPC_CREAT | IPC_EXCL | 0666);
        if (ctx->shm_id == -1) {
            perror("shmget failed");
            free(ctx);
            return NULL;
        }
    }
    
    /* Attach shared memory */
    ctx->shm = (SharedMemory *)shmat(ctx->shm_id, NULL, 0);
    if (ctx->shm == (void *)-1) {
        perror("shmat failed");
        shmctl(ctx->shm_id, IPC_RMID, NULL);
        free(ctx);
        return NULL;
    }
    
    /* Initialize shared memory */
    memset(ctx->shm, 0, sizeof(SharedMemory));
    ctx->shm->num_robots = num_robots;
    ctx->shm->current_time_step = 0;
    ctx->shm->robots_ready_count = 0;
    ctx->shm->all_done = 0;
    
    /* Initialize cell occupancy to -1 (no robot) */
    for (int i = 0; i < MAX_CELLS; i++) {
        ctx->shm->cell_occupancy[i] = -1;
    }
    
    /* Initialize shared visited array to 0 (not visited) */
    memset(ctx->shm->shared_visited, 0, sizeof(ctx->shm->shared_visited));
    
    /* Initialize floor survivor counts and robot counts */
    for (int z = 0; z < MAX_FLOORS; z++) {
        ctx->shm->floor_survivors_remaining[z] = 0;
        ctx->shm->floor_robot_count[z] = 0;
    }
    
    /* Initialize robot states */
    for (int i = 0; i < MAX_ROBOTS; i++) {
        ctx->shm->robots[i].pos.valid = 0;
        ctx->shm->robots[i].has_food = 1;  /* Start with food */
        ctx->shm->robots[i].survivors_fed = 0;
        ctx->shm->robots[i].steps_taken = 0;
        ctx->shm->robots[i].is_done = 0;
        ctx->shm->robots[i].target_survivor_idx = -1;
        ctx->shm->robots[i].acquire_attempts = 0;
        ctx->shm->robots[i].acquire_failures = 0;
        ctx->shm->robots[i].blocked_moves = 0;
    }
    
    /* Initialize survivor states */
    for (int i = 0; i < MAX_SURVIVORS; i++) {
        ctx->shm->survivors[i].is_fed = 0;
        ctx->shm->survivors[i].targeted_by = -1;
    }
    
    /* Initialize pool state */
    ctx->shm->pool_task_ready = 0;
    ctx->shm->pool_workers_done = 0;
    ctx->shm->pool_shutdown = 0;
    
    /* Create semaphores */
    ctx->sem_id = semget(sem_key, SEM_COUNT, IPC_CREAT | IPC_EXCL | 0666);
    if (ctx->sem_id == -1) {
        /* Maybe already exists - try to remove and recreate */
        int old_sem = semget(sem_key, SEM_COUNT, 0666);
        if (old_sem != -1) {
            semctl(old_sem, 0, IPC_RMID);
        }
        ctx->sem_id = semget(sem_key, SEM_COUNT, IPC_CREAT | IPC_EXCL | 0666);
        if (ctx->sem_id == -1) {
            perror("semget failed");
            shmdt(ctx->shm);
            shmctl(ctx->shm_id, IPC_RMID, NULL);
            free(ctx);
            return NULL;
        }
    }
    
    /* Initialize semaphores */
    union semun arg;
    arg.val = 1;  /* SEM_SHM_MUTEX starts at 1 (unlocked) */
    if (semctl(ctx->sem_id, SEM_SHM_MUTEX, SETVAL, arg) == -1) {
        perror("semctl SEM_SHM_MUTEX failed");
    }
    
    arg.val = 0;  /* SEM_POOL_TASK starts at 0 (workers wait) */
    if (semctl(ctx->sem_id, SEM_POOL_TASK, SETVAL, arg) == -1) {
        perror("semctl SEM_POOL_TASK failed");
    }
    
    arg.val = 0;  /* SEM_POOL_DONE starts at 0 (parent waits) */
    if (semctl(ctx->sem_id, SEM_POOL_DONE, SETVAL, arg) == -1) {
        perror("semctl SEM_POOL_DONE failed");
    }
    
    /* Create message queue (optional: some environments may not support SysV msg queues) */
    ctx->msg_id = msgget(msg_key, IPC_CREAT | IPC_EXCL | 0666);
    if (ctx->msg_id == -1) {
        /* Maybe already exists - try to remove and recreate */
        int old_msg = msgget(msg_key, 0666);
        if (old_msg != -1) {
            msgctl(old_msg, IPC_RMID, NULL);
        }
        ctx->msg_id = msgget(msg_key, IPC_CREAT | IPC_EXCL | 0666);
        if (ctx->msg_id == -1) {
            ctx->msg_id = -1;
            fprintf(stderr, "[IPC] Warning: message queue unavailable; continuing without MsgQ.\n");
        }
    }
    
    printf("[IPC] Initialized: shm_id=%d, sem_id=%d, msg_id=%d, robots=%d, algo=%s\n",
           ctx->shm_id, ctx->sem_id, ctx->msg_id, num_robots, use_ga ? "GA" : "A*");
    
    return ctx;
}

void ipc_cleanup(IPCContext *ctx)
{
    if (!ctx) return;
    
    if (ctx->is_parent) {
        /* Only parent cleans up IPC resources */
        if (ctx->shm) {
            shmdt(ctx->shm);
        }
        if (ctx->shm_id != -1) {
            shmctl(ctx->shm_id, IPC_RMID, NULL);
        }
        if (ctx->sem_id != -1) {
            semctl(ctx->sem_id, 0, IPC_RMID);
        }
        if (ctx->msg_id != -1) {
            msgctl(ctx->msg_id, IPC_RMID, NULL);
        }
        printf("[IPC] Cleaned up resources\n");
    } else {
        /* Child just detaches from shared memory */
        if (ctx->shm) {
            shmdt(ctx->shm);
        }
    }
    
    free(ctx);
}

int ipc_init_building(IPCContext *ctx, Building *b)
{
    if (!ctx || !ctx->shm || !b) return 0;
    
    shm_lock(ctx);
    
    ctx->shm->width = b->width;
    ctx->shm->depth = b->depth;
    ctx->shm->height = b->height;
    
    /* Copy building cells from 3D grid to flat array */
    int total = b->width * b->depth * b->height;
    if (total > MAX_CELLS) {
        fprintf(stderr, "Building too large: %d cells (max %d)\n", total, MAX_CELLS);
        shm_unlock(ctx);
        return 0;
    }
    
    for (int z = 0; z < b->height; z++) {
        for (int y = 0; y < b->depth; y++) {
            for (int x = 0; x < b->width; x++) {
                int idx = z * (b->width * b->depth) + y * b->width + x;
                ctx->shm->cells[idx] = building_get_cell(b, x, y, z);
            }
        }
    }
    
    shm_unlock(ctx);
    return 1;
}

int ipc_init_survivors(IPCContext *ctx, Building *b)
{
    if (!ctx || !ctx->shm || !b) return 0;
    
    shm_lock(ctx);
    
    int count = 0;
    for (int z = 0; z < b->height && count < MAX_SURVIVORS; z++) {
        for (int y = 0; y < b->depth && count < MAX_SURVIVORS; y++) {
            for (int x = 0; x < b->width && count < MAX_SURVIVORS; x++) {
                if (building_get_cell(b, x, y, z) == CELL_SURVIVOR) {
                    ctx->shm->survivors[count].x = x;
                    ctx->shm->survivors[count].y = y;
                    ctx->shm->survivors[count].z = z;
                    ctx->shm->survivors[count].is_fed = 0;
                    ctx->shm->survivors[count].targeted_by = -1;
                    count++;
                }
            }
        }
    }
    ctx->shm->num_survivors = count;
    
    shm_unlock(ctx);
    
    printf("[IPC] Initialized %d survivors\n", count);
    return count;
}

/* Initialize sensor grid in shared memory from building's pre-computed sensors */
int ipc_init_sensors(IPCContext *ctx, Building *b)
{
    if (!ctx || !ctx->shm || !b || !b->sensors) return 0;
    
    shm_lock(ctx);
    
    /* Copy sensor readings from 3D building sensors to flat shared memory array */
    for (int z = 0; z < b->height; z++) {
        for (int y = 0; y < b->depth; y++) {
            for (int x = 0; x < b->width; x++) {
                int idx = z * (b->width * b->depth) + y * b->width + x;
                SensorReading sr = building_get_sensor(b, x, y, z);
                ctx->shm->heat_sensors[idx] = sr.heat_signal;
                ctx->shm->co2_sensors[idx] = sr.co2_signal;
            }
        }
    }
    
    shm_unlock(ctx);
    
    printf("[IPC] Initialized sensor grid (%d x %d x %d)\n", b->width, b->depth, b->height);
    return 1;
}

/* Get heat signal at position (used by robots for navigation) */
int shm_get_heat_signal(IPCContext *ctx, int x, int y, int z)
{
    if (!ctx || !ctx->shm) return 0;
    if (x < 0 || x >= ctx->shm->width || y < 0 || y >= ctx->shm->depth || 
        z < 0 || z >= ctx->shm->height) return 0;
    
    int idx = z * (ctx->shm->width * ctx->shm->depth) + y * ctx->shm->width + x;
    return ctx->shm->heat_sensors[idx];
}

/* Get CO2 signal at position (used by robots for navigation) */
int shm_get_co2_signal(IPCContext *ctx, int x, int y, int z)
{
    if (!ctx || !ctx->shm) return 0;
    if (x < 0 || x >= ctx->shm->width || y < 0 || y >= ctx->shm->depth || 
        z < 0 || z >= ctx->shm->height) return 0;
    
    int idx = z * (ctx->shm->width * ctx->shm->depth) + y * ctx->shm->width + x;
    return ctx->shm->co2_sensors[idx];
}

/* Get combined sensor signal (heat + co2) for gradient following */
int shm_get_combined_signal(IPCContext *ctx, int x, int y, int z)
{
    return shm_get_heat_signal(ctx, x, y, z) + shm_get_co2_signal(ctx, x, y, z);
}

/* Find survivor index at a given position (robot discovers survivor when stepping on it) */
int survivor_find_at_position(IPCContext *ctx, int x, int y, int z)
{
    if (!ctx || !ctx->shm) return -1;
    
    shm_lock(ctx);
    for (int i = 0; i < ctx->shm->num_survivors; i++) {
        SharedSurvivorState *s = &ctx->shm->survivors[i];
        if (s->x == x && s->y == y && s->z == z) {
            shm_unlock(ctx);
            return i;  /* Return survivor index */
        }
    }
    shm_unlock(ctx);
    return -1;  /* No survivor at this position */
}

/* ============ Shared Visited Operations ============ */

/* Mark a cell as visited (atomic operation) - returns 1 if newly marked, 0 if already visited */
int shm_mark_visited(IPCContext *ctx, int x, int y, int z)
{
    if (!ctx || !ctx->shm) return 0;
    if (x < 0 || x >= ctx->shm->width || y < 0 || y >= ctx->shm->depth || 
        z < 0 || z >= ctx->shm->height) return 0;
    
    int idx = z * (ctx->shm->width * ctx->shm->depth) + y * ctx->shm->width + x;
    
    shm_lock(ctx);
    int was_unvisited = (ctx->shm->shared_visited[idx] == 0);
    ctx->shm->shared_visited[idx] = 1;
    shm_unlock(ctx);
    
    return was_unvisited;
}

/* Check if a cell was visited by any robot */
int shm_is_visited(IPCContext *ctx, int x, int y, int z)
{
    if (!ctx || !ctx->shm) return 1;  /* Assume visited if invalid */
    if (x < 0 || x >= ctx->shm->width || y < 0 || y >= ctx->shm->depth || 
        z < 0 || z >= ctx->shm->height) return 1;
    
    int idx = z * (ctx->shm->width * ctx->shm->depth) + y * ctx->shm->width + x;
    return ctx->shm->shared_visited[idx];
}

/* Initialize floor survivor counts */
void shm_init_floor_survivors(IPCContext *ctx, Building *b)
{
    if (!ctx || !ctx->shm || !b) return;
    
    shm_lock(ctx);
    
    /* Clear floor counts */
    for (int z = 0; z < MAX_FLOORS; z++) {
        ctx->shm->floor_survivors_remaining[z] = 0;
    }
    
    /* Count survivors per floor */
    for (int i = 0; i < ctx->shm->num_survivors; i++) {
        int z = ctx->shm->survivors[i].z;
        if (z >= 0 && z < MAX_FLOORS) {
            ctx->shm->floor_survivors_remaining[z]++;
        }
    }
    
    shm_unlock(ctx);
}

/* Find next floor with unfed survivors, preferring floors below current */
int shm_get_floor_with_survivors(IPCContext *ctx, int current_floor)
{
    if (!ctx || !ctx->shm) return -1;
    
    shm_lock(ctx);
    
    /* First check floors below (descending) */
    for (int z = current_floor - 1; z >= 0; z--) {
        if (ctx->shm->floor_survivors_remaining[z] > 0) {
            shm_unlock(ctx);
            return z;
        }
    }
    
    /* Then check floors above (if robot can ascend) */
    for (int z = current_floor + 1; z < ctx->shm->height; z++) {
        if (ctx->shm->floor_survivors_remaining[z] > 0) {
            shm_unlock(ctx);
            return z;
        }
    }
    
    /* Check current floor again */
    if (ctx->shm->floor_survivors_remaining[current_floor] > 0) {
        shm_unlock(ctx);
        return current_floor;
    }
    
    shm_unlock(ctx);
    return -1;  /* No floors with survivors */
}

/* Decrement survivor count on a floor when one is fed */
void shm_decrement_floor_survivors(IPCContext *ctx, int floor)
{
    if (!ctx || !ctx->shm || floor < 0 || floor >= MAX_FLOORS) return;
    
    shm_lock(ctx);
    if (ctx->shm->floor_survivors_remaining[floor] > 0) {
        ctx->shm->floor_survivors_remaining[floor]--;
    }
    shm_unlock(ctx);
}

/* ============ Floor Coordination Functions ============ */

/* Claim a floor (increment robot count) */
void shm_claim_floor(IPCContext *ctx, int floor)
{
    if (!ctx || !ctx->shm || floor < 0 || floor >= MAX_FLOORS) return;
    
    shm_lock(ctx);
    ctx->shm->floor_robot_count[floor]++;
    shm_unlock(ctx);
}

/* Release a floor (decrement robot count) */
void shm_release_floor(IPCContext *ctx, int floor)
{
    if (!ctx || !ctx->shm || floor < 0 || floor >= MAX_FLOORS) return;
    
    shm_lock(ctx);
    if (ctx->shm->floor_robot_count[floor] > 0) {
        ctx->shm->floor_robot_count[floor]--;
    }
    shm_unlock(ctx);
}

/* Count unvisited walkable cells on a floor */
int shm_count_unvisited_on_floor(IPCContext *ctx, int floor)
{
    if (!ctx || !ctx->shm || floor < 0 || floor >= ctx->shm->height) return 0;
    
    int count = 0;
    int width = ctx->shm->width;
    int depth = ctx->shm->depth;
    
    shm_lock(ctx);
    for (int y = 0; y < depth; y++) {
        for (int x = 0; x < width; x++) {
            int idx = floor * (width * depth) + y * width + x;
            CellType cell = ctx->shm->cells[idx];
            /* Count walkable cells that haven't been visited */
            if ((cell == CELL_EMPTY || cell == CELL_SURVIVOR || cell == CELL_ENTRY ||
                 cell == CELL_HOLE_DESC || cell == CELL_HOLE_ASC) &&
                !ctx->shm->shared_visited[idx]) {
                count++;
            }
        }
    }
    shm_unlock(ctx);
    
    return count;
}

/* Get the best floor to work on - considers survivors, unvisited cells, and robot density */
int shm_get_best_floor(IPCContext *ctx, int current_floor, int num_floors)
{
    if (!ctx || !ctx->shm || num_floors <= 0) return -1;
    
    int best_floor = -1;
    int best_score = -1000000;  /* Score combines survivors, unvisited, and robot density */
    
    shm_lock(ctx);
    
    for (int z = num_floors - 1; z >= 0; z--) {  /* Prefer higher floors first */
        int survivors = ctx->shm->floor_survivors_remaining[z];
        int robots_on_floor = ctx->shm->floor_robot_count[z];
        
        /* Quick count of unvisited cells (sample for speed) */
        int unvisited = 0;
        int width = ctx->shm->width;
        int depth = ctx->shm->depth;
        for (int y = 0; y < depth; y += 2) {  /* Sample every other cell for speed */
            for (int x = 0; x < width; x += 2) {
                int idx = z * (width * depth) + y * width + x;
                if (!ctx->shm->shared_visited[idx]) {
                    CellType cell = ctx->shm->cells[idx];
                    if (cell == CELL_EMPTY || cell == CELL_SURVIVOR || cell == CELL_ENTRY ||
                        cell == CELL_HOLE_DESC || cell == CELL_HOLE_ASC) {
                        unvisited++;
                    }
                }
            }
        }
        
        /* Score formula: prioritize survivors, then unvisited cells, penalize crowded floors */
        int score = survivors * 100 + unvisited * 10 - robots_on_floor * 50;
        
        /* Slight preference for staying on current floor if scores are close */
        if (z == current_floor) score += 5;
        
        if (score > best_score) {
            best_score = score;
            best_floor = z;
        }
    }
    
    shm_unlock(ctx);
    
    /* Only return a floor if there's actually something to do there */
    if (best_score <= 0) return -1;
    
    return best_floor;
}

/* ============ Shared Memory Operations ============ */

int shm_lock(IPCContext *ctx)
{
    if (!ctx) return 0;
    /* SEM_UNDO ensures lock is released if process crashes */
    struct sembuf op = {SEM_SHM_MUTEX, -1, SEM_UNDO};
    while (semop(ctx->sem_id, &op, 1) == -1) {
        if (errno == EINTR) {
            /* Interrupted by signal - retry */
            continue;
        }
        if (errno != EIDRM) {
            perror("shm_lock semop failed");
        }
        return 0;  /* Lock failed */
    }
    return 1;  /* Lock acquired successfully */
}

void shm_unlock(IPCContext *ctx)
{
    if (!ctx) return;
    /* SEM_UNDO to match the lock */
    struct sembuf op = {SEM_SHM_MUTEX, 1, SEM_UNDO};
    while (semop(ctx->sem_id, &op, 1) == -1) {
        if (errno == EINTR) {
            /* Interrupted by signal - retry */
            continue;
        }
        if (errno != EIDRM) {
            perror("shm_unlock semop failed");
        }
        return;
    }
}

/* ============ Message Queue Operations ============ */

/* Send a robot event message to the queue */
int msg_send_event(IPCContext *ctx, int event_type, int x, int y, int z, int survivor_idx)
{
    if (!ctx || ctx->msg_id == -1) return 0;
    
    RobotMessage msg;
    msg.mtype = 1;  /* All messages use type 1 for broadcast */
    msg.robot_id = ctx->robot_id;
    msg.event_type = event_type;
    msg.x = x;
    msg.y = y;
    msg.z = z;
    msg.survivor_idx = survivor_idx;
    msg.extra_data = 0;
    
    /* Non-blocking send - don't wait if queue is full */
    if (msgsnd(ctx->msg_id, &msg, sizeof(RobotMessage) - sizeof(long), IPC_NOWAIT) == -1) {
        if (errno != EAGAIN) {
            /* EAGAIN just means queue is full, not a real error */
            perror("[MsgQ] msgsnd failed");
        }
        return 0;
    }
    
    DEBUG_PRINT("[MsgQ] Robot %d sent event: type=%d at (%d,%d,%d) survivor=%d\n",
           ctx->robot_id, event_type, x, y, z, survivor_idx);
    fflush(stdout);
    
    return 1;
}

/* Broadcast ALL_DONE message to all robots */
int msg_broadcast_all_done(IPCContext *ctx)
{
    if (!ctx || ctx->msg_id == -1) return 0;
    
    /* Send multiple ALL_DONE messages so all workers can receive one */
    RobotMessage msg;
    msg.mtype = 1;
    msg.robot_id = -1;  /* From coordinator */
    msg.event_type = MSG_TYPE_ALL_DONE;
    msg.x = msg.y = msg.z = 0;
    msg.survivor_idx = -1;
    msg.extra_data = ctx->shm ? ctx->shm->total_survivors_fed : 0;
    
    /* Send one message per robot */
    int num_robots = ctx->shm ? ctx->shm->num_robots : MAX_ROBOTS;
    for (int i = 0; i < num_robots; i++) {
        msgsnd(ctx->msg_id, &msg, sizeof(RobotMessage) - sizeof(long), IPC_NOWAIT);
    }
    
    DEBUG_PRINT("[MsgQ] Broadcast ALL_DONE to %d robots\n", num_robots);
    fflush(stdout);
    
    return 1;
}

/* Check if ALL_DONE message has been received (non-blocking peek) */
int msg_check_all_done(IPCContext *ctx)
{
    if (!ctx || ctx->msg_id == -1) return 0;
    
    RobotMessage msg;
    
    /* Non-blocking receive */
    ssize_t result = msgrcv(ctx->msg_id, &msg, sizeof(RobotMessage) - sizeof(long), 0, IPC_NOWAIT);
    
    if (result > 0) {
        if (msg.event_type == MSG_TYPE_ALL_DONE) {
            DEBUG_PRINT("[MsgQ] Robot %d received ALL_DONE signal\n", ctx->robot_id);
            fflush(stdout);
            return 1;
        }
        /* Process other message types if needed */
        if (msg.event_type == MSG_TYPE_SURVIVOR_FED) {
            DEBUG_PRINT("[MsgQ] Robot %d learned: survivor %d fed at (%d,%d,%d) by robot %d\n",
                   ctx->robot_id, msg.survivor_idx, msg.x, msg.y, msg.z, msg.robot_id);
            fflush(stdout);
        }
    }
    
    return 0;
}

/* ============ Cell Operations ============ */

static int cell_index(IPCContext *ctx, int x, int y, int z)
{
    return z * (ctx->shm->width * ctx->shm->depth) + y * ctx->shm->width + x;
}

int cell_try_acquire(IPCContext *ctx, int x, int y, int z, int robot_id)
{
    if (!ctx || !ctx->shm) return 0;

    int idx = cell_index(ctx, x, y, z);

    shm_lock(ctx);

    if (robot_id >= 0 && robot_id < MAX_ROBOTS) {
        ctx->shm->robots[robot_id].acquire_attempts++;
    }
    
    int occupant = ctx->shm->cell_occupancy[idx];
    int success = 0;
    
    if (occupant == -1 || occupant == robot_id) {
        ctx->shm->cell_occupancy[idx] = robot_id;
        success = 1;
    }

    if (!success && robot_id >= 0 && robot_id < MAX_ROBOTS) {
        ctx->shm->robots[robot_id].acquire_failures++;
    }
    
    shm_unlock(ctx);
    return success;
}

void cell_release(IPCContext *ctx, int x, int y, int z, int robot_id)
{
    if (!ctx || !ctx->shm) return;
    
    int idx = cell_index(ctx, x, y, z);
    
    shm_lock(ctx);
    
    if (ctx->shm->cell_occupancy[idx] == robot_id) {
        ctx->shm->cell_occupancy[idx] = -1;
    }
    
    shm_unlock(ctx);
}

int cell_is_free(IPCContext *ctx, int x, int y, int z)
{
    if (!ctx || !ctx->shm) return 0;
    
    int idx = cell_index(ctx, x, y, z);
    shm_lock(ctx);
    int free = (ctx->shm->cell_occupancy[idx] == -1);
    shm_unlock(ctx);
    
    return free;
}

int cell_is_entry(IPCContext *ctx, int x, int y, int z)
{
    if (!ctx || !ctx->shm) return 0;
    int idx = cell_index(ctx, x, y, z);
    return (ctx->shm->cells[idx] == CELL_ENTRY);
}

/* ============ Robot State Operations ============ */

void robot_update_position(IPCContext *ctx, int robot_id, int x, int y, int z)
{
    if (!ctx || !ctx->shm || robot_id < 0 || robot_id >= MAX_ROBOTS) return;
    
    shm_lock(ctx);
    
    /* Release old cell */
    SharedPosition old_pos = ctx->shm->robots[robot_id].pos;
    if (old_pos.valid) {
        int old_idx = cell_index(ctx, old_pos.x, old_pos.y, old_pos.z);
        if (ctx->shm->cell_occupancy[old_idx] == robot_id) {
            ctx->shm->cell_occupancy[old_idx] = -1;
        }
    }
    
    /* Update position */
    ctx->shm->robots[robot_id].pos.x = x;
    ctx->shm->robots[robot_id].pos.y = y;
    ctx->shm->robots[robot_id].pos.z = z;
    ctx->shm->robots[robot_id].pos.valid = 1;
    
    /* Occupy new cell */
    int new_idx = cell_index(ctx, x, y, z);
    ctx->shm->cell_occupancy[new_idx] = robot_id;
    
    shm_unlock(ctx);
}

SharedPosition robot_get_position(IPCContext *ctx, int robot_id)
{
    SharedPosition pos = {0, 0, 0, 0};
    if (!ctx || !ctx->shm || robot_id < 0 || robot_id >= MAX_ROBOTS) return pos;
    
    shm_lock(ctx);
    pos = ctx->shm->robots[robot_id].pos;
    shm_unlock(ctx);
    
    return pos;
}

void robot_set_done(IPCContext *ctx, int robot_id, int survivors_fed, int steps_taken)
{
    if (!ctx || !ctx->shm || robot_id < 0 || robot_id >= MAX_ROBOTS) return;
    
    shm_lock(ctx);
    ctx->shm->robots[robot_id].is_done = 1;
    ctx->shm->robots[robot_id].survivors_fed = survivors_fed;
    ctx->shm->robots[robot_id].steps_taken = steps_taken;
    shm_unlock(ctx);
}

void robot_record_step(IPCContext *ctx, int robot_id, int time_step, int x, int y, int z,
                       int heat, int co2, int fed, int food_stock, const char *action)
{
    if (!ctx || !ctx->shm || robot_id < 0 || robot_id >= MAX_ROBOTS) return;
    
    shm_lock(ctx);
    SharedRobotTrace *trace = &ctx->shm->traces[robot_id];
    if (trace->step_count < MAX_TRACE_STEPS) {
        SharedTraceStep *step = &trace->steps[trace->step_count];
        step->time_step = time_step;
        step->x = x;
        step->y = y;
        step->z = z;
        step->heat_signal = heat;
        step->co2_signal = co2;
        step->survivors_fed = fed;
        step->food_stock = food_stock;
        strncpy(step->action, action ? action : "move", sizeof(step->action) - 1);
        step->action[sizeof(step->action) - 1] = '\0';
        trace->step_count++;
    }
    shm_unlock(ctx);
}

/* ============ Survivor Operations ============ */

int survivor_try_claim(IPCContext *ctx, int survivor_idx, int robot_id)
{
    if (!ctx || !ctx->shm || survivor_idx < 0 || survivor_idx >= ctx->shm->num_survivors) return 0;
    
    shm_lock(ctx);
    
    int success = 0;
    SharedSurvivorState *s = &ctx->shm->survivors[survivor_idx];
    
    if (!s->is_fed) {
        /* Allow retargeting so idle robots can help even if another robot claimed */
        s->targeted_by = robot_id;
        ctx->shm->robots[robot_id].target_survivor_idx = survivor_idx;
        success = 1;
    }
    
    shm_unlock(ctx);
    return success;
}

int survivor_mark_fed(IPCContext *ctx, int survivor_idx, int robot_id)
{
    if (!ctx || !ctx->shm || survivor_idx < 0 || survivor_idx >= ctx->shm->num_survivors) return 0;
    
    shm_lock(ctx);
    
    SharedSurvivorState *s = &ctx->shm->survivors[survivor_idx];
    int actually_fed = 0;
    if (!s->is_fed) {
        s->is_fed = 1;
        ctx->shm->total_survivors_fed++;
        ctx->shm->robots[robot_id].survivors_fed++;
        
        /* Clear targeting since survivor is now fed */
        s->targeted_by = -1;
        ctx->shm->robots[robot_id].target_survivor_idx = -1;
        actually_fed = 1;
    }
    
    shm_unlock(ctx);
    return actually_fed;
}

int survivor_is_fed(IPCContext *ctx, int survivor_idx)
{
    if (!ctx || !ctx->shm || survivor_idx < 0 || survivor_idx >= ctx->shm->num_survivors) return 1;
    
    shm_lock(ctx);
    int fed = ctx->shm->survivors[survivor_idx].is_fed;
    shm_unlock(ctx);
    
    return fed;
}

int survivor_find_nearest_unclaimed(IPCContext *ctx, int x, int y, int z, int *out_idx)
{
    if (!ctx || !ctx->shm || !out_idx) return 0;
    
    shm_lock(ctx);
    
    int best_idx = -1;
    int best_dist = 999999;
    
    /* Pass 1: same-floor preference */
    for (int i = 0; i < ctx->shm->num_survivors; i++) {
        SharedSurvivorState *s = &ctx->shm->survivors[i];
        if (s->is_fed) continue;
        if (s->targeted_by != -1) continue;
        if (s->z != z) continue;
        int dist = abs(s->x - x) + abs(s->y - y);
        if (dist < best_dist) {
            best_dist = dist;
            best_idx = i;
        }
    }
    
    /* Pass 2: any floor if none on current */
    if (best_idx < 0) {
        for (int i = 0; i < ctx->shm->num_survivors; i++) {
            SharedSurvivorState *s = &ctx->shm->survivors[i];
            if (s->is_fed) continue;
            if (s->targeted_by != -1) continue;
            int dist = abs(s->x - x) + abs(s->y - y) + abs(s->z - z);
            if (dist < best_dist) {
                best_dist = dist;
                best_idx = i;
            }
        }
    }
    
    shm_unlock(ctx);
    
    if (best_idx >= 0) {
        *out_idx = best_idx;
        return 1;
    }
    return 0;
}

/* ============ Process Pool Implementation ============ */

/* Global task function pointer for workers (set before signaling) */
static PoolTaskFunc g_pool_task_func = NULL;
static void *g_pool_task_arg = NULL;

/* Worker process main loop - ONE-SHOT: wait for task, execute, exit */
static void pool_worker_loop(IPCContext *ctx, int worker_id)
{
    DEBUG_PRINT("[Pool Worker %d] Started (PID=%d), waiting for task...\n", worker_id, getpid());
    fflush(stdout);
    
    /* Block waiting for task signal - no polling needed for one-shot workers */
    /* Use SEM_UNDO so if worker crashes, semaphore is restored */
    struct sembuf wait_op = {SEM_POOL_TASK, -1, SEM_UNDO};
    
    if (semop(ctx->sem_id, &wait_op, 1) == -1) {
        DEBUG_PRINT("[Pool Worker %d] semop failed: %s\n", worker_id, strerror(errno));
        fflush(stdout);
        _exit(1);
    }
    
    DEBUG_PRINT("[Pool Worker %d] Got task signal\n", worker_id);
    fflush(stdout);
    
    /* Check for shutdown (in case we were signaled to terminate) */
    shm_lock(ctx);
    int shutdown = ctx->shm->pool_shutdown;
    shm_unlock(ctx);
    
    if (shutdown) {
        DEBUG_PRINT("[Pool Worker %d] Shutdown flag set, exiting\n", worker_id);
        fflush(stdout);
        _exit(0);
    }
    
    /* Execute task */
    if (g_pool_task_func) {
        DEBUG_PRINT("[Pool Worker %d] Executing task...\n", worker_id);
        fflush(stdout);
        g_pool_task_func(ctx, g_pool_task_arg, worker_id);
    } else {
        DEBUG_PRINT("[Pool Worker %d] ERROR: No task function!\n", worker_id);
        fflush(stdout);
    }
    
    /* Signal completion */
    shm_lock(ctx);
    ctx->shm->pool_workers_done++;
    int done_count = ctx->shm->pool_workers_done;
    int num_workers = ctx->shm->num_robots;
    shm_unlock(ctx);
    
    struct sembuf done_op = {SEM_POOL_DONE, 1, 0};
    if (semop(ctx->sem_id, &done_op, 1) == -1) {
        perror("[Pool Worker] semop done failed");
    }
    
    DEBUG_PRINT("[Pool Worker %d] Task complete (done: %d/%d)\n", worker_id, done_count, num_workers);
    fflush(stdout);
    
    _exit(0);
}

/* Create a process pool with num_workers worker processes */
ProcessPool* pool_create(IPCContext *ctx, int num_workers, PoolTaskFunc task_func, void *task_arg)
{
    if (!ctx || num_workers < 1 || num_workers > MAX_ROBOTS) return NULL;
    if (!task_func) {
        fprintf(stderr, "[Pool] Error: task_func cannot be NULL\n");
        return NULL;
    }
    
    ProcessPool *pool = (ProcessPool *)calloc(1, sizeof(ProcessPool));
    if (!pool) return NULL;
    
    pool->ctx = ctx;
    pool->num_workers = num_workers;
    pool->task_func = task_func;
    pool->task_arg = task_arg;
    
    /* CRITICAL: Set global task function BEFORE forking so workers inherit it */
    g_pool_task_func = task_func;
    g_pool_task_arg = task_arg;
    
    DEBUG_PRINT("[Pool] Creating pool with %d workers...\n", num_workers);
    fflush(stdout);
    
    /* Fork worker processes */
    for (int i = 0; i < num_workers; i++) {
        pid_t pid = fork();
        
        if (pid == -1) {
            perror("fork failed");
            /* Kill already forked workers */
            for (int j = 0; j < i; j++) {
                kill(pool->worker_pids[j], SIGTERM);
                waitpid(pool->worker_pids[j], NULL, 0);
            }
            free(pool);
            return NULL;
        } else if (pid == 0) {
            /* Child process - become worker */
            ctx->is_parent = 0;
            ctx->robot_id = i;
            pool_worker_loop(ctx, i);
            _exit(0);  /* Should never reach here */
        } else {
            /* Parent process */
            pool->worker_pids[i] = pid;
            ctx->child_pids[i] = pid;
            DEBUG_PRINT("[Pool] Worker %d forked (PID=%d)\n", i, pid);
        }
    }
    
    DEBUG_PRINT("[Pool] All %d workers ready\n", num_workers);
    fflush(stdout);
    
    return pool;
}

/* Execute the task on all workers in the pool */
int pool_execute(ProcessPool *pool)
{
    if (!pool || !pool->ctx) return 0;
    
    IPCContext *ctx = pool->ctx;
    
    /* Reset completion counter */
    shm_lock(ctx);
    ctx->shm->pool_workers_done = 0;
    ctx->shm->pool_task_ready = 1;
    shm_unlock(ctx);
    
    /* Signal all workers to start (increment semaphore by num_workers) */
    for (int i = 0; i < pool->num_workers; i++) {
        struct sembuf signal_op = {SEM_POOL_TASK, 1, 0};
        semop(ctx->sem_id, &signal_op, 1);
    }
    
    return 1;
}

/* Wait for all workers to complete current task */
void pool_wait(ProcessPool *pool)
{
    if (!pool || !pool->ctx) return;
    
    int num_workers = pool->num_workers;
    int received = 0;
    
    DEBUG_PRINT("[Pool] Waiting for %d workers to complete...\n", num_workers);
    fflush(stdout);
    
    /* Wait for done signals from all workers (each worker signals once) */
    struct sembuf wait_op = {SEM_POOL_DONE, -1, IPC_NOWAIT};
    int max_attempts = 1200;  /* 120 seconds at 100ms intervals */
    
    for (int attempt = 0; attempt < max_attempts && received < num_workers; attempt++) {
        /* Try non-blocking wait to consume done signals */
        while (semop(pool->ctx->sem_id, &wait_op, 1) == 0) {
            received++;
            if (received >= num_workers) break;
        }
        
        if (received >= num_workers) {
            break;
        }
        
        if (errno != EAGAIN) {
            /* Real error */
            perror("[Pool] semop wait error");
            break;
        }
        
        /* Also check done counter in shared memory as backup */
        shm_lock(pool->ctx);
        int done = pool->ctx->shm->pool_workers_done;
        shm_unlock(pool->ctx);
        
        if (done >= num_workers) {
            DEBUG_PRINT("[Pool] All workers done (via counter)\n");
            break;
        }
        
        /* Wait 100ms before next check */
        usleep(100000);
        
        /* Print progress every 5 seconds */
        if (attempt > 0 && attempt % 50 == 0) {
            DEBUG_PRINT("[Pool] Still waiting... received %d/%d signals\n", received, num_workers);
            fflush(stdout);
        }
    }
    
    DEBUG_PRINT("[Pool] Received %d/%d done signals\n", received, num_workers);
    fflush(stdout);
    
    /* Reset task state */
    shm_lock(pool->ctx);
    pool->ctx->shm->pool_task_ready = 0;
    shm_unlock(pool->ctx);
}

/* Destroy the process pool and terminate all workers */
void pool_destroy(ProcessPool *pool)
{
    if (!pool) return;
    
    IPCContext *ctx = pool->ctx;
    
    DEBUG_PRINT("[Pool] Shutting down %d workers...\\n", pool->num_workers);
    fflush(stdout);
    
    /* Set shutdown flag */
    shm_lock(ctx);
    ctx->shm->pool_shutdown = 1;
    shm_unlock(ctx);
    
    /* Signal all workers to wake up and check shutdown */
    for (int i = 0; i < pool->num_workers; i++) {
        struct sembuf signal_op = {SEM_POOL_TASK, 1, 0};
        semop(ctx->sem_id, &signal_op, 1);
    }
    
    /* Wait for workers with timeout - use WNOHANG to avoid blocking */
    int remaining = pool->num_workers;
    int waited[MAX_ROBOTS] = {0};
    
    for (int attempt = 0; attempt < 100 && remaining > 0; attempt++) {
        for (int i = 0; i < pool->num_workers; i++) {
            if (waited[i]) continue;
            
            int status;
            pid_t result = waitpid(pool->worker_pids[i], &status, WNOHANG);
            
            if (result > 0) {
                DEBUG_PRINT("[Pool] Worker %d exited with status %d\\n", i, WEXITSTATUS(status));
                waited[i] = 1;
                remaining--;
            } else if (result == -1) {
                /* Error - process may not exist */
                waited[i] = 1;
                remaining--;
            }
        }
        
        if (remaining > 0) {
            usleep(50000);  /* 50ms */
        }
    }
    
    /* Force kill any remaining workers */
    for (int i = 0; i < pool->num_workers; i++) {
        if (!waited[i]) {
            DEBUG_PRINT("[Pool] Force killing worker %d\\n", i);
            kill(pool->worker_pids[i], SIGKILL);
            waitpid(pool->worker_pids[i], NULL, 0);
        }
    }
    
    DEBUG_PRINT("[Pool] All workers terminated\\n");
    fflush(stdout);
    
    free(pool);
}
