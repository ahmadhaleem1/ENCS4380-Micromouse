/* M1: explore the maze, go home, then take the shortest known route. */
#include "mouse_hal.h"
#include <stdio.h>

#define CELL_CAPACITY (MM_MAX_SIZE * MM_MAX_SIZE)
#define UNREACHABLE CELL_CAPACITY

typedef struct {
    uint8_t walls;
    uint8_t known;
} cell_t;

typedef struct {
    int x, y, heading;
} pose_t;

typedef struct {
    int x0, y0, x1, y1;
} target_t;

/*
 * Shared map/motion interface for Person 1.
 * map_init clears cells and sets pose to (0,0,N); maze is already set.
 * map_observe records and mirrors the current L/F/R sensor readings.
 * move_absolute turns to dir and attempts one cell. Record the traversed
 * edge as open on MM_OK or as a wall on MM_BLOCKED, mirroring either result.
 * Update x/y only on MM_OK. Return MM_FAULT if the pose is unreliable.
 * If the requested edge is unknown, sense it after turning before moving.
 */
static mm_maze_t maze;
static cell_t cells[MM_MAX_SIZE][MM_MAX_SIZE]; /* [y][x] */
static pose_t pose;
static const int dx[] = {0, 1, 0, -1};
static const int dy[] = {1, 0, -1, 0};

static void map_init(void);
static void map_observe(void);
static mm_status_t move_absolute(int dir);

static uint16_t distance[MM_MAX_SIZE][MM_MAX_SIZE];
static uint16_t queue[CELL_CAPACITY];

static bool can_cross(int x, int y, int dir, bool confirmed_only)
{
    int nx = x + dx[dir];
    int ny = y + dy[dir];
    if (nx < 0 || nx >= maze.width || ny < 0 || ny >= maze.height)
        return false;

    uint8_t bit = MM_WALL(dir);
    const cell_t *cell = &cells[y][x];
    if (!(cell->known & bit))
        return !confirmed_only;
    return !(cell->walls & bit);
}

static void flood_fill(target_t target, bool confirmed_only)
{
    int head = 0, tail = 0;
    for (int y = 0; y < maze.height; ++y)
        for (int x = 0; x < maze.width; ++x)
            distance[y][x] = UNREACHABLE;

    /* Start the queue with every target cell at distance zero. */
    for (int y = target.y0; y <= target.y1; ++y) {
        for (int x = target.x0; x <= target.x1; ++x) {
            distance[y][x] = 0;
            queue[tail++] = (uint16_t)(y * maze.width + x);
        }
    }

    /* Add each reachable cell to the queue once. */
    while (head < tail) {
        int cell = queue[head++];
        int x = cell % maze.width, y = cell / maze.width;
        for (int dir = MM_NORTH; dir <= MM_WEST; ++dir) {
            if (!can_cross(x, y, dir, confirmed_only))
                continue;
            int nx = x + dx[dir], ny = y + dy[dir];
            if (distance[ny][nx] == UNREACHABLE) {
                distance[ny][nx] = distance[y][x] + 1;
                queue[tail++] = (uint16_t)(ny * maze.width + nx);
            }
        }
    }

    for (int y = 0; y < maze.height; ++y) {
        for (int x = 0; x < maze.width; ++x) {
            char label[12];
            unsigned d = distance[y][x];
            if (d == UNREACHABLE) {
                mm_label(x, y, "-");
            } else {
                snprintf(label, sizeof label, "%u", d);
                mm_label(x, y, label);
            }
            mm_mark(x, y, d == 0 ? MM_COLOR_GREEN : MM_COLOR_NONE);
        }
    }
}

static int next_direction(bool confirmed_only)
{
    /* If two routes are equally short, try going straight first. */
    static const int offsets[] = {0, 3, 1, 2};
    int current = distance[pose.y][pose.x];
    if (current == UNREACHABLE)
        return -1;

    for (int i = 0; i < 4; ++i) {
        int dir = (pose.heading + offsets[i]) & 3;
        if (!can_cross(pose.x, pose.y, dir, confirmed_only))
            continue;
        int nx = pose.x + dx[dir], ny = pose.y + dy[dir];
        if (distance[ny][nx] == current - 1)
            return dir;
    }
    return -1;
}

static void dump_map(void)
{
    mm_map_begin();
    for (int y = 0; y < maze.height; ++y)
        for (int x = 0; x < maze.width; ++x)
            mm_map_cell(x, y, cells[y][x].walls, cells[y][x].known);
    mm_map_end();
}

typedef enum { PHASE_DONE, PHASE_RESET, PHASE_FAILED } phase_result_t;

static phase_result_t run_phase(const char *name, target_t target,
                                bool confirmed_only, bool observe)
{
    unsigned moves = 0;
    bool need_flood = true;
    mm_log("%s started", name);
    for (;;) {
        if (mm_reset_requested()) {
            pose = (pose_t){0, 0, MM_NORTH};
            mm_reset_done();
            mm_log("reset: restarting exploration with the saved map");
            return PHASE_RESET;
        }

        if (observe)
            map_observe();

        /* Recalculate after sensing or when a move finds a new wall. */
        if (observe || need_flood)
            flood_fill(target, confirmed_only);
        need_flood = false;

        uint16_t current = distance[pose.y][pose.x];
        if (current == 0) {
            mm_log("%s complete at (%d,%d), %u moves", name, pose.x, pose.y, moves);
            dump_map();
            return PHASE_DONE;
        }

        int dir = next_direction(confirmed_only);
        if (dir < 0) {
            mm_log("%s stopped: no route from (%d,%d)", name, pose.x, pose.y);
            return PHASE_FAILED;
        }

        mm_status_t status = move_absolute(dir);
        if (status == MM_FAULT) {
            mm_log("%s stopped: motion fault", name);
            return PHASE_FAILED;
        }
        if (status == MM_BLOCKED) {
            need_flood = true;
        } else {
            ++moves;
        }
    }
}

void solver_run(void)
{
    mm_begin("T22");
    maze = mm_maze();
    if (maze.width < 1 || maze.width > MM_MAX_SIZE ||
        maze.height < 1 || maze.height > MM_MAX_SIZE ||
        maze.goal_x0 < 0 || maze.goal_x1 >= maze.width ||
        maze.goal_y0 < 0 || maze.goal_y1 >= maze.height ||
        maze.goal_x0 > maze.goal_x1 || maze.goal_y0 > maze.goal_y1) {
        mm_log("invalid maze dimensions or goal");
        return;
    }
    map_init();

    target_t goal = {maze.goal_x0, maze.goal_y0, maze.goal_x1, maze.goal_y1};
    target_t home = {0, 0, 0, 0};
    phase_result_t result;
    do {
        result = run_phase("explore", goal, false, true);
        if (result == PHASE_DONE)
            result = run_phase("return", home, true, true);
        if (result == PHASE_DONE)
            result = run_phase("speed", goal, true, false);
    } while (result == PHASE_RESET);
    if (result == PHASE_FAILED)
        dump_map();
}
