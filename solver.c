/*
 * solver.c - Team 22 - robot name: Salsabil
 * M1: explore to configured goal, return to (0,0), shortest known route.
 * Portable: depends only on mouse_hal.h and the C standard library.
 */
#include "mouse_hal.h"
#include <stdio.h>
#include <string.h>

#define MM_INF (MM_MAX_SIZE * MM_MAX_SIZE + 1)
#define GUARD_MULTIPLIER 32

static int maze_w, maze_h;
static int goal_x0, goal_y0, goal_x1, goal_y1;
static int px, py, heading;
static uint8_t wall[MM_MAX_SIZE][MM_MAX_SIZE];
static uint8_t known[MM_MAX_SIZE][MM_MAX_SIZE];
static int distm[MM_MAX_SIZE][MM_MAX_SIZE];
static const int dxs[4] = {0, 1, 0, -1};
static const int dys[4] = {1, 0, -1, 0};

typedef enum { RUN_FAILED = -1, RUN_RESET = 0, RUN_DONE = 1 } run_result_t;

static int in_maze(int x, int y)
{
    return x >= 0 && y >= 0 && x < maze_w && y < maze_h;
}

static int at_target(int x, int y, int want_goal)
{
    if (want_goal)
        return x >= goal_x0 && x <= goal_x1 && y >= goal_y0 && y <= goal_y1;
    return x == 0 && y == 0;
}

static void note_edge(int x, int y, int dir, int blocked)
{
    int nx, ny, opp;
    uint8_t bit;
    if (!in_maze(x, y)) return;

    nx = x + dxs[dir];
    ny = y + dys[dir];
    /* An edge outside the reported maze is necessarily a wall. */
    if (!in_maze(nx, ny)) blocked = 1;

    bit = MM_WALL(dir);
    known[y][x] |= bit;
    if (blocked) wall[y][x] |= bit;
    else wall[y][x] &= (uint8_t)~bit;

    if (!in_maze(nx, ny)) return;
    opp = (dir + 2) & 3;
    bit = MM_WALL(opp);
    known[ny][nx] |= bit;
    if (blocked) wall[ny][nx] |= bit;
    else wall[ny][nx] &= (uint8_t)~bit;
}

static void sense_here(void)
{
    uint8_t s = mm_sense();
    int left = (heading + 3) & 3;
    int front = heading;
    int right = (heading + 1) & 3;
    note_edge(px, py, left, (s & MM_SEE_LEFT) != 0);
    note_edge(px, py, front, (s & MM_SEE_FRONT) != 0);
    note_edge(px, py, right, (s & MM_SEE_RIGHT) != 0);
    if (s & MM_SEE_LEFT) mm_show_wall(px, py, left);
    if (s & MM_SEE_FRONT) mm_show_wall(px, py, front);
    if (s & MM_SEE_RIGHT) mm_show_wall(px, py, right);
}

static int passable(int x, int y, int dir, int unknown_open)
{
    int nx = x + dxs[dir];
    int ny = y + dys[dir];
    uint8_t bit = MM_WALL(dir);
    if (!in_maze(nx, ny)) return 0;
    if (known[y][x] & bit) return !(wall[y][x] & bit);
    return unknown_open;
}

static void show_dist(void)
{
    char buf[12];
    for (int y = 0; y < maze_h; ++y)
        for (int x = 0; x < maze_w; ++x)
            if (distm[y][x] >= MM_INF)
                mm_label(x, y, NULL);
            else {
                snprintf(buf, sizeof buf, "%d", distm[y][x]);
                mm_label(x, y, buf);
            }
}

static void flood(int want_goal, int unknown_open)
{
    int queue[MM_MAX_SIZE * MM_MAX_SIZE];
    int head = 0, tail = 0;
    for (int y = 0; y < maze_h; ++y)
        for (int x = 0; x < maze_w; ++x) {
            distm[y][x] = MM_INF;
            if (at_target(x, y, want_goal)) {
                distm[y][x] = 0;
                queue[tail++] = y * maze_w + x;
            }
        }

    while (head < tail) {
        int cell = queue[head++];
        int x = cell % maze_w, y = cell / maze_w;
        for (int dir = 0; dir < 4; ++dir) {
            int nx, ny;
            if (!passable(x, y, dir, unknown_open)) continue;
            nx = x + dxs[dir]; ny = y + dys[dir];
            if (distm[ny][nx] != MM_INF) continue;
            distm[ny][nx] = distm[y][x] + 1;
            queue[tail++] = ny * maze_w + nx;
        }
    }
    show_dist();
}

static int choose_dir(int unknown_open)
{
    int best = -1;
    int best_d = distm[py][px];
    /* Break ties toward straight, then left, right, back. */
    static const int offsets[4] = {0, 3, 1, 2};
    for (int i = 0; i < 4; ++i) {
        int d = (heading + offsets[i]) & 3;
        int nd;
        if (!passable(px, py, d, unknown_open)) continue;
        nd = distm[py + dys[d]][px + dxs[d]];
        if (nd < best_d) { best = d; best_d = nd; }
    }
    return best;
}

static int face(int dir)
{
    int diff = (dir - heading) & 3;
    if (diff == 0) return 1;
    if (mm_turn(diff == 3 ? -1 : diff) != MM_OK) {
        mm_log("motion fault: turn; pose may be unreliable");
        return 0;
    }
    heading = dir;
    return 1;
}

/* A single-cell command keeps the pose reliable after MM_BLOCKED.
 *  1: moved, 0: known or newly detected wall, -1: motion fault.
 */
static int step_forward(void)
{
    int nx = px + dxs[heading];
    int ny = py + dys[heading];
    mm_status_t status;
    if (!in_maze(nx, ny)) {
        note_edge(px, py, heading, 1);
        return 0;
    }
    if (!passable(px, py, heading, 0)) return 0;

    status = mm_forward(1);
    if (status == MM_OK) {
        note_edge(px, py, heading, 0);
        px = nx; py = ny;
        return 1;
    }
    if (status == MM_BLOCKED) {
        note_edge(px, py, heading, 1);
        mm_show_wall(px, py, heading);
        mm_log("blocked at (%d,%d) facing %d; pose unchanged", px, py, heading);
        return 0;
    }
    mm_log("motion fault: forward; stopping");
    return -1;
}

static void dump_map(void)
{
    mm_map_begin();
    for (int y = 0; y < maze_h; ++y)
        for (int x = 0; x < maze_w; ++x)
            mm_map_cell(x, y, wall[y][x], known[y][x]);
    mm_map_end();
}

static run_result_t go_until(const char *phase, int want_goal,
                             int unknown_open, int observe)
{
    int guard = maze_w * maze_h * GUARD_MULTIPLIER;
    int moves = 0;
    mm_log("%s started", phase);
    while (guard-- > 0) {
        int dir, previous_heading, status;
        if (mm_reset_requested()) {
            px = py = 0;
            heading = MM_NORTH;
            mm_reset_done();
            mm_log("reset during %s; restarting exploration (map kept)", phase);
            return RUN_RESET;
        }
        if (observe) sense_here();
        flood(want_goal, unknown_open);
        if (at_target(px, py, want_goal)) {
            mm_log("%s complete at (%d,%d) moves=%d", phase, px, py, moves);
            dump_map(); /* The assignment asks for a map dump after EACH phase. */
            return RUN_DONE;
        }
        dir = choose_dir(unknown_open);
        if (dir < 0) {
            mm_log("%s failed: no route at (%d,%d)", phase, px, py);
            dump_map();
            return RUN_FAILED;
        }
        previous_heading = heading;
        if (!face(dir)) { dump_map(); return RUN_FAILED; }
        /* On exploration, sense new front before any newly chosen turn. */
        if (observe && dir != previous_heading) continue;
        if (observe && !(known[py][px] & MM_WALL(dir))) {
            sense_here();
            continue;
        }
        status = step_forward();
        if (status < 0) { dump_map(); return RUN_FAILED; }
        if (status > 0) {
            ++moves;
            mm_mark(px, py, want_goal ? MM_COLOR_BLUE : MM_COLOR_ORANGE);
        }
        /* On a wall collision, re-sense and recalculate next iteration. */
    }
    mm_log("%s failed: guard exceeded", phase);
    dump_map();
    return RUN_FAILED;
}

void solver_run(void)
{
    mm_maze_t maze;
    run_result_t result;
    mm_begin("T22");
    maze = mm_maze();
    if (maze.width < 1 || maze.width > MM_MAX_SIZE ||
        maze.height < 1 || maze.height > MM_MAX_SIZE ||
        maze.goal_x0 < 0 || maze.goal_x0 > maze.goal_x1 ||
        maze.goal_y0 < 0 || maze.goal_y0 > maze.goal_y1 ||
        maze.goal_x1 >= maze.width || maze.goal_y1 >= maze.height) {
        mm_log("invalid maze size or goal");
        return;
    }
    maze_w = maze.width; maze_h = maze.height;
    goal_x0 = maze.goal_x0; goal_y0 = maze.goal_y0;
    goal_x1 = maze.goal_x1; goal_y1 = maze.goal_y1;
    px = py = 0; heading = MM_NORTH;
    memset(wall, 0, sizeof wall);
    memset(known, 0, sizeof known);

    mm_log("solver started: maze %dx%d, goal (%d,%d)-(%d,%d)",
           maze_w, maze_h, goal_x0, goal_y0, goal_x1, goal_y1);
    for (int y = goal_y0; y <= goal_y1; ++y)
        for (int x = goal_x0; x <= goal_x1; ++x)
            mm_mark(x, y, MM_COLOR_GREEN);

    do {
        result = go_until("explore", 1, 1, 1);
        if (result == RUN_DONE)
            result = go_until("return", 0, 0, 1);
        if (result == RUN_DONE)
            result = go_until("speed", 1, 0, 0);
    } while (result == RUN_RESET);
}
