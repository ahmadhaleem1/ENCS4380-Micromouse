/*
 * solver.c - Team T22 - robot name: salsabil
 *
 * Your maze solver. This file must:
 *   - include only mouse_hal.h and standard C headers (no simulator API,
 *     no Arduino or ESP32 headers),
 *   - talk to the mouse only through mm_... functions,
 *   - never print with printf(); use mm_log() instead,
 *   - never assume the maze size or goal; read them from mm_maze().
 * The same file must build unchanged for the simulator and for the ESP32.
 */
#include "mouse_hal.h"

static mm_maze_t maze;
static struct {
    uint8_t walls;
    uint8_t known;
} cells[MM_MAX_SIZE][MM_MAX_SIZE];

static struct {
    int x;
    int y;
    int heading;
} pose;

static const int dx[] = {0, 1, 0, -1};
static const int dy[] = {1, 0, -1, 0};

static void map_init(void)
{
    pose.x = 0;
    pose.y = 0;
    pose.heading = MM_NORTH;

    for (int y = 0; y < maze.height; ++y) {
        for (int x = 0; x < maze.width; ++x) {
            cells[y][x].walls = 0;
            cells[y][x].known = 0;
        }
    }
}

static void set_cell_edge(int x, int y, int dir, bool wall)
{
    uint8_t bit = MM_WALL(dir);
    cells[y][x].known |= bit;
    if (wall) {
        cells[y][x].walls |= bit;
    } else {
        cells[y][x].walls &= (uint8_t)~bit;
    }
}

static void record_edge(int x, int y, int dir, bool wall)
{
    int nx = x + dx[dir];
    int ny = y + dy[dir];
    if (nx < 0 || nx >= maze.width || ny < 0 || ny >= maze.height) {
        set_cell_edge(x, y, dir, true);
        return;
    }

    set_cell_edge(x, y, dir, wall);
    set_cell_edge(nx, ny, (dir + 2) % 4, wall);
}

static void map_observe(void)
{
    uint8_t sensed = mm_sense();
    record_edge(pose.x, pose.y, (pose.heading + 3) % 4,
                (sensed & MM_SEE_LEFT) != 0);
    record_edge(pose.x, pose.y, pose.heading,
                (sensed & MM_SEE_FRONT) != 0);
    record_edge(pose.x, pose.y, (pose.heading + 1) % 4,
                (sensed & MM_SEE_RIGHT) != 0);
}

static mm_status_t move_absolute(int dir)
{
    if (dir < MM_NORTH || dir > MM_WEST) {
        return MM_FAULT;
    }

    int turn = (dir - pose.heading + 4) % 4;
    if (turn != 0) {
        if (mm_turn(turn == 3 ? -1 : turn) != MM_OK) {
            return MM_FAULT;
        }
        pose.heading = dir;
    }

    int nx = pose.x + dx[dir];
    int ny = pose.y + dy[dir];
    if (nx < 0 || nx >= maze.width || ny < 0 || ny >= maze.height) {
        record_edge(pose.x, pose.y, dir, true);
        return MM_BLOCKED;
    }

    uint8_t bit = MM_WALL(dir);
    if (!(cells[pose.y][pose.x].known & bit)) {
        map_observe();
    }
    if (cells[pose.y][pose.x].walls & bit) {
        return MM_BLOCKED;
    }

    mm_status_t status = mm_forward(1);
    if (status == MM_OK) {
        record_edge(pose.x, pose.y, dir, false);
        pose.x = nx;
        pose.y = ny;
    } else if (status == MM_BLOCKED) {
        record_edge(pose.x, pose.y, dir, true);
    }
    return status;
}

void solver_run(void)
{
    mm_begin("T22");

    maze = mm_maze();
    mm_log("solver started: maze %dx%d", maze.width, maze.height);
    map_init();
    mm_log("starting pose: x=%d, y=%d, heading=%d",
           pose.x, pose.y, pose.heading);
    map_observe();
    mm_log("observed starting cell: walls=%d, known=%d",
           cells[0][0].walls, cells[0][0].known);
    if (maze.height > 1) {
        mm_log("north neighbor: walls=%d, known=%d",
               cells[1][0].walls, cells[1][0].known);
    }

    /* Temporary check: drive one cell north from the starting pose. */
    mm_status_t status = move_absolute(MM_NORTH);
    mm_log("forward result: status=%d, x=%d, y=%d, heading=%d",
           status, pose.x, pose.y, pose.heading);
    if (status == MM_OK && maze.width > 1) {
        status = move_absolute(MM_EAST);
        mm_log("east result: status=%d, x=%d, y=%d, heading=%d",
               status, pose.x, pose.y, pose.heading);
        mm_log("shared wall: east=%d, west=%d",
               (cells[1][0].known & cells[1][0].walls & MM_WALL(MM_EAST)) != 0,
               (cells[1][1].known & cells[1][1].walls & MM_WALL(MM_WEST)) != 0);
    }

    /* M1 step 1 (week of 25 Oct): map and position
     *   - a wall map for every cell, using MM_WALL(dir) bits
     *   - track x, y and heading after every mm_forward() / mm_turn()
     *   - convert mm_sense() (relative) into absolute walls
     *
     * M1 step 2 (week of 1 Nov): flood fill with a queue, show the
     *   distances with mm_label()
     *
     * M1 step 3 (week of 8 Nov): explore to the goal, return to the
     *   start, then run the shortest known path
     *
     * M1 step 4 (week of 15 Nov): report your map with mm_map_begin(),
     *   mm_map_cell() for every cell, mm_map_end()
     */
}
