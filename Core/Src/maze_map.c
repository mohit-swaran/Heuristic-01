/*
 * maze_map.c
 *
 *  Created on: Dec 21, 2026
 *      Author: mohit
 */

#include "maze_map.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static uint8_t mazecell[MAZE_CELL_N][MAZE_CELL_N];

void mazeInit(void) {
    memset(mazecell, 0, sizeof(mazecell));
    for (uint8_t i = 0; i < MAZE_CELL_N; ++i) {
        mazecell[0][i] |= WALL_S;
        mazecell[MAZE_CELL_N - 1][i] |= WALL_N;
        mazecell[i][0] |= WALL_W;
        mazecell[i][MAZE_CELL_N - 1] |= WALL_E;
    }
}

bool mazeSetSide(uint8_t row, uint8_t col, uint8_t dir, bool is_open) {
    if (row >= MAZE_CELL_N || col >= MAZE_CELL_N) {
        return false;
    }

    if ((col == 0u && dir == DIR_W) || (col == MAZE_CELL_N - 1u && dir == DIR_E) ||
        (row == 0u && dir == DIR_S) || (row == MAZE_CELL_N - 1u && dir == DIR_N)) {
        return false;
    }

    uint8_t n_row = row;
    uint8_t n_col = col;
    uint8_t opp_dir = 0u;

    switch (dir) {
        case DIR_N: n_row = (uint8_t)(row + 1u); opp_dir = DIR_S; break;
        case DIR_E: n_col = (uint8_t)(col + 1u); opp_dir = DIR_W; break;
        case DIR_S: n_row = (uint8_t)(row - 1u); opp_dir = DIR_N; break;
        case DIR_W: n_col = (uint8_t)(col - 1u); opp_dir = DIR_E; break;
        default:    return false;
    }

    uint8_t wall_bit     = (uint8_t)(dir << 4);
    uint8_t opp_wall_bit = (uint8_t)(opp_dir << 4);
    uint8_t old_curr     = mazecell[row][col];
    uint8_t old_nbr      = mazecell[n_row][n_col];

    if (is_open) {
        mazecell[row][col]     = (uint8_t)((old_curr & ~wall_bit)     | dir);
        mazecell[n_row][n_col] = (uint8_t)((old_nbr  & ~opp_wall_bit) | opp_dir);
    } else {
        mazecell[row][col]     = (uint8_t)((old_curr & ~dir)     | wall_bit);
        mazecell[n_row][n_col] = (uint8_t)((old_nbr  & ~opp_dir) | opp_wall_bit);
    }

    return (mazecell[row][col] != old_curr) || (mazecell[n_row][n_col] != old_nbr);
}

uint8_t mazeGetCell(uint8_t row, uint8_t col){
	if(row < MAZE_CELL_N && col < MAZE_CELL_N){
		return mazecell[row][col];
	}
	return 0;
}

bool mazeIsOpen(uint8_t row, uint8_t col, uint8_t dir){
	if(row < MAZE_CELL_N && col < MAZE_CELL_N){
		return (dir & mazecell[row][col]);
	}
	return false;
}
 
bool mazeIsWall(uint8_t row, uint8_t col, uint8_t dir){
	if(row < MAZE_CELL_N && col < MAZE_CELL_N){
		return (dir << 4 & mazecell[row][col]);
	}
	return false;
}

bool mazeIsKnown(uint8_t row, uint8_t col, uint8_t dir){
	if(row < MAZE_CELL_N && col < MAZE_CELL_N){
		return mazeIsWall(row, col, dir) || mazeIsOpen(row, col, dir);
	}
	return false;
}

bool mazeIsFullyScanned(uint8_t row, uint8_t col){
	if(row < MAZE_CELL_N && col < MAZE_CELL_N){
		uint8_t cell = mazeGetCell(row, col);
		return (((cell | (cell >> 4)) & 0x0Fu) == 0x0Fu);
	}
	return false;
}

static float radToWrappedDeg(float heading_rad) {
    float deg = heading_rad * (180.0f / (float)M_PI);
    while (deg > 180.0f)  { deg -= 360.0f; }
    while (deg < -180.0f) { deg += 360.0f; }
    return deg;
}

static bool applyTofReading(uint8_t r, uint8_t c, uint8_t world_dir,
                            int dist_mm, int wall_max_mm, int open_min_mm){
    if(r >= MAZE_CELL_N || c >= MAZE_CELL_N){
        return false;
    }
    if(world_dir == 0 || dist_mm <= 0){
        return false;
    }
    if(dist_mm <= wall_max_mm){
        return mazeSetSide(r, c, world_dir, false);
    }
    else if(dist_mm >= open_min_mm){
        return mazeSetSide(r, c, world_dir, true);
    }
    else{
        return false;
    }
}

static uint8_t dirTurnRight(uint8_t dir){
    if(dir != DIR_W){
        return (uint8_t)(dir << 1);
    }
    else {
        return DIR_N;
    }
}

static uint8_t dirTurnLeft(uint8_t dir){
    if(dir != DIR_N){
        return (uint8_t)(dir >> 1);
    }
    else {
        return DIR_W;
    }
}

uint8_t mazeHeadingToDir(float heading_rad){
    float deg = radToWrappedDeg(heading_rad);
    uint8_t direction;
    if (deg >= -45.0f && deg <= 45.0f){
        direction = DIR_N; 
    }
    else if(deg >= 45.0f && deg <= 135.0f){
         direction = DIR_W; 
    }
    else if(deg <= -45.0f && deg >=-135.0f){
        direction = DIR_E;
    }
    else{
        direction = DIR_S;
    }
    return direction;
}

bool mazeCheckCenter(float pose_x, float pose_y, float heading_rad,
                     uint8_t *out_row, uint8_t *out_col, uint8_t *out_dir) {
    long r = lroundf(pose_x / MAZE_CELL_SIZE);
    long c = lroundf(-pose_y / MAZE_CELL_SIZE);
    if ((r < 0) || (r >= (long)MAZE_CELL_N) || (c < 0) || (c >= (long)MAZE_CELL_N)) {
        return false;
    }

    float err_x = fabsf(pose_x - (float)r * MAZE_CELL_SIZE);
    float err_y = fabsf((-pose_y) - (float)c * MAZE_CELL_SIZE);
    if ((err_x > 0.03f) || (err_y > 0.03f)) {
        return false;
    }

    float deg        = radToWrappedDeg(heading_rad);
    float nearest_90 = roundf(deg / 90.0f) * 90.0f;
    float err_deg    = fabsf(deg - nearest_90);
    if (err_deg > 15.0f) {
        return false;
    }

    if (out_row != NULL) { *out_row = (uint8_t)r; }
    if (out_col != NULL) { *out_col = (uint8_t)c; }
    if (out_dir != NULL) { *out_dir = mazeHeadingToDir(heading_rad); }
    return true;
}

bool mazeUpdateFromTof(float pose_x, float pose_y, float heading_rad,
                       int tof_front_mm, int tof_left_mm, int tof_right_mm) {
    uint8_t r = 0u, c = 0u, heading_dir = 0u;
    bool changed = false;

    /* Pass 1: Front ToF sampled at cell center */
    if (mazeCheckCenter(pose_x, pose_y, heading_rad, &r, &c, &heading_dir)) {
        changed |= applyTofReading(r, c, heading_dir, tof_front_mm,
                                   MAZE_WALL_MAX_MM, MAZE_OPEN_MIN_MM);
    }

    /* Pass 2: +-34 deg diagonal Left/Right ToFs sampled at cell entry (0.10 m look-ahead).
     * Skip if a wall is directly in front of the nose (<= 100 mm) so we never see through
     * a front wall into the next cell beyond it. */
    if (tof_front_mm > MAZE_SIDE_FRONT_CLR_MM) {
        float look_x = pose_x + MAZE_SIDE_LOOKAHEAD_M * cosf(heading_rad);
        float look_y = pose_y + MAZE_SIDE_LOOKAHEAD_M * sinf(heading_rad);
        if (mazeCheckCenter(look_x, look_y, heading_rad, &r, &c, &heading_dir)) {
            changed |= applyTofReading(r, c, dirTurnLeft(heading_dir),  tof_left_mm,
                                       MAZE_SIDE_WALL_MAX_MM, MAZE_SIDE_OPEN_MIN_MM);
            changed |= applyTofReading(r, c, dirTurnRight(heading_dir), tof_right_mm,
                                       MAZE_SIDE_WALL_MAX_MM, MAZE_SIDE_OPEN_MIN_MM);
        }
    }

    return changed;
}

void mazePrint(void) {
    for (int r = (int)MAZE_CELL_N - 1; r >= 0; --r) {
        /* 1. North wall line for row r */
        for (int c = 0; c < (int)MAZE_CELL_N; ++c) {
            printf("+");
            if (mazeIsWall((uint8_t)r, (uint8_t)c, DIR_N)) {
                printf("---");
            } else if (mazeIsOpen((uint8_t)r, (uint8_t)c, DIR_N)) {
                printf("   ");
            } else {
                printf(" ? ");
            }
        }
        printf("+\r\n");

        /* 2. West edge (1 char) + cell interior (3 chars) for row r */
        for (int c = 0; c < (int)MAZE_CELL_N; ++c) {
            if (mazeIsWall((uint8_t)r, (uint8_t)c, DIR_W)) {
                printf("|");
            } else if (mazeIsOpen((uint8_t)r, (uint8_t)c, DIR_W)) {
                printf(" ");
            } else {
                printf("?");
            }

            if (mazeIsFullyScanned((uint8_t)r, (uint8_t)c)) {
                printf(" * ");
            } else {
                printf("   ");
            }
        }
        printf("|\r\n");
    }

    /* 3. Bottom (South) outer border of row 0 */
    for (int c = 0; c < (int)MAZE_CELL_N; ++c) {
        printf("+---");
    }
    printf("+\r\n");
}