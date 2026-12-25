/*
 * maze_map.c
 *
 *  Created on: Dec 21, 2026
 *      Author: mohit
 */

#include "maze_map.h"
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
