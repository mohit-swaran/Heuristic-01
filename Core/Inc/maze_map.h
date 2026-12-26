/*
 * maze_map.h
 *
 *  Created on: Dec 21, 2026
 *      Author: mohit
 */

#ifndef MAZE_MAP_H_
#define MAZE_MAP_H_

#include <stdint.h>
#include <stdbool.h>

#define MAZE_CELL_N 	    8u
#define MAZE_CELL_SIZE 	    0.18f
#define MAZE_WALL_MAX_MM        125
#define MAZE_OPEN_MIN_MM        155
#define MAZE_SIDE_WALL_MAX_MM   120
#define MAZE_SIDE_OPEN_MIN_MM   155
#define MAZE_SIDE_FRONT_CLR_MM  100
#define MAZE_SIDE_LOOKAHEAD_M   0.10f
#define DIR_N               (1u<<0)
#define DIR_E               (1u<<1)
#define DIR_S               (1u<<2)
#define DIR_W               (1u<<3)
#define WALL_N              (1u<<4)
#define WALL_E              (1u<<5)
#define WALL_S              (1u<<6)
#define WALL_W              (1u<<7)



void mazeInit(void);
bool mazeSetSide(uint8_t row, uint8_t col, uint8_t dir, bool is_open);

//Helper Functions
uint8_t mazeGetCell(uint8_t row, uint8_t col);
bool mazeIsOpen(uint8_t row, uint8_t col, uint8_t dir);
bool mazeIsWall(uint8_t row, uint8_t col, uint8_t dir);
bool mazeIsKnown(uint8_t row, uint8_t col, uint8_t dir);
bool mazeIsFullyScanned(uint8_t row, uint8_t col);

uint8_t mazeHeadingToDir(float heading_rad);
bool mazeCheckCenter(float pose_x, float pose_y, float heading_rad,
                     uint8_t *out_row, uint8_t *out_col, uint8_t *out_dir);
bool mazeUpdateFromTof(float pose_x, float pose_y, float heading_rad,
                       int tof_front_mm, int tof_left_mm, int tof_right_mm);
void mazePrint(void);
                            
#endif /* MAZE_MAP_H_ */
