/*
 * stage4.h
 *
 *  Created on: Sep 28, 2025
 *      Author: GitHub Copilot
 */

#ifndef STAGE4_H_
#define STAGE4_H_

#include <cmath>

// External variables from chassis.h
extern float map_x, map_y, theta;
extern float cmd_v_x, cmd_v_y, cmd_v_w;

// External variable from script.cpp
extern bool side;

// Stage 4 specific variables
extern int stage_4_stage;

// Movement control variables
extern float goal_x, goal_y, goal_theta;
extern float pos_threshold;
extern const float theta_threshold;
extern const float theta_threshold_circular;
extern float remain_x, remain_y, remain_theta, remain_theta_cir;
extern float min_remain_distance, min_remain_x, min_remain_y, min_remain_theta;

// Stage 4 main function
void stage_4();

// Movement functions used by stage 4
void mission4_pre_adjust(float T, bool side);
void circular_move(bool side, int step, float T);
void integral_move_w_decel(bool side, float T);
void integral_move_w_const_v(bool side, float T);
void rotate_custom(float deg);
void integral_move_custom(float x, float y, float w);
void integral_move_w_accel(float T, float x_, float y_);

// Helper functions
bool arrive_destination();
bool arrive_destination_circular();
float dist_points(float x1, float y1, float x2, float y2);
float linear_velo_magnitude(float vx, float vy);

#endif /* STAGE4_H_ */
