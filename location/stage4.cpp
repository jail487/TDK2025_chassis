/*
 * stage4.cpp
 *
 *  Created on: Sep 28, 2025
 *      Author: GitHub Copilot
 */

#include "stage4.h"
#include "stm32h7xx_hal.h"
#include "stdlib.h"
#include "cmath"
#include <math.h>

#define pi 3.14159265358979323846

// Stage 4 specific variables
int stage_4_stage = 0;

// Movement control variables
float goal_x = 0, goal_y = 0, goal_theta = 0;       // target pose
float pos_threshold = 0.1f;                         // positional tolerance
const float theta_threshold = 0.05f;                // angular tolerance
const float theta_threshold_circular = 0.0005f;     // tighter angle for circular move
float remain_x = 0.0, remain_y = 0.0, remain_theta;
float remain_theta_cir = 0.0;
float min_remain_distance = 1000.0;
float min_remain_x = 0.0, min_remain_y = 0.0, min_remain_theta = 0.0;

// Helper functions
float dist_points(float x1, float y1, float x2, float y2) {
    return sqrt((x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1));
}

float linear_velo_magnitude(float vx, float vy) {
    return sqrt(vx * vx + vy * vy);
}

bool arrive_destination(){
    // Linear remaining (absolute components)
    remain_x = fabs(goal_x - map_x);
    remain_y = fabs(goal_y - map_y);

    // Angular remaining (wrap to [-pi, pi])
    float dtheta = goal_theta - theta;
    while (dtheta > pi)  dtheta -= 2 * pi;
    while (dtheta < -pi) dtheta += 2 * pi;
    remain_theta = fabs(dtheta);

    // Track minimum distance (for diagnostics)
    float current_remain_distance = sqrtf(remain_x * remain_x + remain_y * remain_y);
    if (current_remain_distance < min_remain_distance) {
        min_remain_distance = current_remain_distance;
        min_remain_x = remain_x;
        min_remain_y = remain_y;
        min_remain_theta = remain_theta;
    }

    if (remain_x < pos_threshold && remain_y < pos_threshold && remain_theta < theta_threshold) {
        return true;
    }
    return false;
}

bool arrive_destination_circular(){
    // Calculate the shortest angular difference (accounting for circular nature of angles)
    float dtheta = goal_theta - theta;
    while (dtheta > pi) dtheta -= 2 * pi;
    while (dtheta < -pi) dtheta += 2 * pi;
    remain_theta_cir = fabs(dtheta);
    
    if ( remain_theta_cir < theta_threshold_circular) {
        return true;
    }
    return false;
}

void integral_move_w_const_v( bool side, float T ) {
    // this could need v_y adjustment
    const float const_v = 2.0 * pi * 50.0 / T;
    float direction = 0.0;
    float vy_adj = 0.8;
    float vw_adj = 0.01;
    
    if ( side == 0 ) {
        // left
        goal_x = -160; goal_y = -70; goal_theta = pi / 2;
        direction = -1;
    }
    else {
        goal_x = 160; goal_y = -70; goal_theta = pi * 3 / 2;
        direction = 1;
    }
    
    while ( arrive_destination() == false ) {
        float v_y = 0;
        if ( fabs(goal_x - map_x) > pos_threshold ) {
            if ( side == 0 ) {
                if ( goal_x - map_x > 0 ) v_y =  -1 * vy_adj;
                else v_y = vy_adj;
            }
            else {
                if ( goal_x - map_x > 0 ) v_y =  vy_adj;
                else v_y = -1 * vy_adj;
            }
        }
        float v_w = 0;
        // Calculate the shortest angular difference (accounting for circular nature of angles)
        float dtheta_check = goal_theta - theta;
        while (dtheta_check > pi) dtheta_check -= 2 * pi;
        while (dtheta_check < -pi) dtheta_check += 2 * pi;
        if ( fabs(dtheta_check) > theta_threshold ) {
            if ( dtheta_check > 0 ) v_w = vw_adj;
            else v_w = -1.0 * vw_adj;
        }
        
        cmd_v_x = direction * const_v;
        cmd_v_y = v_y;
        cmd_v_w = v_w;
    }
}

void integral_move_custom(float x, float y, float w) {
    // Set goal position
    goal_x = x; 
    goal_y = y; 
    goal_theta = w;
    map_x = 0; map_y = 0; theta = 0;
    // Store the origin position at the start of this movement
    float origin_x = map_x;
    float origin_y = map_y;
    
    // Parameters for acceleration/deceleration
    const float linear_max_speed = 40.0; // cm/s
    const float linear_min_speed = 15.0; // cm/s  
    const float linear_acceler = 0.0004; // cm/s²
    const float linear_deceler = 0.0004; // cm/s²
    const float linear_acceler_real = linear_acceler;
    const float linear_deceler_real = linear_deceler;
    
    // Calculate acceleration and deceleration distances
    float linear_accel_dist = (linear_max_speed * linear_max_speed - linear_min_speed * linear_min_speed) / (2 * linear_acceler) * 1.2;
    float linear_decel_dist = (linear_max_speed * linear_max_speed - linear_min_speed * linear_min_speed) / (2 * linear_deceler) * 1.2;
    
    while (arrive_destination() == false) {
        
        // Calculate distances
        float total_dist = dist_points(goal_x, goal_y, origin_x, origin_y);
        float travel_dist = dist_points(map_x, map_y, origin_x, origin_y);
        float remain_dist = dist_points(goal_x, goal_y, map_x, map_y);
        float current_velo_magnitude = linear_velo_magnitude(cmd_v_x, cmd_v_y);
        
        // Acceleration and deceleration logic
        float velo_magnitude;
        if (total_dist - travel_dist < linear_decel_dist) {
            // Deceleration phase
            if (current_velo_magnitude - linear_deceler_real > linear_min_speed) {
                velo_magnitude = current_velo_magnitude - linear_deceler_real;
            } else {
                velo_magnitude = linear_min_speed;
            }
        } else {
            // Acceleration phase
            if (travel_dist < linear_accel_dist) {
                velo_magnitude = current_velo_magnitude + linear_acceler_real;
                if (velo_magnitude > linear_max_speed) {
                    velo_magnitude = linear_max_speed;
                }
            } else {
                velo_magnitude = linear_max_speed;
            }
        }
        
        // Transform velocity to robot frame
        float direction_x = 0, direction_y = 0;
        if (remain_dist > 0) {
            float dx = goal_x - map_x;
            float dy = goal_y - map_y;
            float th = -1 * theta; // Robot's orientation
            float trans_x = cos(th) * dx - sin(th) * dy;
            float trans_y = sin(th) * dx + cos(th) * dy;
            direction_x = trans_x / remain_dist;
            direction_y = trans_y / remain_dist;
        }
        
        // Set velocity commands
        cmd_v_x = velo_magnitude * direction_x;
        cmd_v_y = velo_magnitude * direction_y;
        cmd_v_w = 0;
    }
    
    // Stop the robot when destination is reached
    cmd_v_x = 0;
    cmd_v_y = 0;
    cmd_v_w = 0;
    map_x = 0; map_y = 0; theta = 0;
}

void rotate_custom(float deg) {
    // deg in degree, not radian
    // Convert degrees to radians
    float target_theta = deg * pi / 180.0;
    
    map_x = 0; map_y = 0; theta = 0;
    // Set goal orientation (keep current position, only change orientation)
    goal_x = map_x;
    goal_y = map_y;
    goal_theta = target_theta;
    
    // Constant angular velocity parameters
    const float angular_velocity = 0.35; // rad/s, similar to ROS2 code
    const float angular_error = 0.004; // Angular error threshold
    
    while ( 1 ) {

        // Calculate the shortest angular difference
        float dtheta = goal_theta - theta;
        while (dtheta > pi) dtheta -= 2 * pi;
        while (dtheta < -pi) dtheta += 2 * pi;
        
        // Check if we've reached the goal orientation
        if (fabs(dtheta) < angular_error) {
            break;
        }
        
        // Determine rotation direction
        float angular_direction = (dtheta > 0) ? 1.0 : -1.0;
        
        // Set velocity commands (no linear motion, only rotation)
        cmd_v_x = 0;
        cmd_v_y = 0;
        cmd_v_w = angular_velocity * angular_direction;
    }
    
    // Stop rotation when done
    cmd_v_x = 0;
    cmd_v_y = 0;
    cmd_v_w = 0;
    map_x = 0; map_y = 0; theta = 0;
}

void integral_move_w_decel( bool side, float T ) {
    float direction = 0.0;
    float decel_rate = 0.00008;
    float vy_adj = 1;
    float vw_adj = 0.002;

    if ( side == 0 ) {
        // left
        direction = -1.0;
        goal_x = -60; goal_y = 175; goal_theta = - pi / 2;
    }
    else {
        direction = 1.0;
        goal_x = 60; goal_y = 175; goal_theta = pi / 2;
    }

    float v_x = 2*pi*60/T, v_final = 2*pi*50/T;
    while ( arrive_destination() == false ) {
        float v_y = 0;
        if ( fabs(goal_x - map_x) > pos_threshold ) {
            if ( side == 0 ) {
                if ( goal_x - map_x > 0 ) v_y =  vy_adj;
                else v_y = -1 * vy_adj;
            }
            else {
                if ( goal_x - map_x > 0 ) v_y = -1 * vy_adj;
                else v_y = vy_adj;
            }
        }
        float v_w = 0;
        // Calculate the shortest angular difference (accounting for circular nature of angles)
        float dtheta_check = goal_theta - theta;
        while (dtheta_check > pi) dtheta_check -= 2 * pi;
        while (dtheta_check < -pi) dtheta_check += 2 * pi;
        if ( fabs(dtheta_check) > theta_threshold ) {
            if ( dtheta_check > 0 ) v_w = vw_adj;
            else v_w = -1.0 * vw_adj;
        }
        cmd_v_x = v_x * direction;
        cmd_v_y = v_y;
        cmd_v_w = v_w;
        if ( v_x > v_final ) {
            v_x -= decel_rate;
        }
    }
}

void integral_move_w_accel( float T, float x_, float y_ ) {
    float decel_rate = 0.0004;

    map_x = 0; map_y = 0; theta = 0;
    goal_x = x_; goal_y = y_;

    float v_x = 3, v_final = 2*pi*50/T;
    float large_tolerance = 5.0; // Use larger tolerance to avoid direction jumping
    
    while ( fabs(goal_x - map_x) > large_tolerance || fabs(goal_y - map_y) > large_tolerance ) {
        // Calculate direction based on goal_x difference
        float dx = goal_x - map_x;
        float direction = (dx > 0) ? 1.0 : -1.0;
        
        cmd_v_x = v_x * direction;
        cmd_v_y = 0;
        cmd_v_w = 0;
        if ( v_x < v_final ) {
            v_x += decel_rate;
        }
    }
}

void circular_move( bool side, int step, float T ) {
    // direction == 1 if ccw, else -1
    float omega = 2.0 * pi / T;
    float radius = 1000.0;
    int dire_v_ = 0;
    int dire_w_ = 0;

    if ( side == 0 ) {
        // left 
        dire_v_ = -1;
        if ( step == 1 ) {
            goal_x = -60; goal_y = 60; goal_theta = -pi / 2;
            radius = 60.0;
            dire_w_ = -1;
        }
        else if ( step == 2 ) {
            goal_x = -160; goal_y = 175; goal_theta = pi / 2;
            radius = 50.0;
            dire_w_ = 1;
        }
        else if ( step == 3 ) {
            goal_x = -260; goal_y = -70; goal_theta = -pi / 2;
            radius = 50.0;
            dire_w_ = -1;
        }
        else if ( step == 4 ) {
            goal_x = 0; goal_y = 0; goal_theta = 0;
            radius = 60.0;
            dire_w_ = 1;
        }
    }
    else {
        // right
        dire_v_ = 1;
        if ( step == 1 ) {
            goal_x = 60; goal_y = 60; goal_theta = pi / 2;
            radius = 60.0;
            dire_w_ = 1;
        }
        else if ( step == 2 ) {
            goal_x = 100; goal_y = 0; goal_theta = -1.0 * pi;
            radius = 57.0;
            dire_w_ = -1;
        }
        else if ( step == 3 ) {
            goal_x = 260; goal_y = -70; goal_theta = -1*pi;
            radius = 57.0;
            dire_w_ = 1;
        }
    }
    cmd_v_x = dire_v_ * radius * omega;
    cmd_v_y = 0;
    cmd_v_w = dire_w_ * omega;
    while (arrive_destination_circular() == false ) {
        // Continue moving
    }
    cmd_v_x = 0;
    cmd_v_w = 0;
}

void mission4_pre_adjust( float T, bool side ) {
    // has some slow direct movement
    // first y coordinate then x coordinate
    // the x coordinate should then connected to circular
    float v_max = 2*pi*60/T;
    float v_min = 3;
    float a_ = 0.0004;

    map_x = 0; map_y = 0; theta = 0;
    HAL_Delay(100);
    int dire_ = 0;
    if ( side == 0 ) {
        goal_x = -30; goal_y = 0; goal_theta = 0;
        dire_ = -1;
    }
    else {
        goal_x = 88.5; goal_y = 0; goal_theta = 0;
        dire_ = 1;
    }
    float v = v_min/2;
    while ( arrive_destination() == false ) {
        cmd_v_x = dire_ * v;
        cmd_v_y = 0;
        cmd_v_w = 0;
        if ( v < v_max ) {
            v += a_;
        }
    }
}

void stage_4() {

    float T = 15.0; // modify T to adjust speed
    side = 1;


    HAL_Delay(3000);
    mission4_pre_adjust( T, side );
    map_x = 0; map_y = 0; theta = 0;

    if ( side == 0 ) {

        circular_move(side, 1, T);
        stage_4_stage++;
        integral_move_w_decel(side, T);
        stage_4_stage++;
        circular_move(side, 2, T);
        stage_4_stage++;
        integral_move_w_const_v(side, T);
        stage_4_stage++;
        circular_move(side, 3, T);
        stage_4_stage++;
        cmd_v_y = 0; cmd_v_w = 0;
    }
    else {
        // right
        // first a circular
        circular_move(side, 1, T);
        cmd_v_x = 0; cmd_v_y = 0; cmd_v_w = 0;
        HAL_Delay(500);

        rotate_custom(-3);
        HAL_Delay(500);

        // linear move w decelerate (r 60 to r 50)
//        integral_move_w_decel(side, T);
        integral_move_custom(0, -5, 0);
        HAL_Delay(500);
//        integral_move_custom(120, -1, 0);
//
//
//        HAL_Delay(3000);

        integral_move_w_accel(T, 120, 0);
//        integral_move_custom(10, -10, 0);
//        HAL_Delay(3000);
        map_x = 0; map_y = 0; theta = 0;
        circular_move(side, 2, T);

        HAL_Delay(500);
        rotate_custom(-4);

        HAL_Delay(500);
//        integral_move_w_const_v(side, T);
        integral_move_w_accel(T, 255, 0);
        map_x = 0; map_y = 0; theta = 0;
        circular_move(side, 3, T);
        cmd_v_y = 0; cmd_v_w = 0;
    }
}
