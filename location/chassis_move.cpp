/*
 * location.cpp
 *
 *  Created on: Sep 2, 2024
 *      Author: mac
 *
         front
           90
           y
            ︿
           |
           |
           |
 180--------------->x 0
           |
           |
           |
          -90
 */
#include "chassis_move.h"
//#include "motor.h"
#include "pathsensor.h"
#include "chassis.h"
#include "stdlib.h"
#include "cmath"
#include <math.h>

#define pi 3.14159265359


// the following variables are extern in chassis_move.h and initialized here
float path_dis = 0; // Distance to follow the path
float path_motor_speed[2] = {0.0, 0.0};
bool achieve_flag = false;
int path_dir = 0; // Direction for path following, default is 0 (forward)





// the following variables are global variables used in this .cpp
float goal_x = 0, goal_y = 0, goal_theta = 0;
float last_x = 0, last_y = 0, last_theta = 0;

int move_mode_flag = 0; // 0: move to a point, 1: move straight, 2: follow path for a distance, 3: follow path
bool mission_flag = false;

float pos_threshold = 0.5; // Threshold for position accuracy, 0.1
const float theta_threshold = 0.04; // Threshold for orientation accuracy, 0.1

const float theta_threshold_circular = 0.0005;

const float kp_pos = 0.5;  // Proportional gain for position control
const float kp_theta = 20; // Proportional gain for orientation control

float max_speed = 0.5; // Maximum speed for the chassis

float travel_distance = 0; // Distance traveled since the last update

int dir = 0; // Direction for direct move, default is 0 (forward)

int line_type = 0;


int start_x,start_y,start_theta; // Starting position and orientation for path following


int move_dir;
int ach_check;

float remain_x = 0.0, remain_y = 0.0, remain_theta;
float remain_theta_cir = 0.0;
float min_remain_distance = 9999.0; // Global variable to track the smallest distance
float min_remain_x = 0.0, min_remain_y = 0.0, min_remain_theta = 0.0; // Global variables to record remain values at smallest distance


void set_move_mode(int mode){
    move_mode_flag = mode;
}

bool achieve(){
    achieve_flag = true;
    return achieve_flag;
}

bool ach(){
    ach_check++;
    return achieve_flag;
}


bool mission_complete(){
    mission_flag = true;
    return mission_flag;

}

bool arrive_destination(){
    // make sure avoid circular nature of angle
	remain_x = fabs(goal_x - map_x);
	remain_y = fabs(goal_y - map_y);
	
	// Calculate the shortest angular difference (accounting for circular nature of angles)
	float dtheta = goal_theta - theta;
	while (dtheta > pi) dtheta -= 2 * pi;
	while (dtheta < -pi) dtheta += 2 * pi;
	remain_theta = fabs(dtheta);
	
	// Calculate total remaining distance
	float current_remain_distance = sqrt(remain_x * remain_x + remain_y * remain_y);
	
	// Update minimum distance if current distance is smaller
	if (current_remain_distance < min_remain_distance ) {
		min_remain_distance = current_remain_distance;
		// Record the remain values at the smallest distance
		min_remain_x = remain_x;
		min_remain_y = remain_y;
		min_remain_theta = remain_theta;
	}
	
    if (fabs(goal_x - map_x) <  pos_threshold && fabs(goal_y - map_y) < pos_threshold) {
        if ( remain_theta < theta_threshold) {
            return true;
        }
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

void stop(){
    Chassis::setSpeed(0,0,0);
}

void move_mode(int mode) {
    switch (mode) {
        case 0: // stop
            stop();
            break;
        case 1: // move to a point without integral control
            integral_move();//
            break;
        case 2: // follow path for a distance
            path_moveDis(path_dis, path_dir);
            break;
        case 3: // direct move till find line
            directMove_findLine(move_dir,line_type);
            break;
        case 4: // move straight or rotate
            direct_move(dir);
            break;
        case 5:
            path_findLine(line_type,path_dir);
            break;
        case 6:

        	break;
    }
}

void integral_move(){
    if (arrive_destination()){
        move_mode_flag = 0;
        achieve_flag = true;
    }
    else{
        // Calculate the distance to the goal
        float dx = goal_x - map_x;
        float dy = goal_y - map_y;
        float distance = sqrt(dx * dx + dy * dy);

        // Calculate the angle to the goal
        float dtheta = goal_theta - theta;
        while (dtheta > M_PI) dtheta -= 2 * M_PI;
        while (dtheta < -M_PI) dtheta += 2 * M_PI;

        float required_theta = atan2(dy, dx); // Angle to the goal in radians
        while (required_theta > M_PI) required_theta -= 2 * M_PI;
        while (required_theta < -M_PI) required_theta += 2 * M_PI;
        // Calculate the speed based on position error
        float speed_x = kp_pos * dx;
        float speed_y = kp_pos * dy;
        float speed_w = kp_theta * dtheta;
        // Limit the speed to a maximum value
        float speed_norm = sqrt(speed_x * speed_x + speed_y * speed_y);
        if (speed_norm > max_speed) {
            speed_x = (speed_x / speed_norm) * max_speed;
            speed_y = (speed_y / speed_norm) * max_speed;
        }
        if (fabs(speed_w) > max_speed) {
            speed_w = (speed_w > 0 ? max_speed : -max_speed);
        }
        //transform the speed to the chassis frame
        float cos_theta = cos(theta);
        float sin_theta = sin(theta);
        float chassis_speed_x = cos_theta * speed_x - sin_theta * speed_y;
        float chassis_speed_y = sin_theta * speed_x + cos_theta * speed_y;
        // Update the chassis speed
        Chassis::setSpeed(chassis_speed_x, chassis_speed_y, speed_w);

    }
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
//        chassis_update_speed( direction * const_v, 0, 0);
    }
}

// Utility functions for acceleration logic
float dist_points(float x1, float y1, float x2, float y2) {
    return sqrt((x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1));
}

float linear_velo_magnitude(float vx, float vy) {
    return sqrt(vx * vx + vy * vy);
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
//        goal_x = 70; goal_y = 185; goal_theta = pi / 2;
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
//        chassis_update_speed( v_x * direction, v_y, 0 );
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
//    chassis_update_speed( direction * radius * omega, 0, direction * omega);
    cmd_v_x = dire_v_ * radius * omega;
    cmd_v_y = 0;
    cmd_v_w = dire_w_ * omega;
    while (arrive_destination_circular() == false ) {
//        chassis_update_speed(direction * radius * omega, 0, direction * omega);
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

    // v_min, a need check
//    map_x = 0; map_y = 0; theta = 0;
//    goal_x = 0; goal_y = -20; goal_theta = 0;
//    while ( arrive_destination() == false ) {
////        chassis_update_speed( 0, -v_min, 0 );
//    	cmd_v_x = 0;
//    	cmd_v_y = -v_min;
//    	cmd_v_w = 0;
//    }
//    cmd_v_y = 0;
//    HAL_Delay(100);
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
//    v = v_max;
    while ( arrive_destination() == false ) {
//        chassis_update_speed( dire_ * v, 0, 0);
    	cmd_v_x = dire_ * v;
    	cmd_v_y = 0;
    	cmd_v_w = 0;
        if ( v < v_max ) {
            v += a_;
        }
    }

}

void followPath(int path_dir) { // follow path for mecanum chassis
        weight(path_dir); // sets cmd_v_y, cmd_v_x, cmd_v_w
}

void path_moveDis(float path_distance,int _path_dir) {
    path_dir = _path_dir; // Set the direction for path following
    float dx = map_x - start_x;
    float dy = map_y - start_y;
    float travel_distance_ = sqrtf(dx * dx + dy * dy);
    if (travel_distance_ <= path_distance) {
        followPath(_path_dir); // Follow the path
        travel_distance_ += sqrtf(dx * dx + dy * dy); // Fixed incomplete statement
        return;
    }
    else {
        // Stop the chassis when the path distance is reached
        stop();
        achieve(); // Mark as achieved
    }
}

void direct_move(int direction) {
    switch (direction) {
        case 0: // Move forward
            cmd_v_x = 0;
            cmd_v_y = 0.2; // Set a constant speed
            cmd_v_w = 0;
            break;
        case 1: // Move backward
            cmd_v_x = 0;
            cmd_v_y = -0.2; // Set a constant speed
            cmd_v_w = 0;
            break;
        case 2: // Move right
            cmd_v_x = 0.2; // Set a constant speed
            cmd_v_y = 0;
            cmd_v_w = 0;
            break;
        case 3: // Move left
            cmd_v_x = -0.2; // Set a constant speed
            cmd_v_y = 0;
            cmd_v_w = 0;
            break;
        case 4: // Rotate counterclockwise
            cmd_v_x = 0;
            cmd_v_y = 0;
            cmd_v_w = 0.1; // Set a constant spin rate
            break;
        case 5: // Rotate clockwise
            cmd_v_x = 0;
            cmd_v_y = 0;
            cmd_v_w = -0.1; // Set a constant spin rate
            break;
        default:
            stop(); // Stop if the direction is invalid
    }
}
void directMove_findLine(int _dir, int _line_type) {
    if (!line_check(_line_type)) {
        direct_move(_dir); // Move in the specified direction
    } else {
        stop(); // Stop if the line is found
        achieve(); // Mark as achieved
    }
}

float distance = 0.f; // Distance to move in direct_move
float angle = 0.f; // Angle to rotate in direct_move
void direct_moveDistance(int direction) {
    //float velocity = 0.2; // Set a constant speed
    //float spin = 0.1;     // Set a constant spin rate
    float dx = map_x - start_x;
    float dy = map_y - start_y;
    float travel_distance_ = sqrtf(dx * dx + dy * dy);
    float dtheta = fabs(theta - start_theta);

    switch (direction) {
        case 0: // Move forward
            if (travel_distance_ <= distance) {
                direct_move(dir);
                return;
            } else {
                stop();
                achieve();
            }
            break;
        case 1: // Move backward
            if (travel_distance_ <= distance) {
                direct_move(dir);
                return;
            } else {
                stop();
                achieve();
            }
            break;
        case 2: // Move right
            if (travel_distance_ <= distance) {
                direct_move(dir);
                return;
            } else {
                stop();
                achieve();
            }
            break;
        case 3: // Move left
            if (travel_distance_ <= distance) {
                direct_move(dir);
                return;
            } else {
                stop();
                achieve();
            }
            break;
        case 4: // Rotate counterclockwise
            if (dtheta <= angle) {
                direct_move(dir);
            } else {
                stop();
                achieve();
            }
            break;
        case 5: // Rotate clockwise
            if (dtheta <= angle) {
                direct_move(dir);
                return;
            } else {
                stop();
                achieve();
            }
            break;
        default:
            stop();
    }
}

void path_findLine(int line_type,int _path_dir) {
    // Check the type of line to find
    if (!line_check(line_type)) {
        followPath(_path_dir);
        return;       // If the line is not found, continue following the path
    } else {
        //stop();
        achieve();
    }
}

void direct_move_find_line(int line_type, int direction) {

    if(!line_check(line_type)) {
        direct_move(direction); // Move in the specified direction
    } else {
        stop(); // Stop if the line is found
        achieve(); // Mark as achieved
    }
}

//use in main function
void integral_move_to (float x,float y,float w){
    goal_x = x;
    goal_y = y;
    goal_theta = w * pi / 180; // Convert to radians
    move_mode_flag = 1;
    achieve_flag = false;
    while (!ach()) {}
}

void setPath_distance(float path_distance,int _path_dir) {
    path_dis = path_distance;
    path_dir = _path_dir; // Set the direction for path following
    move_mode_flag = 2;
    achieve_flag = false;
    travel_distance = 0; // Reset travel distance for the new path
    start_x = map_x; // Store the starting position
    start_y = map_y; // Store the starting position
    while (!ach()) {}
}

void set_directMove_findLine(int _dir, int _line_type) {
    move_mode_flag = 3; // Set the mode to follow line
    achieve_flag = false; // Reset the achievement flag
    line_type = _line_type; // Set the line type
    dir = _dir; // Set the direction for direct move
    while (!ach()) {}
}


void set_directMove(int direction, float _distance, float _angle) {
    dir = direction;
    start_x = map_x; // Store the starting position
    start_y = map_y; // Store the starting position
    start_theta = theta; // Store the starting orientation
    distance = _distance; // Set the distance to move
    angle = _angle; // Set the angle to rotate
    move_mode_flag = 4; // Set the mode to direct move
    achieve_flag = false; // Reset the achievement flag
    while (!ach()) {}
}

void setPath_finding_line(int _line_type, int _path_dir) {
    move_mode_flag = 5; // Set the mode to finding line
    line_type = _line_type; // Set the line type
    path_dir = _path_dir; // Default direction for path following
    achieve_flag = false; // Reset the achievement flag
    while (!ach()) {}
}

void chassis_move(){
	move_mode(move_mode_flag);
}






