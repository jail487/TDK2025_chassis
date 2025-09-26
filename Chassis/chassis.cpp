/*
 * chassis.cpp
 *
 *  Created on: Jan 18, 2025
 *      Author: 88698
 */
#include <stdint.h>
#include "chassis.h"
#include "DC_motor.h"
#include "stm32h7xx_hal.h" // Ensure this header is included for GPIO definitions
#include <math.h>



extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;
extern TIM_HandleTypeDef htim5;
extern TIM_HandleTypeDef htim8;
extern TIM_HandleTypeDef htim12;
extern TIM_HandleTypeDef htim15;
extern TIM_HandleTypeDef htim23;
extern TIM_HandleTypeDef htim24;


float chassis_width = 40.69;
float chassis_length = 29.55;
float wheel_diameter = 15.2;//cm
float span = 0.001;
float pi = 3.1415926;
float kp =4.8,ki =10;
float v_x = 0.f,v_y = 0.f,v_w = 0.f;//rps
float map_x = 0.f,map_y = 0.f,theta = 0.f;//global coordinate
float cmd_v_y = 0.0, cmd_v_x=0.0, cmd_v_w=0.0;//local speed
float world_v_y,world_v_x;//local speed

float cmd_w_max = 1.5;

DC_motor wheel_FL ={&htim1,GPIOG,GPIO_PIN_11,&htim5,TIM_CHANNEL_1,4,20,1};
DC_motor wheel_FR ={&htim2,GPIOG,GPIO_PIN_14,&htim5,TIM_CHANNEL_2,4,20,1};
DC_motor wheel_BL ={&htim8,GPIOG,GPIO_PIN_15,&htim5,TIM_CHANNEL_3,4.0,20,0};
DC_motor wheel_BR ={&htim4,GPIOD,GPIO_PIN_15,&htim5,TIM_CHANNEL_4,4,20,1};

namespace Chassis{
void setup(){
    // 初始化所有速度變數為零，防止殘留值
    v_x = 0.0f;
    v_y = 0.0f;
    v_w = 0.0f;
    cmd_v_x = 0.0f;
    cmd_v_y = 0.0f;
    cmd_v_w = 0.0f;
    world_v_x = 0.0f;
    world_v_y = 0.0f;

    wheel_FR.setup();
    wheel_FL.setup();
    wheel_BR.setup();
    wheel_BL.setup();

}


void mecan_IK_transform(float _v_x, float _v_y, float _v_w) {
    // Chassis geometry factor
    float L = chassis_length / 1.0f;
    float W = chassis_width / 1.0f;
    float a = L + W;

    // Calculate wheel speeds in cm/s
    float v1 = -_v_x + _v_y + _v_w * a / 2.0f; // Front Right
    float v2 =  _v_x + _v_y - _v_w * a / 2.0f; // Front Left
    float v3 =  _v_x + _v_y + _v_w * a / 2.0f; // Back Right
    float v4 = -_v_x + _v_y - _v_w * a / 2.0f; // Back Left

    // Convert linear speed (cm/s) to RPS
    float w1 = v1 / (M_PI * wheel_diameter); // cm/s → RPS
    float w2 = v2 / (M_PI * wheel_diameter); // cm/s → RPS
    float w3 = v3 / (M_PI * wheel_diameter); // cm/s → RPS
    float w4 = v4 / (M_PI * wheel_diameter); // cm/s → RPS

    wheel_FR.setspeed(w1);
    wheel_FL.setspeed(w2);
    wheel_BR.setspeed(w3);
    wheel_BL.setspeed(w4);
}

void mecan_FK_transform() {
    // 獲取各輪子的轉速 (RPS - 每秒轉數)
    float w1 = wheel_FR.get_speed(); // RPS
    float w2 = wheel_FL.get_speed(); // RPS
    float w3 = wheel_BR.get_speed(); // RPS
    float w4 = wheel_BL.get_speed(); // RPS

    // 從 RPS 轉換為線速度 (cm/s)
    // 線速度 = RPS × π × 輪子直徑
    float v1 = w1 * M_PI * wheel_diameter; // Front Right (cm/s)
    float v2 = w2 * M_PI * wheel_diameter; // Front Left (cm/s)
    float v3 = w3 * M_PI * wheel_diameter; // Back Right (cm/s)
    float v4 = w4 * M_PI * wheel_diameter; // Back Left (cm/s)

    // 麥克納姆輪逆運動學：從輪速計算底盤速度
    float L = chassis_length; // cm
    float W = chassis_width;  // cm
    float a = L + W; // cm (與正向運動學一致)

    // 修正的逆運動學公式（與正向運動學一致）
    // 根據正向運動學：
    // v1 = -v_x + v_y + v_w * a/2 (Front Right)
    // v2 =  v_x + v_y - v_w * a/2 (Front Left)
    // v3 =  v_x + v_y + v_w * a/2 (Back Right)
    // v4 = -v_x + v_y - v_w * a/2 (Back Left)

    v_x = (v2 + v3 - v1 - v4) / 4.0f;  // X方向線速度 (cm/s)
    v_y = (v1 + v2 + v3 + v4) / 4.0f;   // Y方向線速度 (cm/s)
    v_w = (v1 - v2 + v3 - v4) / (2.0f * a); // 角速度 (rad/s)
}


void localization() {
    // 永遠執行 encoder 定位計算 (用於 map_x, map_y, theta)
    // 方向角轉換用
    float cos_t = cos(theta);
    float sin_t = sin(theta);

    map_x += (v_x * cos_t - v_y * sin_t) * span;
    map_y += (v_x * sin_t + v_y * cos_t) * span;
    theta += v_w * span;

    if (theta > M_PI) {
        theta -= 2 * M_PI;
    } else if (theta < -M_PI) {
        theta += 2 * M_PI;
    }
}

void transfer_to_localspeed(){
	cmd_v_x = (world_v_x * cos(theta)) + (world_v_y * sin(theta));
	cmd_v_y = (-world_v_x * sin(theta)) + (world_v_y * cos(theta));
}

void setSpeed(float _v_x, float _v_y, float _v_w){
    cmd_v_x = _v_x;
    cmd_v_y = _v_y;
    cmd_v_w = _v_w;

    // 如果設定速度為零，同時清零實際速度（防止殘留）
    if (_v_x == 0.0f && _v_y == 0.0f && _v_w == 0.0f) {
        v_x = 0.0f;
        v_y = 0.0f;
        v_w = 0.0f;
    }
}

void updateSpeed(){
    mecan_IK_transform(cmd_v_x,cmd_v_y,cmd_v_w);
    wheel_FR.PI_run();
    wheel_FL.PI_run();
    wheel_BR.PI_run();
    wheel_BL.PI_run();
    wheel_FR.update_speed(1);
    wheel_FL.update_speed(-1);
    wheel_BR.update_speed(1);
    wheel_BL.update_speed(-1);
    mecan_FK_transform();
    localization();

}

}

//void chassis_task(){
////	if(x<300)cmd_v_x =0.2;
////	else if (y>=300)cmd_v_x = 0;
////	if(y<300)cmd_v_y =1;
////	else if (y>=300)cmd_v_y = 0;
////	if(theta<10*pi)cmd_v_w = pi/4;
////	else if(theta>=20*pi)cmd_v_w = 0;
//
//}



