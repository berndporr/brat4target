#pragma once
#include <box2d/b2_math.h>
#include <cstdint>
#include <stdlib.h>
#include <unistd.h>

// Robot dimensions
constexpr float ROBOT_HALFWIDTH = 0.1275; //local x axis
constexpr float ROBOT_HALFLENGTH = 0.08;  //local y axis
constexpr float ROBOT_BOX_OFFSET_X = 0.105 - ROBOT_HALFWIDTH;
constexpr float ROBOT_BOX_OFFSET_Y = 0;
constexpr float ROBOT_BOX_OFFSET_ANGLE = 0;
constexpr float BETWEEN_WHEELS = .14;

// the sampling rate in box2d
constexpr float HZ = 10.0;

// max simulation time in sec
constexpr float MAX_SIM_TIME = 30;

// Resolution of the angle in box2d
constexpr float ANGLE_RESOLUTION = M_PI / (2 * HZ);

// worldbuilder
constexpr float D_POSE_MARGIN = 0.065;
constexpr float D_DIMENSIONS_MARGIN = 0.03;
constexpr float MIN_BODY_DIMENSION = 0.0005;
constexpr float HALF_WINDOW_WIDTH = 0.15;

// Convenience transform of no translation and rotation
static const b2Transform b2Transform_zero
    = b2Transform (b2Vec2_zero, b2Rot (0));

// Conveniece factor
constexpr float DEG_TO_RAD_K = 0.01745329252;

// default linear speed in m/s
constexpr float LINEAR_SPEED_DEFAULT = 0.08; // m/s

// maps the servo speed -1...+1 to actual speed on the ground
constexpr float REAL_SPEED_TO_CONT_SERVO_SPEED = 0.5 / 0.08;

// we have no gravity
static const b2Vec2 GRAVITY (0, 0);

// Flag for the robot in the user defined body data
constexpr uintptr_t ROBOT_FLAG = 0x1;

// Targeting task
constexpr float NEARBY_MAX_OBSTACLE_DETECTION_ANGLE = M_PI / 2;
static const float NEARBY_OBSTACLE_DETECTION_RADIUS
    = std::max (ROBOT_HALFLENGTH, ROBOT_HALFWIDTH) * 2.1;
constexpr float TARGET_STEERING_GAIN = 1.5;
static const float TARGET_ARRIVED_DISTANCE = NEARBY_OBSTACLE_DETECTION_RADIUS * 1.1; // m
constexpr float TARGET_ARRIVED_MAX_ANGLE = 0.1;

// Avoidance task
constexpr int MIN_LIDAR_AVOID_SAMPLES = 10;
constexpr float RELATIVE_AVOID_STEERING_GAIN = 0.8;
static const float NEARBY_OBSTACLE_AVOIDANCE_RADIUS = NEARBY_OBSTACLE_DETECTION_RADIUS * 1.5;

// TD Targeting task
constexpr float TDTARGET_STEERING_GAIN = 0.5;
constexpr float TDTARGET_ARRIVED_MAX_ANGLE = 0.1;