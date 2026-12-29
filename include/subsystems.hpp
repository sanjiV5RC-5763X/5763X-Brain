#pragma once

#include "EZ-Template/api.hpp"
#include "api.h"
#include "pros/motors.hpp"
#include "robot_ports.hpp"
#include "named_motor_group.hpp"

extern Drive chassis;

// Your motors, sensors, etc. should go here.  Below are examples

inline brain::MotorGroup lift("LIFT", {robot_ports::right, robot_ports::left,});
// Add future global groups the same way, for example
// inline brain::MotorGroup intake("INTAKE", {-3, 4});
// An ungrouped, connected motor is detected even without a declaration here.
inline pros::adi::DigitalOut claw(robot_ports::claw);
inline pros::Distance distance_sensor(robot_ports::distance);
inline pros::Motor toggle(robot_ports::toggle);
