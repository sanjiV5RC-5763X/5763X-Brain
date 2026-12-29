#pragma once
#include <cassert>
namespace pros::c {
enum { E_DEVICE_NONE=0, E_DEVICE_MOTOR=2, E_DEVICE_IMU=6, E_DEVICE_DISTANCE=7 };
inline int types[22]{};
inline int get_plugged_type(int port){assert(port>=1&&port<=21);return types[port];}
}
