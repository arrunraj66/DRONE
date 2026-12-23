// user_api.h: the plain meeting point between the flight code and the code you type on the page (piece 64a).
// Your file includes this header, fills in the output, and exports the functions named below with extern "C".
// Plain arrays of doubles only, so your file never needs the rest of the project.
// Axes: body x forward, y right, z down. Roll right side down +, pitch nose up +, yaw nose right +.
#pragma once

struct UserRateIn  { double target[3]; double gyro[3]; double dt; };   // rad/s: the turning speed wanted, the turning speed measured; dt = seconds since the last call
struct UserRateOut { double push[3]; };                                // roll, pitch, yaw push for the mixer
struct UserAngleIn  { double error[3]; double dt; };                   // radians: the turn still needed about x, y, z (the short way round)
struct UserAngleOut { double rate[3]; };                               // rad/s: the turning speed to ask the rate loop for
struct UserAttIn  { double gyro[3]; double accel[3]; double heading; double heading_valid; double fix[3]; double dt; };
                          // gyro rad/s and accel m/s^2, body axes. heading = the compass heading in rad (yaw), valid only if heading_valid is 1.
                          // fix = the small turn (world axes north, east, down, in rad) that the GPS speed check asks for this step; all zero without GPS.
                          // (An accelerometer on a multicopter feels only the thrust, so it cannot see a lean in flight: the GPS check is what can.)
struct UserAttOut { double q[4]; };                                    // the attitude as a quaternion w, x, y, z, turning body axes into world axes (north, east, down)

// The functions a file may export. Each one is optional: a missing one means the built-in code keeps running.
//   extern "C" void rate_reset();    extern "C" void rate_update(const UserRateIn* in, UserRateOut* out);
//   extern "C" void angle_reset();   extern "C" void angle_update(const UserAngleIn* in, UserAngleOut* out);
//   extern "C" void att_reset();     extern "C" void att_update(const UserAttIn* in, UserAttOut* out);      // the attitude filter (piece 64f)
//   extern "C" int  att_debug(double* out, int max);   // optional: write up to max numbers you want to watch (for example the filter's uncertainty), return how many
using UserResetFn       = void (*)();
using UserRateUpdateFn  = void (*)(const UserRateIn*, UserRateOut*);
using UserAngleUpdateFn = void (*)(const UserAngleIn*, UserAngleOut*);
using UserAttUpdateFn   = void (*)(const UserAttIn*, UserAttOut*);
using UserDebugFn       = int (*)(double*, int);
