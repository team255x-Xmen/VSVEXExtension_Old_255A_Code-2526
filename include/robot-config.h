#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

#include "vex.h"
using namespace vex;

// VEXcode devices (declarations only)
extern brain Brain;
extern controller Controller1;

extern motor leftMotorA;
extern motor leftMotorB;
extern motor leftMotorC;
extern motor_group Ldrivetrain;

extern motor rightMotorA;
extern motor rightMotorB;
extern motor rightMotorC;
extern motor_group Rdrivetrain;

extern drivetrain Drivetrain;

extern rotation StrafeRotationSensor;

extern inertial inertiaSensor1;

extern motor intakeMotor;
extern motor intakeTopMotor;
extern motor outtakeMotor;

extern digital_out matchLoadPistons;

/**
 * Used to initialize code/tasks/devices.
 * Should be called at the start of main().
 */
void vexcodeInit();

#endif ROBOT_CONFIG_H