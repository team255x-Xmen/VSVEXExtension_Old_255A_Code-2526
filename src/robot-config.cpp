#include "robot-config.h"
using namespace vex;

//Dead Ports:
//6
//10
//17
//18
//19
//20


// Global device definitions
brain Brain;
controller Controller1(primary);

motor leftMotorA(PORT1, ratio6_1, true);
motor leftMotorB(PORT2, ratio6_1, false);
motor leftMotorC(PORT3, ratio6_1, true);
motor_group Ldrivetrain(leftMotorA, leftMotorB, leftMotorC);

motor rightMotorA(PORT4, ratio6_1, false);
motor rightMotorB(PORT5, ratio6_1, true);
motor rightMotorC(PORT7, ratio6_1, false);
motor_group Rdrivetrain(rightMotorA, rightMotorB, rightMotorC);

drivetrain Drivetrain(Ldrivetrain, Rdrivetrain, 319.19, 295, 40, mm, 1);

rotation StrafeRotationSensor(PORT8, true);

inertial inertiaSensor1(PORT9);

motor intakeMotor(PORT11, ratio6_1, true);
motor intakeTopMotor(PORT12, ratio18_1, false);
motor outtakeMotor(PORT13, ratio18_1, false);

digital_out matchLoadPistons(Brain.ThreeWirePort.A);

void vexcodeInit() {
  // Add initialization code here if needed
}