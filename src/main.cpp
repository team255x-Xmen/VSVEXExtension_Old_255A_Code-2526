/*----------------------------------------------------------------------------*/
/*                                                                            */
/*    Module:       main.cpp                                                  */
/*    Author:       Ethan                                                     */
/*    Created:      9/25/2025, 4:00:21 PM                                     */
/*    Description:  VEX Competition Code                                      */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"

#include "robot-config.h"

#include "auton-select.h"

#include "math.h"

#include "pure-pursuit.h"

#include "PID.h"

#include <vector>

#include "iostream"

using namespace vex;

// A global instance of competition
competition Competition;

// define your global instances of motors and other devices here

/*---------------------------------------------------------------------------*/
/*                          Pre-Autonomous Functions                         */
/*                                                                           */
/*  You may want to perform some actions before the competition starts.      */
/*  Do them in the following function.  You must return from this function   */
/*  or the autonomous and usercontrol tasks will not be started.  This       */
/*  function is only called once after the V5 has been powered on and        */
/*  not every time that the robot is disabled.                               */
/*---------------------------------------------------------------------------*/

bool inertCal;
int autonSelected = 0;

void pre_auton(void) {

  matchLoadPistons.set(false);

  // All activities that occur before the competition starts
  // Example: clearing encoders, setting servo positions, ...
}


/*---------------------------------------------------------------------------*/
/*                                                                           */
/*                              Autonomous Task                              */
/*                                                                           */
/*  This task is used to control your robot during the autonomous phase of   */
/*  a VEX Competition.                                                       */
/*                                                                           */
/*  You must modify the code to add your own robot specific commands here.   */
/*---------------------------------------------------------------------------*/

void autonomous(void) {
  // ..........................................................................
  // Insert autonomous user code here.
  // ..........................................................................

  //std::cout<<"autonomous runs"<<std::endl;

  enablePIDController = true;
  /*inertiaSensor1.calibrate();
  while (inertiaSensor1.isCalibrating()) {
    Controller1.Screen.clearLine(3);
    Controller1.Screen.print("Calibrating");
    task::sleep(20);
  }

  wait(1, sec);

  Controller1.Screen.clearLine(3);
  Controller1.Screen.print("Done calibrating");*/

  //autonSelected = 2; //Use this to make Autons
  //So you skip the selection and go straight to auton

  if (autonSelected == 1) { //Auton 1
  //Before running function add at least two points

  //Copy the function name to let it know to run.
  /*InputPoints.push_back({0, 0}); //Put at least three points (For Safety)
  InputPoints.push_back({15, 25});
  InputPoints.push_back({34, 31});

  auto paddedPath = PathPadding(InputPoints);

  auto pathSmoothed = PathSmoothing(paddedPath);

  robotX = 0; //Define the robot's starting X
  robotY = 0; //Define the robot's starting Y
  degRobot = 0; //Define the robot's starting angle
  OdomLoopToggle = true; //Get the loop ready to go
  //task startLoop(OdomLoop); //Start the loop*/

  //Since points are already made, start Pure Pursuit
  //Always run Pure Pursuit afer smoothing

  //PurePursuit(pathSmoothed);
  //At end of Pure Pursuit Odom is turned off

  target = 1600;
  resetDriveSensors = true;
  maxDriveTime = 1300;
  autonPID();

  turnTarget = -40;
  resetDriveSensors = true;
  maxTurnTime = 600;
  autonPID();

  intakeMotor.spin(forward, 100, pct);

  wait(0.2, sec);

  target = 500;
  resetDriveSensors = true;
  maxDriveTime = 600;
  autonPID();

  turnTarget = -120;
  resetDriveSensors = true;
  maxTurnTime = 1150;
  autonPID();

  target = 1610;
  resetDriveSensors = true;
  maxDriveTime = 1900;
  autonPID();

  turnTarget = -181;
  resetDriveSensors = true;
  maxTurnTime = 900;
  autonPID();

  Ldrivetrain.spin(reverse, 50, pct);
  Rdrivetrain.spin(reverse, 50, pct);

  wait(0.8, sec);

  Ldrivetrain.stop(hold);
  Rdrivetrain.stop(hold);

  intakeMotor.spin(reverse, 100, pct);
  
  wait(0.3, sec);

  intakeMotor.spin(forward, 100, pct);
  intakeTopMotor.spin(reverse, 100, pct);

  wait(2, sec);

  intakeMotor.spin(reverse, 100, pct);
  
  wait(0.3, sec);

  intakeMotor.spin(forward, 100, pct);
  intakeTopMotor.spin(reverse, 100, pct);

  wait(3, sec);

  intakeMotor.stop(coast);
  intakeTopMotor.stop(coast);

  } else if (autonSelected == 2) { //Auton 2

  target = 1600;
  resetDriveSensors = true;
  maxDriveTime = 1300;
  autonPID();

  turnTarget = 40;
  resetDriveSensors = true;
  maxTurnTime = 600;
  autonPID();

  intakeMotor.spin(forward, 100, pct);

  wait(0.3, sec);

  target = 500;
  resetDriveSensors = true;
  maxDriveTime = 600;
  autonPID();

  turnTarget = 120;
  resetDriveSensors = true;
  maxTurnTime = 1150;
  autonPID();

  target = 1610;
  resetDriveSensors = true;
  maxDriveTime = 1900;
  autonPID();

  turnTarget = 181;
  resetDriveSensors = true;
  maxTurnTime = 900;
  autonPID();

  Ldrivetrain.spin(reverse, 50, pct);
  Rdrivetrain.spin(reverse, 50, pct);

  wait(0.8, sec);

  Ldrivetrain.stop(hold);
  Rdrivetrain.stop(hold);

  intakeMotor.spin(reverse, 100, pct);
  intakeTopMotor.spin(forward, 100, pct);
  
  wait(0.2, sec);

  intakeMotor.spin(forward, 100, pct);
  intakeTopMotor.spin(reverse, 100, pct);

  wait(2, sec);

  intakeMotor.spin(reverse, 100, pct);
  intakeTopMotor.spin(forward, 100, pct);
  
  wait(0.3, sec);

  intakeMotor.spin(forward, 100, pct);
  intakeTopMotor.spin(reverse, 100, pct);

  wait(3, sec);

  intakeMotor.stop(coast);
  intakeTopMotor.stop(coast);

  } else if (autonSelected == 3) { //Auton 3

  } else if (autonSelected == 4) { //Auton 4

  } else if (autonSelected == 5) { //Skills Auton

  }

}

/*---------------------------------------------------------------------------*/
/*                                                                           */
/*                              User Control Task                            */
/*                                                                           */
/*  This task is used to control your robot during the user control phase of */
/*  a VEX Competition.                                                       */
/*                                                                           */
/*  You must modify the code to add your own robot specific commands here.   */
/*---------------------------------------------------------------------------*/

bool controllerDriveStyle = false;

void usercontrol(void) {
  // User control code here, inside the loop
  Ldrivetrain.setMaxTorque(100, pct);
  Rdrivetrain.setMaxTorque(100, pct);
  enablePIDController = false;

  while (1) {
    // This is the main execution loop for the user control program.
    // Each time through the loop your program should update motor + servo
    // values based on feedback from the joysticks.

    // ........................................................................
    // Insert user code here. This is where you use the joystick values to
    // update your motors, etc.
    // ........................................................................

    double Axis1 = Controller1.Axis1.position();
    double Axis2 = Controller1.Axis2.position();
    double Axis3 = Controller1.Axis3.position();
    double Axis4 = Controller1.Axis4.position();

    if (Axis1 != 0||Axis2 != 0||Axis3 != 0||Axis4 != 0) {

      if (!controllerDriveStyle) { //Split Arcade
        Ldrivetrain.spin(forward, Axis3 + Axis1, pct);
        Rdrivetrain.spin(forward, Axis3 - Axis1, pct);
      } else if (controllerDriveStyle) { //Tank
        Ldrivetrain.spin(forward, Axis3, pct);
        Rdrivetrain.spin(forward, Axis2, pct);
      }
    } else {
      Ldrivetrain.stop(coast);
      Rdrivetrain.stop(coast);
    }

    if (Controller1.ButtonR2.pressing()) {
      intakeMotor.spin(reverse, 100, percent);
    } else if (Controller1.ButtonR1.pressing()) {
      intakeMotor.spin(forward, 100, percent);
    } else intakeMotor.stop(coast);

    if (Controller1.ButtonL2.pressing()) {
      intakeTopMotor.spin(forward, 100, percent);
    } else if (Controller1.ButtonL1.pressing()) {
      intakeTopMotor.spin(reverse, 100, percent);
    } else intakeTopMotor.stop(coast);

    /* if(clamp.value()){
      intakeTier2.spin(reverse, 12, volt);
    } else intakeTier2.stop(vex::brakeType::coast);
    */

    wait(20, msec); // Sleep the task for a short amount of time to
                    // prevent wasted resources.
  }
}

void calibrateInert(){
  waitUntil(inertCal); //Waits until this variable is true
  inertiaSensor1.calibrate();
  while(inertiaSensor1.isCalibrating()){
    Controller1.Screen.clearLine(3);
    Controller1.Screen.print("Calibrating...");
  }

  Controller1.Screen.clearLine(3);
  Controller1.Screen.print("Done");
  Controller1.rumble(".");
  wait(10, msec);
}

void DriveStyleSwitch() {

  controllerDriveStyle = !controllerDriveStyle;
  
  Controller1.rumble(".");

  //false is split
  //true is tank

  if (!controllerDriveStyle) {
    Controller1.Screen.clearLine(3);
    Controller1.Screen.print("Split Arcade");
  } else if (controllerDriveStyle) {
    Controller1.Screen.clearLine(3);
    Controller1.Screen.print("Tank Drive");
  }
}

void DescorePistonsToggle() {

  matchLoadPistons.set(!matchLoadPistons.value());

}

//
// Main will set up the competition functions and callbacks.
//
int main() {
  // Set up callbacks for autonomous and driver control periods.
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);

  Controller1.ButtonB.pressed(DriveStyleSwitch);

  Controller1.ButtonDown.pressed(DescorePistonsToggle);

  autonSelect(); //Runs the function as soon as the program starts
  calibrateInert(); //Runs this function

  // Run the pre-autonomous function.
  pre_auton();

  // Prevent main from exiting with an infinite loop.
  while (true) {
    wait(100, msec);
  }
}
