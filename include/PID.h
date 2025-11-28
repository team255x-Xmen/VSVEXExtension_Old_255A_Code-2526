#ifndef PID_H
#define PID_H

#include "vex.h"
#include <vector>

struct PIDTestOutput {
  double bestkP;
  double bestkI;
  double bestkD;
  double bestScore;
};

//Variable Declaration
extern bool resetDriveSensors;
extern bool enablePIDController;
extern float target;
extern float turnTarget;
extern int maxDriveTime;
extern int maxTurnTime;
extern bool finalRun;

//Function Declaration
int autonPID();
//std::vector<PIDTestOutput> TestPID();

#endif PID_H