#ifndef ODOM_H
#define ODOM_H

#include "vex.h"
#include <vector>
#include "iostream"

//Structure Declarators
struct UserWayPointInput {
  double x;
  double y;
};

struct PathWithSpacing {
  double newX;
  double newY;
};

struct SmoothedPathPoints {
  double SmoothX;
  double SmoothY;
};

//Function Declarators
extern std::vector<UserWayPointInput> InputPoints; //Global variable for waypoints
std::vector<PathWithSpacing>  PathPadding(std::vector<UserWayPointInput>); //Padding function
std::vector<SmoothedPathPoints> PathSmoothing(std::vector<PathWithSpacing>);
std::vector<double> PurePursuit(std::vector<SmoothedPathPoints>);
int OdomLoop();

//Variable Declarators
extern double robotX;
extern double robotY;
extern double degRobot;
extern bool OdomLoopToggle;

#endif ODOM_H