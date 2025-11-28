#include "odom.h"
#include "robot-config.h"
using namespace vex;

//For any given vector (we'll add it soon)
//With input UserWayPointInput, we use spacing to find
//Every so often (dictated by spacing)
//Outputted to PathWithSpacing
//All that's needed is distance

//I will try two different functions
//One a vector, the other a void

std::vector<UserWayPointInput> InputPoints; //Global variable for waypoints

std::vector<PathWithSpacing> PathPadding(std::vector<UserWayPointInput> WayPoints) {

  float spacing = 0.5; //Spacing in inches

  std::cout<<"Path Generation Commencing..."<<std::endl;

  std::vector<PathWithSpacing> PaddedPath;

  for (int i = 0; i < WayPoints.size() - 1; ++i) {

    //Now we find distance to find points needed between
    //Current and Next point

    double x1 = WayPoints[i].x;
    double x2 = WayPoints[i+1].x;
    double y1 = WayPoints[i].y;
    double y2 = WayPoints[i+1].y;

    double deltax = x2-x1;
    double deltay = y2-y1;

    double Distance = sqrt((deltax*deltax) + (deltay*deltay));
    
    int NumberofWaypointsNeeded = static_cast<int>(Distance/spacing);

    //Now we find the positions of those new points

    for (int j = 0; j < NumberofWaypointsNeeded; ++j) {
      //We use j (our progression on the way)
      //To find where our point should be
      //The line between our initial two points is 1/1
      //Say we need five new points, the starting points is
      //0/5, ending point is 5/5. j helps us get that variable
      //And we use it in a new variable, t, to find this

      float t = float(j)/NumberofWaypointsNeeded;

      float NewX = WayPoints[i].x + deltax * t;
      float NewY = WayPoints[i].y + deltay * t;

      //We do deltax/y * t because the delta is the distance
      //To be covered, and that needs to be fractioned.

      PaddedPath.push_back({NewX, NewY});
      //We add it to our temporary vector
    }
  }

  PaddedPath.push_back({WayPoints.back().x, WayPoints.back().y});
  //Make sure to add the last point

  //Then officially add it to our big vector
  return PaddedPath;
}

std::vector<SmoothedPathPoints> PathSmoothing(std::vector<PathWithSpacing> SpacedPath) {

  std::vector<SmoothedPathPoints> SmoothedPath;
  std::vector<PathWithSpacing> OriginalPath = SpacedPath;

  for (const auto& points : SpacedPath) {
    SmoothedPath.push_back({points.newX, points.newY});
  } //This is the same as a for loop that pushes back all of SpacedPath, but shorter!

  std::cout<<"PathSmoothing starting now..."<<std::endl;

  int RunCount = 1000;

  float SmoothRatioWeight = 0.2;
  float OriginalRatioWeight = 0.1;

  for (int runs = 1; runs <= RunCount; runs++) {

    if (SpacedPath.size() < 3) return SmoothedPath;

    for (size_t i = 1; i < SmoothedPath.size() - 1; ++i) {

      double SmoothX = SmoothedPath[i+1].SmoothX + SmoothedPath[i-1].SmoothX - 2 * SmoothedPath[i].SmoothX;
      double SmoothY = SmoothedPath[i+1].SmoothY + SmoothedPath[i-1].SmoothY - 2 * SmoothedPath[i].SmoothY;

      double OriginalX = OriginalPath[i].newX;
      double OriginalY = OriginalPath[i].newY;

      double SmoothedX = (SmoothX * SmoothRatioWeight) + (OriginalX - SmoothedPath[i].SmoothX) * OriginalRatioWeight;
      double SmoothedY = (SmoothY * SmoothRatioWeight) + (OriginalY - SmoothedPath[i].SmoothY) * OriginalRatioWeight;

      SmoothedPath[i].SmoothX += SmoothedX;
      SmoothedPath[i].SmoothY += SmoothedY;

    }
  }

  std::cout<<"Path Smoothing Done"<<std::endl;

  return SmoothedPath;
}

double OdomAngleLimiter(double angle){ //Function to ensure the inertia sensor is always from 0-360
  while(!(angle >= 0 && angle < 360)){
    if(angle < 0) angle += 360;
    if(angle > 360) angle -= 360;
  }
  return angle;
}

bool OdomLoopToggle = false;
const double pi = 3.14159265358979; // use MATH_PI
const float wheelDiam = 3.5;
const float SWheelDiam = 2.75;
double robotX;
double robotY;
double prevX;
double prevY;
double prevL;
double prevR;
double prevS;
double degRobot;

int OdomLoop() {

  while (OdomLoopToggle) {

    //Right side pos
    double LDT1 = leftMotorA.position(degrees);
    double LDT2 = leftMotorB.position(degrees);
    double LDT3 = leftMotorC.position(degrees);

    //Left side pos
    double RDT1 = rightMotorA.position(degrees);
    double RDT2 = rightMotorB.position(degrees);
    double RDT3 = rightMotorC.position(degrees);

    //Average sides
    double leftDriveTrainPosition = (LDT1 + LDT2 + LDT3) / 3;
    double rightDriveTrainPosition = (RDT1 + RDT2 + RDT3) / 3;

    double LeftDTpos = leftDriveTrainPosition;
    double RightDTpos = rightDriveTrainPosition;
    double Strafepos = StrafeRotationSensor.position(degrees);

    double deltaL = LeftDTpos - prevL;
    double deltaR = RightDTpos - prevR;
    double deltaS = Strafepos - prevS;

    prevL = LeftDTpos;
    prevR = RightDTpos;
    prevS = Strafepos;

    double Ldistance = (pi*wheelDiam) * (deltaL/360);
    double Rdistance = (pi*wheelDiam) * (deltaR/360);
    double Sdistance = (pi*SWheelDiam) * (deltaS/360);

    double avgDistance = (Ldistance + Rdistance) / 2;

    degRobot = (OdomAngleLimiter(inertiaSensor1.heading())*pi)/180;

    robotX += avgDistance * cos(degRobot) - Sdistance * sin(degRobot);
    robotY += avgDistance * sin(degRobot) + Sdistance * cos(degRobot);

    task::sleep(20);

    prevX = robotX;
    prevY = robotY;

    Brain.Screen.print("robotX: %f", robotX);
    Brain.Screen.newLine();
    Brain.Screen.print("robotY: %f", robotY);
    Brain.Screen.newLine();
    Brain.Screen.print("robotDegrees: %f", inertiaSensor1.heading());
    Brain.Screen.setCursor(1,1);
    Brain.Screen.clearScreen();
  }
  
  return 1;
}
