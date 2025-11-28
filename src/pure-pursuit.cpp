#include "robot-config.h"
#include "pure-pursuit.h"

//Pure Pursuit
//Point Finder and Follower

const double pi = 3.14159265358979; // use MATH_PI

double PPAngleNormalize(double angle) { 
  while(!(angle >= -pi && angle < pi)) {
    if(angle < -pi) angle += 2 * pi;
    if(angle > pi) angle -= 2 * pi;
  }
  return angle;
}

double DistancePursuit;
double Distance;
bool PurePursuitEnable = true;
bool PurePursuitLoop = true;

std::vector<double> PurePursuit(std::vector<SmoothedPathPoints> path) {

  PurePursuitLoop = true; //Set up the loop once callback is made

  std::vector<SmoothedPathPoints> waypoints = path;

  int vectorProgress = 0;

  while (PurePursuitLoop) {

    float LookAheadDistance = 2.5;

    double LookAheadX;
    double LookAheadY;

    std::cout<<"Finding Lookahead Point..."<<std::endl;

    for (int i = vectorProgress; i < waypoints.size(); ++i) {

      double ErrorX = waypoints[i].SmoothX - robotX;
      double ErrorY = waypoints[i].SmoothY - robotY;

      Distance = sqrt((ErrorX * ErrorX) + (ErrorY * ErrorY));

      if (Distance >= LookAheadDistance) {

        LookAheadX = waypoints[i].SmoothX;
        LookAheadY = waypoints[i].SmoothY;
        DistancePursuit = Distance;
        vectorProgress = i;
        break; //End for loop once it's found

      } else if (i == waypoints.size() - 1) { //Fallback if we reach the end

        LookAheadX = waypoints[i].SmoothX;
        LookAheadY = waypoints[i].SmoothY;
        DistancePursuit = Distance;
        PurePursuitLoop = false; //End Pure Pursuit after this loop

      }

    }

    //Lookahead point has been found


    double DistanceError;

    //Modified PID Variables
    double DrivekP = 0;
    double DrivekI = 0;
    double DrivekD = 0;

    double TurnkP = 0;
    double TurnkI = 0;
    double TurnkD = 0;

    double DriveTotalError = 0;
    double TurnTotalError = 0;

    double DrivePrevError = 0;
    double TurnPrevError = 0;

    double DriveDeriv = 0;
    double TurnDeriv = 0;

    std::cout<<"Pure Pursuit Starting"<<std::endl;

    while (PurePursuitEnable) {
  
      double deltaX = LookAheadX - robotX;
      double deltaY = LookAheadY - robotY;

      DistanceError = sqrt((deltaX * deltaX) + (deltaY * deltaY));

      double Targetangle = atan2(deltaY, deltaX);

      double AngleErrorDeg = Targetangle - degRobot; //May need to normalize to -pi to pi

      double AngleError = PPAngleNormalize(AngleErrorDeg);

      DriveTotalError += DistanceError;
      TurnTotalError += AngleError;

      DriveDeriv = DistanceError - DrivePrevError;
      TurnDeriv = AngleError - TurnPrevError;

      double LeftP = (DistanceError * DrivekP) + (AngleError * TurnkP);
      double RightP = (DistanceError * DrivekP) - (AngleError * TurnkP);

      double LeftI = (DriveTotalError * DrivekI) + (TurnTotalError * TurnkI);
      double RightI = (DriveTotalError * DrivekI) - (TurnTotalError * TurnkI);

      double LeftD = (DriveDeriv * DrivekD) + (TurnDeriv * TurnkD);
      double RightD = (DriveDeriv * DrivekD) - (TurnDeriv * TurnkD);

      double LeftSpeed = LeftP + LeftI + LeftD;
      double RightSpeed = RightP + RightI + RightD;

      Ldrivetrain.spin(forward, LeftSpeed, volt);
      Rdrivetrain.spin(forward, RightSpeed, volt);

      if (DistanceError < 0.05) {
        PurePursuitEnable = false;
        Ldrivetrain.stop(hold);
        Rdrivetrain.stop(hold);
      }

      task::sleep(20);

      DrivePrevError = DistanceError;
      TurnPrevError = AngleError;
    }

  }

  std::vector<double> returnVector;
  returnVector.push_back(1);

  std::cout<<"RobotX: "<<robotX
  <<"\nRobotY: "<<robotY
  <<"\nRobotDegrees: "<<degRobot
  <<std::endl;

  return returnVector;
}
