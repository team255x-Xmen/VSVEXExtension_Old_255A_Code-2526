#include "PID.h" //Associated
#include "robot-config.h" //Robot configuration
#include "iostream" //C++ IO
#include <vector> //Vectors
#include <cmath> //Math Functions
#include <fstream> //File management
using namespace vex;

struct PIDTestResults {
  double kP;
  double kI;
  double kD;
  double score;
  std::string flag;
};

double reduce_0_to_360(double angle){ //Function to ensure the inertia sensor is always from 0-360
  while(!(angle >= 0 && angle < 360)){
    if(angle < 0) angle += 360;
    if(angle > 360) angle -= 360;
  }
  return angle;
}

//1,475 is a tile

//Tuning | Integral can cause issues | Will probably have a lot of 0s until it's good
double kP = 0.095; //Error | Change until steady minor osolations | 1st //0.2625
double kD = 0.2775;//1; //Deriviative | Increase until no more osolations | 2nd
double turnkP = 0.09; //3rd (0.2, 0.25)
double turnkD = 0.0045; //4th
double kI = 0; //5th
double turnkI = 0; //6th

//Auton Settings
float target = 0; //Distances set by the user
float turnTarget = 0; //Rotational value of 0-360, set by user

//Main Variables
float error = 0; // Distance from target
float prevError = 0; // Location last loop
float deriviative= 0; // Prediction of error
double totalError = 0;

float turnError = 0; // Distance from target
float turnPrevError = 0; // Location last loop
float turnDeriviative= 0; // Prediction of error
double totalTurnError = 0;

//Variable for resetting/stopping
bool resetDriveSensors = false;

// Variable for Auton and Driver Control
bool enablePIDController = true;

double normalizeTurnAngle(double angle, double current) {
  double difference = angle - current;
  
  while (difference > 180) difference -= 360;
  while (difference < -180) difference += 360;

  return difference;
}

//If I want 270 clockwise, that is the same as 90 counterclockwise
//So subtract 360 to keep it the same (because of circle)
//And now it's -90, or 90 the other way

/*std::vector<PIDTestResults> PIDTests;

double MaxPosition = 0;
double MaxValue = 0;
double FinalValue = 0;
double Position = 0;
double totalTime = 0;
double targetTime = 0;
double settlingTime = 0;
bool setTargetTime = true;
bool calmSystem = false;
bool flaggedTest = false;

double riseTimeGoal = 2500; //ms
double overShootGoal = 5; //percent
double steadyStateGoal = 5; //units
double settlingTimeGoal = 1000; //ms
double score = 0;


bool lastResult = false;
bool bestCurrentResult = false;
int greatesti = 0;
bool findBestCurrent = false;

void saveResults() { //Function to handle saving results
  bool headerWritten;
  
  std::ifstream checkFile("pidResultsFile.csv"); //Checks if file exists

  if (checkFile) {
    checkFile.close();
    headerWritten = true;
  } else headerWritten = false; //If file doesn't exist, write header

  std::ofstream Results; //States it exists

  Results.open("pidResultsFile.csv", std::ios::out | std::ios::app); //Opens the file in writing mode

  if (!headerWritten) { //After file is made. First time only
    Results << "kP : kI : kD : Score : Flag\n\n";
    headerWritten = true;
  }

  double greatestScore = 1e9;
  double greatestTestScore = 0;
  if (findBestCurrent) {
  for (int i = 0; i < PIDTests.size(); i++) { //Finds biggest score
    if (std::abs(8 - PIDTests[i].score) < greatestScore) { //Updates when bigger
      greatestScore = std::abs(8 - PIDTests[i].score); //Updates score to compare
      greatestTestScore = PIDTests[i].score; //Updates greatest score to print
      greatesti = i; //Updates the index to use later
    }
  }
  }

  if (!lastResult&&!bestCurrentResult) { //If not last result, just save current
    Results << PIDTests.back().kP << " : "
    << PIDTests.back().kI << " : "
    << PIDTests.back().kD << " : "
    << PIDTests.back().score << " : "
    << PIDTests.back().flag << "\n"; //Prints each score as it comes through
  } else if (lastResult) { // Only true when getting last result
    double kPfinal = PIDTests[greatesti].kP;
    double kIfinal = PIDTests[greatesti].kI;
    double kDfinal = PIDTests[greatesti].kD;
    double scoreFinal = PIDTests[greatesti].score;
    Results<<"\n\n=== BEST PID VALUES ===\n";

    Results<<"\n\nBest kP: " << kPfinal
    << "\nBest kI: " << kIfinal
    << "\nBest kD: " << kDfinal
    << "\nBest Score: " << scoreFinal;

    Results<<"\n\n";
  } else if (bestCurrentResult) { //Saves best current result during tuning
    Results << "\n=== BEST CURRENT PID VALUES ===\n";
    Results << PIDTests[greatesti].kP << " : "
    << PIDTests[greatesti].kI << " : "
    << PIDTests[greatesti].kD << " : "
    << PIDTests[greatesti].score << " : "
    << PIDTests[greatesti].flag << "\n\n"; //Last score will be the best
    //Because of how the algoritm works
    //So add it when needed
  }

  Results.close(); //Save output every run
}*/

int totalTime = 0;
int maxTurnTime = 0;
int maxDriveTime = 0;
bool finalRun = false;

int autonPID(){

  /*MaxPosition = 0;
  MaxValue = 0;
  FinalValue = 0;
  Position = 0;
  totalTime = 0;
  targetTime = 0;
  settlingTime = 0;
  setTargetTime = true;
  calmSystem = false;
  flaggedTest = false;
  score = 0;*/
  totalTime = 0;

  //Main Loop
  while (enablePIDController){

    //Reset Rotation Sensors
    if (resetDriveSensors){
    
      //Makes sure it doesn't reset every loop
      resetDriveSensors = false;

      //Resets
      leftMotorA.resetPosition();
      leftMotorB.resetPosition();
      leftMotorC.resetPosition();      
      
      rightMotorA.resetPosition();
      rightMotorB.resetPosition();
      rightMotorC.resetPosition();
    }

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

    /// Forwards and Backwards PID | Lateral

    // Find distance by average of both sides
    double averagePosition = (leftDriveTrainPosition + rightDriveTrainPosition)/2;

    //Find Distance left
    error = target - averagePosition; //error = averagePosition - target;

    //Derivative
    deriviative = error - prevError;

    //Integral
    totalError += error;

    /*Position = target - error;

    if (MaxPosition < std::abs(Position)&&!setTargetTime) {
      MaxPosition = std::abs(Position);
    }

    if (setTargetTime && Position >= target) {
      targetTime = totalTime;
      setTargetTime = false;
    } //Rise time

    if (!calmSystem && std::abs(error) < target * 0.05) {
      settlingTime += 20;
      if (settlingTime >= 800 && std::abs(error) < 0.3) {
        calmSystem = true;
        Ldrivetrain.stop(hold); //Stops the motors before ending
        Rdrivetrain.stop(hold);
        break;
      }
    } else if (!calmSystem) {
      settlingTime = 0;
    } //Finds how long it stays close to target*/

    float lateralMotorPower = (error * kP) + (deriviative * kD) + (totalError * kI); //It's the voltage formula

    /// Turning PID
    
    // Find position by intertial sensor
    float turnDifference = reduce_0_to_360(inertiaSensor1.rotation());

    //Find Distance left
    turnError = normalizeTurnAngle(turnTarget, turnDifference);//turnTarget - turnDifferencey


    if (finalRun&&totalTime >= maxDriveTime) {
      Ldrivetrain.stop(hold);
      Rdrivetrain.stop(hold);
      break;
    }

    if (totalTime >= maxDriveTime&&std::abs(error) <= 6&&target != 0) {
      Ldrivetrain.stop(hold);
      Rdrivetrain.stop(hold);
      break;
    }

    if (totalTime >= maxTurnTime&&turnTarget != 0) {
      Ldrivetrain.stop(hold);
      Rdrivetrain.stop(hold);
      break;
    }

    if (turnTarget == 0&&target != 0&&std::abs(turnError) <= 0.5) {
      turnError = 0;
    }

    //Derivative
    turnDeriviative = turnError - turnPrevError;//turnError - turnPrevError

    //Integral
    totalTurnError += turnError;

    float turnMotorPower = (turnError * turnkP) + (turnDeriviative * turnkD) + (totalTurnError * turnkI); //It's the voltage formula
    
    float LdrivetrainSpeed = lateralMotorPower + turnMotorPower;
    float RdrivetrainSpeed = lateralMotorPower - turnMotorPower;    

    //Movement
    Ldrivetrain.spin(forward, LdrivetrainSpeed, volt);
    Rdrivetrain.spin(forward, RdrivetrainSpeed, volt);
    std::cout<< "Angle:" <<reduce_0_to_360(inertiaSensor1.rotation())<<std::endl;
    std::cout<<"turnError: "<<turnError<<std::endl;
    std::cout<<"DriveError: "<<error<<std::endl;

    //Last stuff
    prevError = error;
    turnPrevError = turnError;
    vex::task::sleep(20);
    totalTime += 20; //In ms form

    /*if (totalTime >= 10000) { //target to millisecond ratio | Timeout
      Ldrivetrain.stop(hold); //Stops the motors before ending
      Rdrivetrain.stop(hold);
      flaggedTest = true;
      break; //Ends the loop if it takes too long
    }*/
  }
  
  /*Position = target - error; //Run at end to get final position

  MaxValue = MaxPosition - target; //Overshoot
  FinalValue = std::abs(Position - target); //Steady State Error

  //In case it never reached target
  //In case no overshoot
  //In case no steady state error
  //In case it never calmed

    //Score calculations
    double RScore = 0;
    
    if (targetTime == 0) {
      RScore = 0;
    } else RScore = riseTimeGoal / targetTime; //Speed

    double OScore = 0;

    if (MaxValue == 0) {
      OScore = 1;
    } else OScore = overShootGoal / MaxValue; //Accuracy
    
    
    double STScore = 0;

    if (settlingTime == 0) {
      STScore = 0;
    } else STScore = settlingTimeGoal / settlingTime; //Stability

    double SScore = 0;

    if (FinalValue == 0) {
      SScore = 1;
    } else SScore = steadyStateGoal / FinalValue; //Precision (Long term accuracy)
  
    //Weighted in score calcs
    score = (RScore * 1.5) + (OScore * 2.5) + (SScore * 3) + (STScore * 1);
  

  std::cout<<score<<std::endl;

  if (flaggedTest) {
    PIDTests.push_back({kP, kI, kD, score, "Timed Out"});
  } else {
    PIDTests.push_back({kP, kI, kD, score, "Completed"});
  }

  saveResults(); //Saves after each test*/
  
  target = 0;
  turnTarget = 0; //Reset values

  return 1;
}

/*double startingkP = 0.525;
double startingkI = 0.01;
double startingkD = 0.5;

double stepkP = 0.1;
double stepkI = 0.01;
double stepkD = 0.1;

double kPup = 0;
double kPdown = 0;
double kIup = 0;
double kIdown = 0;
double kDup = 0;
double kDdown = 0;

double distanceDown = 0;
double distanceUp = 0;
double distanceScore = 0;

bool testImproving = true;

double bestScoring = 1e9;
double scoreUp = 1e9;
double scoreDown = 1e9;

int LoopLimit = 0;

bool tuneP() {
  bool improvedThisRun = false;
  LoopLimit = 0;
  testImproving = true;

  bestScoring = 1e9;
  scoreUp = 1e9;
  scoreDown = 1e9;

  while (testImproving) {

    kPup = startingkP + stepkP;
    kP = kPup;
    kI = startingkI;
    kD = startingkD;
    resetDriveSensors = true; //Resets for next test
    target = 200; //Sets target distance for testing
    autonPID(); //Runs the test.
    vex::task::sleep(1000); //Waits a second between tests

    scoreUp = PIDTests.back().score;

    kPdown = startingkP - stepkP;
    if (kPdown < 0) {kPdown = 0;} //Prevents negative kP
    kP = kPdown;
    kI = startingkI;
    kD = startingkD;
    resetDriveSensors = true; //Resets for next test
    target = -200; //Sets target distance for testing
    autonPID(); //Runs the test.
    vex::task::sleep(1000); //Waits a second between tests

    scoreDown = PIDTests.back().score;

    distanceUp = std::abs(8 - scoreUp);
    distanceDown = std::abs(8 - scoreDown);
    distanceScore = std::abs(8 - bestScoring);

    if (distanceUp < distanceScore && distanceUp < distanceDown) {
      bestScoring = scoreUp;
      startingkP += stepkP;
      LoopLimit = 0;
      improvedThisRun = true;
    } else if (distanceDown < distanceScore && distanceDown < distanceUp) {
      bestScoring = scoreDown;
      startingkP -= stepkP;
      if (startingkP < 0) {startingkP = 0;} //Prevents negative kD
      LoopLimit = 0;
      improvedThisRun = true;
    } else {
      stepkP /= 2;
      LoopLimit++;

      if (LoopLimit >= 5) {
        testImproving = false;
      }
    }

    if (stepkP < 0.003125) {
      testImproving = false;
    }
  }

  return improvedThisRun;
}

bool tuneD() {
  bool improvedThisRun = false;
  LoopLimit = 0;
  testImproving = true;

  bestScoring = 1e9;
  scoreUp = 1e9;
  scoreDown = 1e9;

  while (testImproving) {

    kP = startingkP;
    kI = startingkI;
    kDup = startingkD + stepkD;
    kD = kDup;
    resetDriveSensors = true; //Resets for next test
    target = 200; //Sets target distance for testing
    autonPID(); //Runs the test.
    vex::task::sleep(1000); //Waits a second between tests

    scoreUp = PIDTests.back().score;

    kP = startingkP;
    kI = startingkI;
    kDdown = startingkD - stepkD;
    if (kDdown < 0) {kDdown = 0;} //Prevents negative kD
    kD = kDdown;
    resetDriveSensors = true; //Resets for next test
    target = -200; //Sets target distance for testing
    autonPID(); //Runs the test.
    vex::task::sleep(1000); //Waits a second between tests

    scoreDown = PIDTests.back().score;

    distanceUp = std::abs(8 - scoreUp);
    distanceDown = std::abs(8 - scoreDown);
    distanceScore = std::abs(8 - bestScoring);

    if (distanceUp < distanceScore && distanceUp < distanceDown) {
      bestScoring = scoreUp;
      startingkD += stepkD;
      LoopLimit = 0;
      improvedThisRun = true;
    } else if (distanceDown < distanceScore && distanceDown < distanceUp) {
      bestScoring = scoreDown;
      startingkD -= stepkD;
      if (startingkD < 0) {startingkD = 0;} //Prevents negative kD 
      LoopLimit = 0;
      improvedThisRun = true;
    } else {
      stepkD /= 2;
      LoopLimit++;

      if (LoopLimit >= 5) {
        testImproving = false;
      }
    }

    if (stepkD < 0.003125) { //Once close enough end
      testImproving = false;
    }

  }

  return improvedThisRun;
}

bool tuneI() {
  bool improvedThisRun = false;
  LoopLimit = 0;
  testImproving = true;
  
  bestScoring = 1e9;
  scoreUp = 1e9;
  scoreDown = 1e9;

  while (testImproving) {

    kP = startingkP;
    kIup = startingkI + stepkI;
    kI = kIup;
    kD = startingkD;
    resetDriveSensors = true; //Resets for next test
    target = 200; //Sets target distance for testing
    autonPID(); //Runs the test.
    vex::task::sleep(1000); //Waits a second between tests

    scoreUp = PIDTests.back().score;

    kP = startingkP;
    kIdown = startingkI - stepkI;
    if (kIdown < 0) {kIdown = 0;} //Prevents negative kI
    kI = kIdown;
    kD = startingkD;
    resetDriveSensors = true; //Resets for next test
    target = -200; //Sets target distance for testing
    autonPID(); //Runs the test.
    vex::task::sleep(1000); //Waits a second between tests

    scoreDown = PIDTests.back().score;

    distanceUp = std::abs(8 - scoreUp);
    distanceDown = std::abs(8 - scoreDown);
    distanceScore = std::abs(8 - bestScoring);

    if (distanceUp < distanceScore && distanceUp < distanceDown) {
      bestScoring = scoreUp;
      startingkI += stepkI;
      LoopLimit = 0;
      improvedThisRun = true;
    } else if (distanceDown < distanceScore && distanceDown < distanceUp) {
      bestScoring = scoreDown;
      startingkI -= stepkI;
      if (startingkI < 0) {startingkI = 0;} //Prevents negative kD
      LoopLimit = 0;
      improvedThisRun = true;
    } else {
      stepkI /= 10;
      LoopLimit++;

      if (LoopLimit >= 5) {
        testImproving = false;
      }
    }

    if (stepkI < 0.000000001) { //Once close enough end
      testImproving = false;
    }
  }

  return improvedThisRun;
}*/

/*std::vector<PIDTestOutput> TestPID() {

  PIDTests.clear();//If called multiple times, clears old tests
  lastResult = false; //Reset every run if needed
  bestCurrentResult = false;
  findBestCurrent = false;

  for (int runCount = 0; runCount <= 3; ++runCount) {
    bool Improvement = false;

    stepkP = 0.1; //Reset for next run
    stepkI = 0.01; //If too small, won't run
    stepkD = 0.1; //By resetting, even if it doesn't improve
    //Nothing changes because it needs to be better to change

    if (tuneP()) Improvement = true;
    if (tuneD()) Improvement = true;
    if (tuneI()) Improvement = true;

    findBestCurrent = true;
    bestCurrentResult = true;
    saveResults(); //Save best
    bestCurrentResult = false;
    findBestCurrent = false;

    if (!Improvement) break; //If no improvement, end tuning
  }

  double greatestkP = 0;
  double greatestkI = 0;
  double greatestkD = 0;
  double greatestTestScore = 0;
  double greatestScore = 1e9; //Really big number to overwrite

  for (int i = 0; i < PIDTests.size(); i++) { //Finds biggest score
    if (std::abs(8 - PIDTests[i].score) < greatestScore) { //Updates when bigger
      greatestScore = std::abs(8 - PIDTests[i].score); //Updates score to compare
      greatestTestScore = PIDTests[i].score; //Updates greatest score to print
      greatesti = i; //Updates the index to use later
    }
  }

  lastResult = true;
  saveResults();

  greatestkP = PIDTests[greatesti].kP;
  greatestkI = PIDTests[greatesti].kI;
  greatestkD = PIDTests[greatesti].kD;

  std::vector<PIDTestOutput> BestPID;

  BestPID.push_back({greatestkP, greatestkI, greatestkD, greatestTestScore});

  return BestPID;
}*/
