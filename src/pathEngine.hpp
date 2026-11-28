#ifndef PATHENGINE
#define PATHENGINE

#include <cmath>
#include "vex.h"
#include "reckoningEngine.hpp"




class DriveTrain {

  vex::motor_group motorsL;
  vex::motor_group motorsR;
  double wheelTravel;
  double trackWidth;
  double wheelBase;

  double velocity = 0;
  double rotationVelocity = 0;

  void update()
  {
    if(velocity != 0 && rotationVelocity != 0)
    {
      motorsL.spin(forward);
      motorsR.spin(forward);

      motorsL.setVelocity(velocity + rotationVelocity);
      motorsR.setVelocity(velocity - rotationVelocity);

      return;
    }
    motorsL.stop(vex::brake);
    motorsR.stop(vex::brake);
  }

public:
  DriveTrain(vex::motor_group motorsL,
    vex::motor_group motorsR,
    double wheelTravel,
    double trackWidth,
    double wheelBase):
    
    motorsL(motorsL),
    motorsR(motorsR),
    wheelTravel{wheelTravel},
    trackWidth{trackWidth},
    wheelBase{wheelBase} {}
  



  void setVelocity(double velocity)
  {
    this->velocity = velocity;
    update();
  };

  void setRotation(double velocity)
  {
    this->rotationVelocity = rotationVelocity;
    update();
  }
};




class PathEngine {

  double toSignedAngle(double angle)
  {
    angle = std::fmod(angle, 360.0);
    if (angle > 180.0)
      return angle - 360.0;
    if (angle < -180.0)
      return angle + 360.0;
    return angle;
  }




  double toUnsignedAngle(double angle)
  {
    angle = std::fmod(angle, 360);
    if(angle >= 0)
      return angle;
    return angle + 360;
  }




  double subAngle(double a, double b)
  {
    a = toSignedAngle(a);
    b = toSignedAngle(b);
    return toSignedAngle(b - a);
  }

  const double wheelTravel = 320; //PLACEHOLDER VALUE
  const double trackWidth = 360;  //PLACEHOLDER VALUE
  const double wheelBase = 360;   //PLACEHOLDER VALUE
  const double gearRatio = 1;

  const double defaultTargetRange = 100;
  const double defaultHeadingRange = 5;



  PIDController::Parameters rotationParams{1, 0, 0, 100};
  PIDController rotationPID = PIDController(rotationParams);

  PIDController::Parameters driveParams{1, 0, 0, 100};
  PIDController drivePID = PIDController(driveParams);

  DriveTrain driveTrain;
  ReckoningEngine reckoningEngine;



  bool inRange(double x, double range)
  {
    return std::abs(x) <= range;
  }




public:


  PathEngine(vex::motor_group &motorsL, vex::motor_group &motorsR, ReckoningEngine &reckoningEngine):
    driveTrain(motorsL, motorsR, wheelTravel, trackWidth, wheelBase),
    reckoningEngine(reckoningEngine) {}
  
  


  void path(Vec2 target, double targetRange = 100, double headingRange = defaultHeadingRange)
  {
    Vec2 position = reckoningEngine.getPosition();
    double heading = reckoningEngine.getHeading();
    double distance = distance2(position, target);

    double headingCorrection;
    double driveCorrection;

    double headingError = subAngle(heading, (target - position).heading());
    bool rotating;

    while(distance > targetRange)
    {
      
      reckoningEngine.update();

      rotating = inRange(headingError, headingRange);

      headingCorrection = rotationPID.step(headingError);
      
      if(rotating)
        driveTrain.setRotation(headingCorrection);
      else
      {
        driveCorrection = drivePID.step(distance);

        driveTrain.setVelocity(driveCorrection);
        driveTrain.setRotation(headingCorrection);
      }


      headingError = subAngle(heading, (target - position).heading());
      distance = distance2(position, target);
    }
  }
  
};

#endif