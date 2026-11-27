#ifndef LIFT
#define LIFT

#include "vex.h"
#include "pidController.hpp"
#include <algorithm>

struct Lift
{
  const double sensitivity = 50;
  const double upperBound = 9200;
  const double lowerBound = 0;
  const unsigned int maxVelocity = 100;
  int velocity = 0;

  

  PIDController &pidController;
  double targetPosition{};
  vex::motor liftMotorL;
  vex::motor liftMotorR;
  vex::motor_group liftMotors;
  bool enabled = false;

  

  Lift(PIDController &pidController, int motorIndexL, int motorIndexR, double initPosition = 0):
    pidController{pidController}, 
    liftMotorL(motorIndexL, vex::ratio6_1, false),
    liftMotorR(motorIndexR, vex::ratio6_1, true),
    liftMotors(liftMotorL, liftMotorR)
  {
    
    liftMotors.setStopping(vex::hold);
  }


  double clamp(double x)
  {
    return std::max( std::min(x, upperBound), lowerBound );
  }


  void incTarget()
  {
    if(enabled)
      velocity = maxVelocity;
      //targetPosition = clamp( targetPosition + sensitivity);
  }

  void decTarget()
  {
    if(enabled)
      velocity = -maxVelocity;
      //targetPosition = clamp( targetPosition - sensitivity);
  }

  void enable(bool state) {
    enabled = state;
  }

  void step()
  {
    double position = liftMotorL.position(vex::degrees);
    
    if(velocity == 0 || position >= upperBound || position <= lowerBound) { 
      double error = targetPosition - position;
      double control = pidController.step(error);
      liftMotors.spin(vex::forward, control, vex::percent);
    } else {
      liftMotors.spin(vex::forward, velocity, vex::percent);
      targetPosition = position;
    }
    velocity = 0;
  }
  
};

#endif
