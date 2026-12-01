#pragma once
#include "../geometry.hpp"
#include "vex.h"


class Odometer {

public:
  
  enum Known {
    NONE,
    HEADING
  };

  

private:

  Position variance{1, 1, 1};

  double lastXTravel = 0;
  double lastYTravel = 0;

  double xOdomAngle = 0;
  double yOdomAngle = 0;

  double xRotationTravel = 0; //mm/degree
  double yRotationTravel = 0;

  double odomTravel; //mm/degree

  vex::rotation xSensor;
  vex::rotation ySensor;

  Vec2 xSensorPosition = {0, 0};
  Vec2 ySensorPosition = {0, 0};

  std::function<Position(double)> updateFunction = nullptr;



public:




  Position updateHeadingless(double)
  {
    double xTravel = xSensor.position(vex::degrees) * odomTravel;
    double yTravel = ySensor.position(vex::degrees) * odomTravel;

    double dxTravel = xTravel - lastXTravel;
    double dyTravel = yTravel - lastYTravel;

    double dHeading = dxTravel / xRotationTravel;

    double dy = dyTravel - dHeading * yRotationTravel;

    lastXTravel = xTravel;
    lastYTravel = yTravel;

    return Position{0, dy, dHeading};
  }




  Position updatePositionless(double dHeading)
  {
    double xTravel = xSensor.position(vex::degrees) * odomTravel;
    double yTravel = ySensor.position(vex::degrees) * odomTravel;

    double dxTravel = xTravel - lastXTravel;
    double dyTravel = yTravel - lastYTravel;

    double dy = dyTravel - dHeading * yRotationTravel;
    double dx = dxTravel - dHeading * xRotationTravel;

    lastXTravel = xTravel;
    lastYTravel = yTravel;

    return Position{dx, dy, dHeading};
  }




  Odometer(Known mode, vex::rotation &xSensor,
    vex::rotation &ySensor,
    Vec2 xSensorPos,
    Vec2 ySensorPos,
    double odomTravel = 1): //PLACEHOLDER, REPLACE WITH BETTER DEFAULT
    xSensor(xSensor),
    ySensor(ySensor),
    xSensorPosition(xSensorPos),
    ySensorPosition(ySensorPos),
    odomTravel{odomTravel},
    xOdomAngle{xSensorPos.heading()},
    yOdomAngle{ySensorPos.heading()},
    xRotationTravel{std::cos(toRadian(xSensorPos.heading())) * PI * xSensorPos.length() / 180},
    yRotationTravel{-std::sin(toRadian(ySensorPos.heading())) * PI * ySensorPos.length()  / 180}
    {
      xSensor.setPosition(0, vex::turns);
      ySensor.setPosition(0, vex::turns);

      switch(mode)
      {
        case NONE:
          if(std::abs(xRotationTravel) > 1e-6)
          {
            updateFunction = [this](double dh) { return updateHeadingless(dh); };
            break;
          }
        case HEADING:
          updateFunction = [this](double dh) { return updatePositionless(dh); };
          break;
      }
    }




  Position getMean(double dHeading = 0) //Returns change in position and orientation.
  {
    return updateFunction(dHeading);
  }


  Position getVariance()
  {
    return variance;
  }


  GaussianPosition update(double dHeading = 0)
  {
    Position mean = getMean(dHeading);
    Position variance = getVariance();
    return GaussianPosition {
      Gaussian{mean.x, variance.x},
      Gaussian{mean.y, variance.y},
      Gaussian{mean.heading, variance.heading}
    };
  }

};