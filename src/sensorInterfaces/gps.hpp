#pragma once
#include "../geometry.hpp"
#include "vex.h"

class GPS {

  Position variance{1, 1, 1};

  int headingTurns = 0;
  double lastHeading = 0;

  vex::gps sensor;
  Vec2 sensorPosition;
  double sensorAngle;

public:

  GPS(vex::gps &sensor, Vec2 sensorPosition, double sensorAngle):
    sensor(sensor),
    sensorPosition(sensorPosition),
    sensorAngle{sensorAngle} {}




  void initState(double heading)
  {
    lastHeading = toUnsignedAngle(heading);
  }




  Position getMean()
  {
    double heading = sensor.heading(vex::degrees);

    if(lastHeading > 270 && heading < 90)
      headingTurns++;
    else if(lastHeading < 90 && heading > 270)
      headingTurns--;

    lastHeading = heading;

    heading = heading + headingTurns * 360 - sensorAngle;

    double xOffset = std::cos(toRadian(heading)) * sensorPosition.x + std::sin(toRadian(heading)) * sensorPosition.y;
    double yOffset = std::cos(toRadian(heading)) * sensorPosition.y - std::sin(toRadian(heading)) * sensorPosition.x;

    double x = sensor.xPosition(vex::mm) - xOffset;
    double y = sensor.yPosition(vex::mm) - yOffset;

    return Position{x, y, heading};
  }


  Position getVariance()
  {
    return variance;
  }


  GaussianPosition update()
  {
    Position mean = getMean();
    Position variance = getVariance();
    return GaussianPosition {
      Gaussian{mean.x, variance.x},
      Gaussian{mean.y, variance.y},
      Gaussian{mean.heading, variance.heading}
    };
  }

};