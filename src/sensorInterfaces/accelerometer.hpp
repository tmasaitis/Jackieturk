#pragma once
#include "../geometry.hpp"
#include "vex.h"

class Accelerometer {



  Position variance{1, 1, 1};

  double xTurnAccel; //mm/degree, or acceleration in x direction for rotational acceleration in positive heading.
  double yTurnAccel;

  double lastHeading;
  double lastDHeading;

  vex::inertial sensor;
  Vec2 sensorPosition;
  double sensorAngle;
  double sensorDistance;

public:

  Accelerometer(vex::inertial &sensor, Vec2 sensorPosition):
  sensor(sensor),
  sensorPosition(sensorPosition),
  sensorAngle{sensorPosition.heading()},
  sensorDistance{sensorPosition.length()},
  xTurnAccel{std::cos(toRadian(sensorPosition.heading())) * sensorPosition.length() * PI / 180},
  yTurnAccel{-std::sin(toRadian(sensorPosition.heading())) * sensorPosition.length() * PI / 180} {}

  void initState(double heading)
  {
    sensor.setHeading(heading, vex::degrees);
    sensor.setRotation(heading, vex::degrees);
    lastHeading = heading;
  }

  Position getMean(double dt) //dt: ms
  {
    double heading = sensor.rotation(vex::degrees);
    double dHeading = (heading - lastHeading) / dt;
    double d2Heading = (dHeading - lastDHeading) / dt;

    double tangentD2x = d2Heading * xTurnAccel;
    double tangentD2y = d2Heading * yTurnAccel;

    double centripetalD2x = -square(dHeading * PI / 180) * sensorPosition.x;
    double centripetalD2y = -square(dHeading * PI / 180) * sensorPosition.y;

    double d2x = sensor.acceleration(vex::xaxis) * GTOMMPMS2 - tangentD2x - centripetalD2x;
    double d2y = sensor.acceleration(vex::yaxis) * GTOMMPMS2 - tangentD2y - centripetalD2y;

    lastHeading = heading;
    lastDHeading = dHeading;

    return Position{d2x, d2y, heading}; //mm/ms local, mm/ms local, degrees
  }

  Position getVariance()
  {
    return variance;
  }

  GaussianPosition update(double dt)
  {
    Position mean = getMean(dt);
    Position variance = getVariance();
    return GaussianPosition {
      Gaussian{mean.x, variance.x},
      Gaussian{mean.y, variance.y},
      Gaussian{mean.heading, variance.heading}
    };
  }

};