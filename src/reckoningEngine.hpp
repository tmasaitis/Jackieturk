#ifndef RECKONINGENGINE
#define RECKONINGENGINE


#define GTOMMPMS2 0.00980665

#include <cmath>
#include <functional>
//#include <numbers>
#include "vex.h"
#include "geometry.hpp"




class ReckoningEngine {
  
public:


  Vec2 getPosition()
  {
    return Vec2(0, 0); //PLACEHOLDER
  }


  double getHeading()
  {
    return 0; //PLACEHOLDER
  }


  void update(long elapsedTime); //PLACEHOLDER
};

/*
* Coordinate system is such that the positive y direction is forward on the bot, positive x is right, and positive angles are clockwise from the top of the bot.
* 0 degrees is straight forward.
*
*/





class GPS {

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




  Position update()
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

};




class Accelerometer {

  double square(double x)
  {
    return x * x;
  }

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

  Position update(double dt) //dt: ms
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

    return Position{d2x, d2y, heading}; //mm/ms, mm/ms, degrees
  }

};




class Odometer {

public:
  
  enum Known {
    NONE,
    HEADING
  };

  

private:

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




  Position update(double dHeading = 0) //Returns change in position and orientation.
  {
    return updateFunction(dHeading);
  }


};



#endif