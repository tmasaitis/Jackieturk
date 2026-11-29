#ifndef RECKONINGENGINE
#define RECKONINGENGINE

#define PI 3.14159265358979323846

#include <cmath>
#include <functional>
//#include <numbers>
#include "vex.h"


struct Vec2 {
    double x = 0.0;
    double y = 0.0;

    Vec2() = default;
    Vec2(double x_val, double y_val) : x(x_val), y(y_val) {}

    Vec2 operator+(const Vec2& other) const {
        return {x + other.x, y + other.y};
    }


    Vec2 operator-(const Vec2& other) const {
        return {x - other.x, y - other.y};
    }


    Vec2 operator*(double scalar) const {
        return {x * scalar, y * scalar};
    }


    double length() const {
        return std::hypot(x, y);
    }

    double heading() const {
      return std::atan2(x, y) / PI * 180; //CHECK FOR CORRECT SIGN
    }
    
};



/*
struct PhysicsState {
  double x = 0;
  double y = 0;
  double heading = 0;

  double dx = 0;
  double dy = 0;
  double dHeading = 0;

  double d2x = 0;
  double d2y = 0;
  double d2Heading = 0;
};
*/



double distance2(const Vec2 &a, const Vec2 &b) {
  return (a - b).length();
}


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



class Odometer {

public:
  
  enum Known {
    NONE,
    HEADING,
    ALL
  };

private:

  double dx = 0;
  double dy = 0;
  double dHeading = 0;

  double lastXTravel = 0;
  double lastYTravel = 0;

  double xCum = 0;
  double yCum = 0;
  double headingCum = 0;

  double xOdomAngle = 0;
  double yOdomAngle = 0;

  double xRotationTravel = 0; //mm/degree
  double yRotationTravel = 0;

  double odomTravel; //mm/degree

  vex::rotation xSensor;
  vex::rotation ySensor;

  Vec2 xSensorPosition = {0, 0};
  Vec2 ySensorPosition = {0, 0};

  std::function<void(double, Vec2)> updateFunction = nullptr;

  double toRadian(double a)
  {
    return a / 180 * PI;
  }

  double toDegree(double a)
  {
    return a * 180 / PI;
  }

public:




  void updateHeadingless(double, Vec2)
  {
    double xTravel = xSensor.position(vex::degrees) * odomTravel;
    double yTravel = ySensor.position(vex::degrees) * odomTravel;

    double dxTravel = xTravel - lastXTravel;
    double dyTravel = yTravel - lastYTravel;

    dHeading = dxTravel / xRotationTravel;
    headingCum += dHeading;

    double localDy = dyTravel - dHeading * yRotationTravel;

    dy = std::cos(toRadian(headingCum)) * localDy;
    dx = std::sin(toRadian(headingCum)) * localDy;

    xCum += dx;
    yCum += dy;

    lastXTravel = xTravel;
    lastYTravel = yTravel;
  }




  void updatePositionless(double newHeading, Vec2)
  {
    double xTravel = xSensor.position(vex::degrees) * odomTravel;
    double yTravel = ySensor.position(vex::degrees) * odomTravel;

    double dxTravel = xTravel - lastXTravel;
    double dyTravel = yTravel - lastYTravel;

    dHeading = newHeading - headingCum;
    headingCum = newHeading;

    double localDy = dyTravel - dHeading * yRotationTravel;
    double localDx = dxTravel - dHeading * xRotationTravel;

    dy = std::cos(toRadian(headingCum)) * localDy - std::sin(toRadian(headingCum)) * localDx;
    dx = std::sin(toRadian(headingCum)) * localDy + std::cos(toRadian(headingCum)) * localDx;

    xCum += dx;
    yCum += dy;

    lastXTravel = xTravel;
    lastYTravel = yTravel;
  }




  void updateAll(double newHeading, Vec2 position);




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
    xRotationTravel{std::cos(toRadian(xSensorPos.heading())) * 2 * PI * xSensorPos.length() / 360},
    yRotationTravel{-std::sin(toRadian(ySensorPos.heading())) * 2 * PI * ySensorPos.length()  / 360}
    {
      xSensor.setPosition(0, vex::turns);
      ySensor.setPosition(0, vex::turns);

      switch(mode)
      {
        case NONE:
          if(std::abs(xRotationTravel) > 1e-6)
          {
            updateFunction = [this](double h, Vec2 p) { updateHeadingless(h, p); };
            break;
          }
        case HEADING:
          updateFunction = [this](double h, Vec2 p) { updatePositionless(h, p); };
          break;
        case ALL:
          updateFunction = [this](double h, Vec2 p) { updateAll(h, p); };
          break;
      }
    }




    void initPosition(Vec2 position, double heading)
    {
      headingCum = heading;
      xCum = position.x;
      yCum = position.y;
    }




  void update(double heading = 0, Vec2 position = {0, 0})
  {
    updateFunction(heading, position);
  }


};



#endif