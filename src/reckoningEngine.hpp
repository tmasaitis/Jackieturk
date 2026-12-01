#ifndef RECKONINGENGINE
#define RECKONINGENGINE


#define GTOMMPMS2 0.00980665

#include <cmath>
#include <functional>
//#include <numbers>
#include "vex.h"
#include "geometry.hpp"






/*
* Coordinate system is such that the positive y direction is forward on the bot, positive x is right, and positive angles are clockwise from the top of the bot.
* 0 degrees is straight forward.
*
*/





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




class KalmanFilter {
  PhysicsState state;
  GPS gps;
  Accelerometer accelerometer;
  Odometer odometer;

  KalmanFilter(
    GPS gps,
    Accelerometer accelerometer,
    Odometer odometer
  ) :
  gps(gps),
  accelerometer(accelerometer),
  odometer(odometer) {}

  PhysicsState getCorrection(double dt) //This is code rot, because I'm sleep deprived
  {

    GaussianPosition gpsReading = gps.update();
    GaussianPosition accelReading = accelerometer.update(dt);
    GaussianPosition odomReading = odometer.update();

    Gaussian heading = normProduct(gpsReading.heading, accelReading.heading);
    heading = normProduct(heading, state.heading + odomReading.heading);//I'm not sure if this should be normProduct or just Gaussian addition.

    Gaussian dHeading = heading - state.heading;

    Gaussian headingSin{ std::sin(toRadian(heading.m)), std::cos(toRadian(heading.m)) * heading.s2 };//Multiply derivative of function by variance 
    Gaussian headingCos{ std::cos(toRadian(heading.m)), std::sin(toRadian(heading.m)) * heading.s2 };//to get approximate variance at that point.

    Gaussian locD2x = accelReading.x * dt;
    Gaussian locD2y = accelReading.y * dt;

    Gaussian locDx = normProduct(odomReading.x, state.dx + locD2x);
    Gaussian locDy = normProduct(odomReading.y, state.dy + locD2y);

    Gaussian dx = locDx * headingCos + locDy * headingSin;
    Gaussian dy = locDy * headingCos - locDx * headingSin;

    Gaussian x = normProduct(gpsReading.x, state.x + dx);
    Gaussian y = normProduct(gpsReading.y, state.y + dy);

    return PhysicsState{
      x,
      y,
      heading,
      dx,
      dy,
      dHeading
    };

  }

  PhysicsState getPrediction(double dt)
  {
    Gaussian heading = state.heading + state.dHeading;
    Gaussian x = state.x + state.dx * dt;
    Gaussian y = state.y + state.dy * dt;
    return PhysicsState{
      x,
      y,
      heading,
      state.dx,
      state.dy,
      state.dHeading
    };
  }

  void update(double dt)
  {
    

  }

};




class ReckoningEngine {
  

  GPS gps;
  Odometer odometer;
  Accelerometer accelerometer;




  




public:




  ReckoningEngine(GPS &gps, Odometer &odometer, Accelerometer &accelerometer):
  gps{gps},
  odometer{odometer},
  accelerometer{accelerometer} {}



/*
  PhysicsState fuseData(Position gpsMean,
    Position gpsVar,
    Position odomMean,
    Position odomVar,
    Position accelMean,
    Position accelVar)
  {
    
  }
*/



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




#endif