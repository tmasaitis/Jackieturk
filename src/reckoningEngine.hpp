#ifndef RECKONINGENGINE
#define RECKONINGENGINE


#define GTOMMPMS2 0.00980665

#include <cmath>
#include <functional>
#include "linalg.h"
//#include <numbers>
#include "vex.h"
#include "geometry.hpp"
#include "sensorInterfaces/sensorInterfaces.hpp"






/*
* Coordinate system is such that the positive y direction is forward on the bot, positive x is right, and positive angles are clockwise from the top of the bot.
* 0 degrees is straight forward.
*
*/





class ReckoningEngine {
  

  GPS gps;
  Odometer odometer;
  Accelerometer accelerometer;



public:




  ReckoningEngine(GPS &gps, Odometer &odometer, Accelerometer &accelerometer):
  gps{gps},
  odometer{odometer},
  accelerometer{accelerometer} {}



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


/*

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

  }*/