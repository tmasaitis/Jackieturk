#pragma once


#define GTOMMPMS2 0.00980665

#include <cmath>
#include <functional>
#include "linalg.h"
//#include <numbers>
#include "vex.h"
#include "geometry.hpp"
#include "sensorInterfaces/sensorInterfaces.hpp"
#include "kalman.hpp"








/*
* Coordinate system is such that the positive y direction is forward on the bot, positive x is right, and positive angles are clockwise from the top of the bot.
* 0 degrees is straight forward.
*
*/




class ReckoningEngine {
    GPS& gps;
    Odometer& odometer;
    Accelerometer& accelerometer;
    EKF6x7 kalmanFilter;

public:
    // Needs odometer on mode HEADING
    ReckoningEngine(GPS& gps,
                    Odometer& odometer,
                    Accelerometer& accelerometer,
                    const EKF6x7::StateMat& processNoise = EKF6x7::StateMat{},
                    const EKF6x7::ObsCovMat& measNoise = buildDiagonalObsCov(
                        std::array<double, 7>{1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0}))
        : gps(gps),
          odometer(odometer),
          accelerometer(accelerometer),
          kalmanFilter(
              stateTransitionFn,
              stateTransitionJacobianFn,
              observationFn,
              observationJacobianFn,
              EKF6x7::StateVec{},
              EKF6x7::identityStateMat(),
              processNoise,
              measNoise) {}

    Vec2 getPosition() const {
        double x = kalmanFilter.state[0];
        double y = kalmanFilter.state[1];
        return Vec2(x, y);
    }

    double getHeading() const {
        return toSignedAngle(kalmanFilter.state[2]);
    }

    void update(long elapsedTime) {
        double dt = static_cast<double>(elapsedTime);
        if (dt <= 0.0) return;

        Position gpsObs   = gps.getMean();
        Position accelObs = accelerometer.getMean(dt);
        double dHeading   = accelObs.heading - kalmanFilter.state[2];
        Position odomObs  = odometer.getMean(dHeading);

        EKF6x7::ObsVec observation{};
        observation[0] = gpsObs.x;
        observation[1] = gpsObs.y;
        observation[2] = gpsObs.heading;
        observation[3] = odomObs.x / dt;
        observation[4] = odomObs.y / dt;
        observation[5] = odomObs.heading / dt;
        observation[6] = accelObs.heading;

        EKF6x7::ControlVec control{};
        control[0] = accelObs.x;
        control[1] = accelObs.y;

        kalmanFilter.update(dt, observation, control);
    }
};
