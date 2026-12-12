#ifndef CLAWSEQUENCE
#define CLAWSEQUENCE

#include <functional>
#include "vex.h"
#include "lift.hpp"
#include "edge.hpp"
#include "sequencer.hpp"


void startClawSequence(Lift * lift, vex::pneumatics &clawCylinder)
{
    lift->setTarget(840);
    clawCylinder.close();
}


Sequencer getClawSequence(Lift * lift, vex::motor &clawMotor, vex::pneumatics &clawCylinder)
{
    static double stageTimes[] = {1000, 2000, 2500};
    static std::function<void(long)> stageFuncs[] = {
        [lift, &clawCylinder, &clawMotor](long)
        {
            lift->setTarget(900);
            clawCylinder.close();
            clawMotor.spin(vex::reverse, 100, vex::percent);
        },
        [&clawMotor, &clawCylinder, lift](long)
        {
            clawMotor.spin(vex::reverse, 100, vex::percent);
            clawCylinder.open();
            lift->setTarget(1400);
        },
        [&clawMotor, lift](long)
        {
            clawMotor.spin(vex::reverse, 100, vex::percent);
            lift->setTarget(840);
        },
        [&clawMotor](long)
        {
            clawMotor.stop(vex::brake);
        }
    };
    return Sequencer(4, stageTimes, stageFuncs);
}



Sequencer getScoreSequence(Lift * lift, vex::motor &clawMotor, vex::pneumatics &clawCylinder)
{
    static double stageTimes[] = {200};
    static std::function<void(long)> stageFuncs[] = {
        [lift, &clawMotor](long)
        {
            lift->setTarget(lift->getPosition(vex::degrees) + 1000);
            clawMotor.spin(vex::forward, 100, vex::percent);
        },
        [&clawCylinder, &clawMotor](long)
        {
            clawCylinder.open();
            clawMotor.stop(vex::brake);
        }
    };
    return Sequencer(2, stageTimes, stageFuncs);
}

#endif