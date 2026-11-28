#ifndef CLAWSEQUENCE
#define CLAWSEQUENCE

#include <functional>
#include "vex.h"
#include "lift.hpp"
#include "claw.hpp"
#include "edge.hpp"
#include "sequencer.hpp"


Sequencer getClawSequence(Lift * lift, vex::motor &clawMotor, vex::pneumatics &clawCylinder)
{
    static double stageTimes[] = {100, 1000, 1500, 2000, 2500, 2700, 2900};
    static std::function<void(long)> stageFuncs[] = {
        [lift, &clawCylinder](long)
        {
            lift->setTarget(1200);
            clawCylinder.close();
        },
        [&clawMotor](long)
        {
            clawMotor.spin(vex::reverse, 100, vex::percent);
        },
        [&clawMotor, &clawCylinder, lift](long)
        {
            clawMotor.spin(vex::reverse, 100, vex::percent);
            clawCylinder.open();
            lift->setTarget(1120);
        },
        [&clawMotor, lift](long)
        {
            clawMotor.spin(vex::reverse, 100, vex::percent);
            lift->setTarget(1700);
        },
        [&clawMotor, lift](long)
        {
            clawMotor.spin(vex::reverse, 100, vex::percent);
            lift->setTarget(1100);
        },
        [&clawMotor, lift](long)
        {
            clawMotor.spin(vex::forward, 100, vex::percent);
            lift->setTarget(1100);
        },
        [&clawMotor, lift](long)
        {
            clawMotor.spin(vex::reverse, 100, vex::percent);
            lift->setTarget(1100);
        },
        [&clawMotor](long)
        {
            clawMotor.stop(vex::brake);
        }
    };
    return Sequencer(8, stageTimes, stageFuncs);
}


#endif