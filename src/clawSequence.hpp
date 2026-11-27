#ifndef CLAWSEQUENCE
#define CLAWSEQUENCE

#include "vex.h"
#include "lift.hpp"
#include "claw.hpp"
#include "edge.hpp"
#include <cmath>
#include <chrono>

class ClawSequence {
    
    Edge enabledEdge{};
    bool enabled = false;

    int time = vex::timer::system();
    int start = vex::timer::system();

    Lift * lift;
    vex::motor clawMotor;
    vex::pneumatics clawCylinder;




    void sequence()
    {
        time = vex::timer::system();
        int elapsed = time - start;
        if (elapsed < 100)
        {
            lift->targetPosition = 1200;
            clawCylinder.close();
            
        }
        else if (elapsed < 1000)
        {
            clawMotor.spin(vex::reverse, 100, vex::percent);
        }
        else if (elapsed < 1500)
        {
            clawMotor.spin(vex::reverse, 100, vex::percent);
            clawCylinder.open();
            lift->targetPosition = 1120;
        }
        else if (elapsed < 2000)
        {
            clawMotor.spin(vex::reverse, 100, vex::percent);
            lift->targetPosition = 1700;
        }
        else if (elapsed < 2500)
        {
            clawMotor.spin(vex::reverse, 100, vex::percent);
            lift->targetPosition = 1100;
        }
        else if (elapsed < 2700)
        {
            clawMotor.spin(vex::forward, 100, vex::percent);
            lift->targetPosition = 1100;
        }
        else if (elapsed < 2900)
        {
            clawMotor.spin(vex::reverse, 100, vex::percent);
            lift->targetPosition = 1100;
        }
        else
        {
            clawMotor.stop();
            enabled = false;
        }
        
    }
public:




    ClawSequence(Lift * lift, vex::motor &clawMotor, vex::pneumatics &clawCylinder):
        lift{lift}, 
        clawMotor{clawMotor},
        clawCylinder{clawCylinder}
    {}




    void step(bool trigger)
    {
        enabledEdge.step(trigger);

        if(enabledEdge.rising())
        {
            start = vex::timer::system();
            enabled = true;
        }
        

        if (enabled)
            sequence();
    }
};


#endif