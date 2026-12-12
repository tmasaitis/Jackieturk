/*----------------------------------------------------------------------------*/
/*                                                                            */
/*    Module:       main.cpp                                                  */
/*    Author:       tmasaitis                                                 */
/*    Created:      9/10/2026, 2:47:15 PM                                     */
/*    Description:  V5 project                                                */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"

// Disable features not supported or needed on VEX bare-metal RTOS
//#define TOML_ENABLE_UNWINDOWS 0
//#define TOML_EXCEPTIONS 0 // Optional: disables C++ exceptions if your project uses -fno-exceptions

//#include "toml.hpp"

#include <cmath>
#include "keyInterface.hpp"
#include "pidController.hpp"
#include "lift.hpp"
#include <string>
#include "edge.hpp"
#include "clawSequence.hpp"
#include "log.hpp"
#include "sequencer.hpp"
#include "reckoningEngine.hpp"




#define TPS 120
#define MSPT (1000/TPS)
using namespace vex;

competition Competition;
brain Brain;
controller Controller = controller();




motor intake = motor(18, ratio6_1, false);
short intakeSpeed = 0;
const unsigned short maxIntakeSpeed = 75;

motor motorL1 = motor(0, ratio18_1, true);
motor motorL2 = motor(1, ratio18_1, true);
motor motorL3 = motor(2, false);
motor motorR1 = motor(9, ratio18_1, false);
motor motorR2 = motor(8, ratio18_1, false);
motor motorR3 = motor(7, true);

motor_group motorsL = motor_group(motorL1, motorL2, motorL3);
motor_group motorsR = motor_group(motorR1, motorR2, motorR3);


inertial accelerometer(6);

PIDController::Parameters turnParams{0.25, 0, 1, 50};
PIDController turnPID(turnParams);

PIDController::Parameters liftParams{0.25, 0, 1, 100};
PIDController liftPID = PIDController(liftParams);
//PID, motor index, rotation index, initPosition:
Lift * lift = nullptr;




pneumatics clawCylinder(Brain.ThreeWirePort.A);
Sequencer * clawSequence = nullptr;
Sequencer * scoreSequence = nullptr;



void pre_auton(void)
{
  lift = new Lift(liftPID, 10, 19, 0);
  lift->enable(true);
  clawSequence = new Sequencer(getClawSequence(lift, intake, clawCylinder));
  scoreSequence = new Sequencer(getScoreSequence(lift, intake, clawCylinder));
}




void autonomous(void)
{


}



const unsigned double baseHeight = 100;
const unsigned double mmPerDegree = 1;


const unsigned short throttleThreshold = 5;
const double maxTorque = 100;
bool spinning = false;
bool lastSpinning = false;
auto unit = percent;

double lastHeading = 0;

void userDrive()
{
  //Speed Governor
  double height = lift->getPosition * mmPerDegree;
  double heightRatio = height / baseHeight;


  double heading = accelerometer.rotation(degrees);
  double dHeading = heading - lastHeading;
  lastHeading = heading;

  int rotCorrect = (int)turnPID.step(dHeading);

  int throttle = Controller.Axis3.position();
  int rotation = Controller.Axis1.position() * 0.75;

  if (std::abs(throttle) > throttleThreshold || std::abs(rotation) > throttleThreshold) {

    rotCorrect = std::abs(rotation) < throttleThreshold ? rotCorrect : 0;
    rotation += rotCorrect;

    int leftThrottle = (throttle + rotation) / heightRatio;
    int rightThrottle = (throttle - rotation) / heightRatio;
    
    motorsL.spin(forward, leftThrottle, unit);
    motorsR.spin(forward, rightThrottle, unit);

  } else {
    motorsL.stop(brake);
    motorsR.stop(brake);
  }

  lastSpinning = spinning;
}





bool isClawing = false;
bool initClaw = false;
unsigned short clawStep = 2;
Edge clawEdge{};

void usercontrol(void)
{
  //Init and Define Controller Interface
  KeyInterface userInterface;

  userInterface.pushKeyBind([]() {lift->incTarget();}, std::vector<Key> {Key::R1});
  userInterface.pushKeyBind([]() {lift->decTarget();}, std::vector<Key> {Key::R2});

  userInterface.pushKeyBind([]() {intake.spin(forward, maxIntakeSpeed, percent);}, std::vector<Key> {Key::L1});
  userInterface.pushKeyBind([]() {intake.spin(reverse, maxIntakeSpeed, percent);}, std::vector<Key> {Key::L2});

  userInterface.pushKeyBind([]() {clawCylinder.open();}, std::vector<Key> {Key::Up});
  userInterface.pushKeyBind([]() {clawCylinder.close();}, std::vector<Key> {Key::Down});

  userInterface.pushKeyBind([]() {isClawing = true; initClaw = true;}, std::vector<Key> {Key::A});


  while (true)
  {
    intake.stop(brake);
    isClawing = false;

    userInterface.pollInput(Controller);
    userDrive();

    lift->step();

    clawEdge.step(isClawing);

    if(clawEdge.rising())
      clawStep = clawStep == 2 ? 0 : clawStep + 1;


    if(clawStep == 0 && clawEdge.rising())
      startClawSequence(lift, clawCylinder);

    clawSequence->step(clawStep == 1);
    
    scoreSequence->step(clawStep == 2 && initClaw);

    

    logBrain(Brain, lift->getPosition(degrees), 1);

    wait(MSPT, msec);
  }
}




int main()
{
  motorsL.setStopping(brake);
  motorsR.setStopping(brake);

  motorsL.setMaxTorque(maxTorque, percent);
  motorsR.setMaxTorque(maxTorque, percent);

  accelerometer.resetRotation();

  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);
  pre_auton();

  // Prevent main from exiting with an infinite loop.
  while (true)
  {
    wait(100, msec);
  }
}
