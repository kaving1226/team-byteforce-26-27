/*----------------------------------------------------------------------------*/
/*                                                                            */
/*    Module:       main.cpp                                                  */
/*    Author:       kavin                                                     */
/*    Created:      8/22/2026, 2:15:47 PM                                     */
/*    Description:  V5 project                                                */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"

using namespace vex;

// A global instance of competition
competition Competition;

// A global instance of the controller
controller Controller1 = controller(primary);

// Drivetrain motors — ADJUST PORTS to match your robot's wiring.
// Assumes a standard 4-motor tank drive: 2 motors per side.
motor LeftFront  = motor(PORT19, ratio18_1, false);
motor LeftBack   = motor(PORT11, ratio18_1, false);
motor RightFront = motor(PORT18, ratio18_1, true); 
motor RightBack  = motor(PORT20, ratio18_1, true); 

motor_group LeftDrive  = motor_group(LeftFront, LeftBack);
motor_group RightDrive = motor_group(RightFront, RightBack);

// Example intake / extra mechanism motor — remove or change port as needed.
motor IntakeRamp = motor(PORT1, ratio18_1, false);
motor IntakeToClaw = motor(PORT12, ratio18_1, false);

motor_group IntakeGroup = motor_group(IntakeRamp, IntakeToClaw);

// Claw mechanism
motor Claw = motor(PORT14, ratio18_1, false);

// Cascade mechanism
motor Cascade = motor(PORT16, ratio18_1, true);

motor Toggle = motor(PORT13, ratio18_1, true);
/*---------------------------------------------------------------------------*/
/*                          Pre-Autonomous Function                         */
/*---------------------------------------------------------------------------*/

void pre_auton(void) {
  // Reset encoders and set motors to hold/brake as needed.
  LeftDrive.setStopping(brake);
  RightDrive.setStopping(brake);
  LeftDrive.resetPosition();
  RightDrive.resetPosition();
}

/*---------------------------------------------------------------------------*/
/*                              Autonomous Task                              */
/*---------------------------------------------------------------------------*/

void autonomous(void) {
  // Simple example autonomous: drive forward, stop, run intake.
  Toggle.spinFor(forward, 1, turns, 100, velocityUnits::pct, false);
  wait(1, seconds);

  LeftDrive.spinFor(forward, 2, turns, 100, velocityUnits::pct, false);
  RightDrive.spinFor(forward, 2, turns, 100, velocityUnits::pct, false);

  LeftDrive.spinFor(reverse, 2, turns, 100, velocityUnits::pct, false);
  RightDrive.spinFor(reverse, 2, turns, 100, velocityUnits::pct, false);


  LeftDrive.spinFor(forward, 2, turns, 100, velocityUnits::pct, false);
  RightDrive.spinFor(forward, 2, turns, 100, velocityUnits::pct, false);

  LeftDrive.spinFor(reverse, 2, turns, 100, velocityUnits::pct, false);
  RightDrive.spinFor(reverse, 2, turns, 100, velocityUnits::pct, false);

  LeftDrive.stop();
  RightDrive.stop();
  //Intake.stop();
}

/*---------------------------------------------------------------------------*/
/*                              User Control Task                            */
/*---------------------------------------------------------------------------*/

void usercontrol(void) {
  // Deadband to avoid drift from joystick noise near center.
  const int deadband = 5;

  while (1) {
    int throttle = Controller1.Axis3.position(); // left stick, forward/back
    int turn     = Controller1.Axis1.position(); // left stick, left/right
    int cascadeSpeed = Controller1.Axis2.position();

    if (abs(throttle) < deadband) throttle = 0;
    if (abs(turn) < deadband) turn = 0;
    if (abs(cascadeSpeed) < deadband) cascadeSpeed = 0;

    int leftSpeed  = throttle - turn;
    int rightSpeed = throttle + turn;

    // Clamp to valid percent range.
    leftSpeed  = leftSpeed > 100 ? 100 : (leftSpeed < -100 ? -100 : leftSpeed);
    rightSpeed = rightSpeed > 100 ? 100 : (rightSpeed < -100 ? -100 : rightSpeed);
    cascadeSpeed = cascadeSpeed > 100 ? 100 : (cascadeSpeed < -100 ? -100 : cascadeSpeed);

    LeftDrive.spin(forward, leftSpeed, percent);
    RightDrive.spin(forward, rightSpeed, percent);
    Cascade.spin(reverse, cascadeSpeed, percent);

    // intake
    if (Controller1.ButtonL1.pressing()) {
      IntakeGroup.spin(forward, 100, percent);
    } else if (Controller1.ButtonL2.pressing()) {
      IntakeGroup.spin(reverse, 100, percent);
    } else {
      IntakeGroup.stop();
    }

    // toggle
    if (Controller1.ButtonA.pressing()) {
      Toggle.spin(forward, 100, percent);
    } else if (Controller1.ButtonB.pressing()) {
      Toggle.spin(reverse, 100, percent);
    } else {
      Toggle.stop();
    }

    // claw toggle
    if (Controller1.ButtonX.pressing()) {
      Claw.spin(forward, 100, percent);
    } else if (Controller1.ButtonY.pressing()) {
      Claw.spin(reverse, 100, percent);
    } else {
      Claw.stop();
    }

    //claw
    /*
    Claw.setPosition(0, degrees);
    if (Controller1.ButtonR1.pressing()) {
      Claw.spinFor(forward, 0.6, turns, 100, velocityUnits::pct, true);
    } else if (Controller1.ButtonR2.pressing()) {
      Claw.spinFor(reverse, 0.6, turns, 100, velocityUnits::pct, true);
    }
    */

    // Toggle

    // Cascade mechanism.
    /*
    if (Controller1.ButtonL1.pressing()){
      Cascade.spin(forward, 100, percent);
    } else if (Controller1.ButtonL2.pressing()) {
      Cascade.spin(reverse, 100, percent);
    } else {
      Cascade.stop();
    }*/


    wait(20, msec); // Sleep the task for a short amount of time to
                     // prevent wasted resources.
  }
}

//
// Main will set up the competition functions and callbacks.
//
int main() {
  // Run the pre-autonomous function.
  pre_auton();

  // Set up callbacks for autonomous and driver control periods.
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);

  // Prevent main from exiting with an infinite loop.
  while (true) {
    wait(100, msec);
  }
}