#include "lemlib/configs.h"
#include "pros/abstract_motor.hpp"
#include "pros/motor_group.hpp"

ASSET(auto_curve_1_txt)


void lift_until_deg(int theta, int timeout, int velocity = 400) {
    theta *= 7;
    lift_motor.set_brake_mode(pros::MotorBrake::hold);

    uint32_t startTime = pros::millis();

    double currentPosition = lift_motor.get_position();

    if (currentPosition < theta) {
        while (lift_motor.get_position() < theta) {

            if (pros::millis() - startTime >= timeout) {
                break;
            }

            lift_motor.move_velocity(velocity);
            pros::delay(20);
        }
    }
    else if (currentPosition > theta) {
        while (lift_motor.get_position() > theta) {

            if (pros::millis() - startTime >= timeout) {
                break;
            }

            lift_motor.move_velocity(-velocity);
            pros::delay(20);
        }
    }

    lift_motor.move_velocity(0);
}


void claw_close() {
    claw_motor.move_velocity(400);
}

void claw_open() {
    claw_motor.move_velocity(-400);
    pros::delay(600);
    claw_motor.move_velocity(0);
}

void test_autonomous() {
    chassis.setPose(-14.71,-59.658, 144);

    // score preload
    chassis.moveToPoint(-24,-48, 1200, {.forwards=false, .maxSpeed=80, .earlyExitRange=2});
    chassis.waitUntilDone();
}

void match_autonomous() {
    claw_motor.set_brake_mode(pros::MotorBrake::hold);
    lift_motor.set_brake_mode(pros::MotorBrake::hold);
    lift_motor.tare_position_all();
    chassis.setPose(-14.71,-59.658, 144);

    // score preload
    chassis.moveToPoint(-17.559,-54.867, 700, {.forwards=false, .maxSpeed=60});
    chassis.waitUntilDone();
    
    lift_until_deg(2,400);
    lift_until_deg(0,400);
    chassis.moveToPoint(-24,-48, 500, {.forwards=false, .maxSpeed=60});

    claw_motor.move_velocity(400);
    chassis.turnToHeading(200, 500, {.maxSpeed=60});
    chassis.moveToPoint(-24,-69, 700, {.maxSpeed=60});
    
    chassis.moveToPoint(-24,-57, 500, {.forwards=false, .maxSpeed=60});
    chassis.moveToPose(-5.644,-60.453, 270, 1200, {.forwards=false});

    chassis.turnToPoint(-24,-48, 700);
    lift_until_deg(15, 700);
    chassis.moveToPoint(-24,-48, 700, {.forwards=false, .maxSpeed=80, .earlyExitRange=8});
    chassis.waitUntilDone();
    claw_open();

    //not tested after this

    chassis.moveToPose(0,-65,0, 1200, {.forwards=false, .maxSpeed=80});
    lift_until_deg(0, 700);
    claw_close();
    chassis.moveToPoint(0,-60,500, {.maxSpeed=90});

    chassis.moveToPose(23,-57, 90, 1000, {.earlyExitRange=5});
    chassis.turnToPoint(23,-69,700, {.maxSpeed=80});

    chassis.moveToPoint(23,-69, 700, {.maxSpeed=80});
    chassis.moveToPose(10,-60, 90, 700, {.forwards=false, .maxSpeed=80});
    chassis.turnToPoint(23,-48,700);
    lift_until_deg(25,700);
    chassis.moveToPoint(23,-48, 700, {.maxSpeed=90, .earlyExitRange=8});
    chassis.waitUntilDone();
    claw_open();

    chassis.moveToPose(0,-60,0,1200, {.forwards=false});
    lift_until_deg(0,700);
    claw_close();

    chassis.moveToPoint(0,-24, 700, {.earlyExitRange=8});
    claw_open();
    chassis.waitUntilDone();
    claw_close();
    lift_until_deg(20,700);
    chassis.moveToPoint(0,0, 700, {.maxSpeed=90});
    claw_open();
}