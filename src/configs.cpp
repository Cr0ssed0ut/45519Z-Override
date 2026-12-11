#include "lemlib/configs.h"
#include "main.h"
#include "pros/distance.hpp"
#include "pros/rotation.hpp"

pros::MotorGroup left_motor_group({-4, -19, -16}, pros::MotorGearset::blue);
pros::MotorGroup right_motor_group({13, 12, 11}, pros::MotorGearset::blue);



// X-drive, mecanum or H-drive: see the docs (Guide > Drive Types) for the motors to make here and
// the line to add to runPreAutonomous() in src/rw-user.cpp

pros::Imu inertial_sensor(18);

// Tracking wheels (a negative port reverses one). Give them any free ports if you don't use tracking wheels
pros::Rotation horizontal_tracker(5);
pros::Rotation vertical_tracker(6);

// Distance reset sensors. Give them any free ports if you don't use distance resets
pros::Distance front_sensor(7);
pros::Distance left_sensor(8);
pros::Distance right_sensor(9);
pros::Distance back_sensor(10);

// Your own devices
pros::Motor intake_motor(1, pros::MotorGearset::green);
pros::Motor lift_motor(15, pros::MotorGearset::red);
pros::Motor claw_motor(21,pros::MotorGearset::green);
pros::Motor flipper_motor(3, pros::MotorGearset::green);



// drivetrain settings
lemlib::ExpoDriveCurve throttle_curve(3,10,1.02);
lemlib::ExpoDriveCurve steer_curve(3,10,1.02);

lemlib::Drivetrain drivetrain(&left_motor_group, // left motor group
                              &right_motor_group, // right motor group
                              10.75, // 10.5 inch track width
                              lemlib::Omniwheel::NEW_325, // using new 2.75" omnis
                              360, // drivetrain rpm is 360
                              4 // horizontal drift is 2 (for now)
);

// imu
pros::Imu imu(18);
// horizontal tracking wheel encoder
pros::Rotation horizontal_encoder(99);
// vertical tracking wheel encoder
pros::adi::Encoder vertical_encoder('C', 'D', true);
// horizontal tracking wheel
lemlib::TrackingWheel horizontal_tracking_wheel(&horizontal_encoder, lemlib::Omniwheel::NEW_275, -5.75);
// vertical tracking wheel
lemlib::TrackingWheel vertical_tracking_wheel(&vertical_encoder, lemlib::Omniwheel::NEW_275, -2.5);

// odometry settings
lemlib::OdomSensors sensors(nullptr, // vertical tracking wheel 1, set to null
                            nullptr, // vertical tracking wheel 2, set to nullptr as we are using IMEs
                            nullptr, // horizontal tracking wheel 1
                            nullptr, // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                            &imu // inertial sensor
);

// lateral PID controller
lemlib::ControllerSettings lateral_controller(8, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              6, // derivative gain (kD)
                                              3, // anti windup
                                              1, // small error range, in inches
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in inches
                                              500, // large error range timeout, in milliseconds
                                              20 // maximum acceleration (slew)
);

// angular PID controller
lemlib::ControllerSettings angular_controller(2, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              12, // derivative gain (kD)
                                              3, // anti windup
                                              1, // small error range, in degrees
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in degrees
                                              500, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);

// create the chassis
lemlib::Chassis chassis(drivetrain, // drivetrain settings
                        lateral_controller, // lateral PID settings
                        angular_controller, // angular PID settings
                        sensors, // odometry sensors
                        &throttle_curve, // throttle curve
                        &steer_curve // steer curve
);
