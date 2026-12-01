#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "pros/distance.hpp"
#include "pros/misc.h"
#include "pros/misc.hpp"

pros::MotorGroup slideMotor({-2,12});
pros::Motor clawMotor(-15);
pros::Motor toggleMotor(-6);
int autonNumber = 1;
pros::Distance backSensor(19);
pros::MotorGroup left_motors({-7,-8,-10}); // left motors on ports 1, 2, 3
pros::MotorGroup right_motors({3, 4, 5}); // right motors on ports 4, 5, 6
pros::Controller controller(pros::E_CONTROLLER_MASTER);
lemlib::Drivetrain drivetrain(&left_motors, // left motor group
                              &right_motors, // right motor group
                              10.5375, // 10 inch track width
                              lemlib::Omniwheel::NEW_325, // using new 3.25" omnis
                              360, // drivetrain rpm is 360
                              2 // horizontal drift is 2 (for now)
);
//Sensors
pros::Imu imu(14);
pros::Rotation vertical_encoder(20);
// vertical tracking wheel
lemlib::TrackingWheel vertical_tracking_wheel(&vertical_encoder, lemlib::Omniwheel::NEW_2, .5);
lemlib::OdomSensors sensors(&vertical_tracking_wheel, // vertical tracking wheel 1, set to null
                            nullptr, // vertical tracking wheel 2, set to nullptr as we are using IMEs
                            nullptr,//&horizontal_tracking_wheel, // horizontal tracking wheel 1
                            nullptr, // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                            &imu // inertial sensor
);
// lateral PID controller
lemlib::ControllerSettings lateral_controller(14, // proportional gain (kP)
                                              .00, // integral gain (kI)
                                              3, // derivative gain (kD)
                                              5, // anti windup
                                              .2, // small error range, in inches
                                              250, // small error range timeout, in milliseconds
                                              0.5, // large error range, in inches
                                              500, // large error range timeout, in milliseconds
                                              100 // maximum acceleration (slew)
);

// angular PID controller
lemlib::ControllerSettings angular_controller(1.8, // proportional gain (kP)
                                              0.07, // integral gain (kI)
                                              11.75, // derivative gain (kD)
                                              5, // anti windup
                                              .10, // small error range, in degrees
                                              200, // small error range timeout, in milliseconds
                                              .500, // large error range, in degrees
                                              500, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);
// input curve for throttle input during driver control
lemlib::ExpoDriveCurve throttle_curve(10, // joystick deadband out of 127
                                     10, // minimum output where drivetrain will move out of 127
                                     1.019 // expo curve gain
);

// input curve for steer input during driver control
lemlib::ExpoDriveCurve steer_curve(10, // joystick deadband out of 127
                                  10, // minimum output where drivetrain will move out of 127
                                  1.019 // expo curve gain
);
// create chassis
lemlib::Chassis chassis(drivetrain, // drivetrain settings
                        lateral_controller, // lateral PID settings
                        angular_controller, // angular PID settings
                        sensors,// odometry sensors
                        &throttle_curve,
                        &steer_curve 
);

/**
 * A callback function for LLEMU's center button.
 *
 * When this callback is fired, it will toggle line 2 of the LCD text between
 * "I was pressed!" and nothing.
 */
void on_center_button() {
	static bool pressed = false;
	//chassis.calibrate();
	pressed = !pressed;
	if (pressed) {
		pros::lcd::set_text(2, "I was pressed!");
	} else {
		pros::lcd::clear_line(2);
	}
}

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
	pros::lcd::initialize();
        slideMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
        //clawMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
        //clawMotor.move_relative(-500, 600);     
        chassis.calibrate();
	pros::lcd::set_text(1, "Hello PROS User!");
	pros::lcd::register_btn1_cb(on_center_button);
        pros::Task screen_task([&]() {
                while(1) {
                        // print robot location to the brain screen
                        pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
                        pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
                        pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading
                        // delay to save resources
                        pros::delay(20);
                }
        });
        pros:: Task slides([&]() {
                while(1){
                        if(!pros::competition::is_autonomous()){
                        
                                if(controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)){
                                        slideMotor.move(127);
                                }
                                else if(controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)){
                                        slideMotor.move(-127);
                                }
                                else{
                                        slideMotor.move_velocity(0);
                                }
                                if(controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)){
                                        clawMotor.move(127);
                                }
                                else if(controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)){
                                        clawMotor.move_relative(-1000, 600);
                                        pros::delay(600);
                                }
                                else{
                                        clawMotor.move(0);
                                }
                                if(controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)){
                                        toggleMotor.move(127);
                                }
                                else{
                                        toggleMotor.move(0);
                                }
                        }
                        pros::delay(20);
                }
        });
}

/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {}

/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */
void autonomous() {
        if(autonNumber == 0){
                //match driver side
                chassis.setPose(-63, -4, 90);
                toggleMotor.move_relative(2000, 600);
                //clawMotor.move_relative(1000, 600);
                pros::delay(1000);
                chassis.moveToPose(-48, -4, 90, 1000,{.lead=0},false);
                slideMotor.move_relative(1400, 600);
                //pros::delay(1000);
                chassis.turnToHeading(180, 900);
                chassis.moveToPose(-48, -20, 180, 1500,{},false);
                chassis.setPose(-48, -15, 180);
                slideMotor.move_relative(-1000, 600);
                pros::delay(1000);
                clawMotor.move_relative(-1000, 600);
                pros::delay(500);
                chassis.moveToPose(-48, -6, 180, 1200,{.forwards=false},false);
                chassis.turnToHeading(125, 1000);
                slideMotor.move_relative(-400, 600);
                clawMotor.move_relative(15000, 600);
                chassis.moveToPose(-30, -19, 125, 2000,{.maxSpeed=40},false);
                //chassis.moveToPose(-24, -24, 125, 2000,{.maxSpeed=30},false);
                slideMotor.move_relative(2000, 600);
                chassis.turnToHeading(265, 1200,{},false);
                chassis.moveToPose(-48, -23.5, 265, 1500,{.lead=0},false);
                slideMotor.move_relative(-1000, 600);
                clawMotor.move_relative(-1000, 600);
                pros::delay(1000);
                chassis.moveToPose(-30, -19, 265, 1250,{.forwards=false,.minSpeed=45},false);
        }
        else if(autonNumber== 1){
                //skills auton
                chassis.setPose(-63, -4, 90);
                toggleMotor.move_relative(2000, 600);
                //clawMotor.move_relative(1000, 600);
                pros::delay(1000);
                chassis.moveToPose(-48, -4, 90, 1000,{.lead=0},false);
                slideMotor.move_relative(1400, 600);
                //pros::delay(1000);
                chassis.turnToHeading(180, 900);
                chassis.moveToPose(-48, -20, 180, 1500,{},false);
                //chassis.setPose(-48, -15, chassis.getPose().theta);
                slideMotor.move_relative(-1000, 600);
                pros::delay(1000);
                clawMotor.move_relative(-1000, 600);
                pros::delay(500);
                chassis.moveToPose(-48, -6, 180, 1200,{.forwards=false},false);
                chassis.turnToHeading(127, 1000);
                slideMotor.move_relative(-400, 600);
                clawMotor.move_relative(16000, 600);
                chassis.moveToPose(-29, -19.5, 127, 2000,{.maxSpeed=40},false);
                //chassis.moveToPose(-24, -24, 125, 2000,{.maxSpeed=30},false);
                slideMotor.move_relative(2000, 600);
                chassis.turnToHeading(265, 1200,{},false);
                chassis.moveToPose(-46, -25, 270, 1500,{.lead=0},false);
                
                slideMotor.move_relative(-1000, 600);
                clawMotor.move_relative(-1000, 600);
                pros::delay(1000);
                chassis.moveToPose(-24, -24, 225, 1500,{.forwards=false,.lead=0},false); 
                slideMotor.move_relative(-1000,600);
                clawMotor.move_relative(-1000, 600);
                //chassis.moveToPose(-36, -36, 225, 1500,{.minSpeed=25,.earlyExitRange=2});
                chassis.moveToPose(-42, -42, 220, 3000,{.maxSpeed=30},false);
                clawMotor.move_relative(12000, 600);
                pros::delay(500);
                //chassis.moveToPose(-47, -47, 225, 3000,{.maxSpeed=25},false);
                //clawMotor.move_relative(12000, 600);
                //pros::delay(500);
                slideMotor.move_relative(3000,600);
                chassis.turnToHeading(0, 1000,{},false);
                chassis.moveToPose(-47, -27,0, 1500,{.lead=0},false);
                slideMotor.move_relative(-1500, 400);
                clawMotor.move_relative(-1000, 600);
                pros::delay(1000);
                slideMotor.move_relative(-1500, 600);
                chassis.moveToPose(-48, -60, 0, 2000,{.forwards=false},false);
                
                chassis.setPose(chassis.getPose().x,(backSensor.get_distance()/25.4)-64.48,chassis.getPose().theta);
                if(chassis.getPose().y>-60)
                {
                        chassis.moveToPose(-48, -60, 0, 750,{.forwards=false},false);
                }
                else
                {
                        chassis.moveToPose(-48, -60, 0, 750,{},false);
                }
                //chassis.moveToPose(-48, -60, 0, 750,{},false);
                chassis.turnToHeading(270, 1200);
                clawMotor.move_relative(1000, 600);
                chassis.moveToPose(-62,-61,270,1500,{},false);
                clawMotor.move_relative(5000, 600);
                //pros::delay(250);
                //slideMotor.move_relative(1500, 600);
                chassis.moveToPose(-50, -60,270, 2000,{.forwards=false});
                pros::delay(1000);
                slideMotor.move_relative(1500, 600);
                chassis.turnToHeading(60, 1000);
                chassis.moveToPose(-25, -51, 60, 1500,{},false);
                slideMotor.move_relative(-1500, 600);
                clawMotor.move_relative(-1000, 600);
                pros::delay(500);
                chassis.moveToPose(-50, -60,270, 2000,{.forwards=false,.lead=0},false);
                //pin 2
                //clawMotor.move_relative(10000, 600);
                chassis.moveToPose(-63,-61,270,1500,{},false);
                clawMotor.move_relative(5000, 600);
                //pros::delay(250);
                //slideMotor.move_relative(2500, 600);
                chassis.moveToPose(-50, -60,270, 2000,{.forwards=false});
                pros::delay(1000);
                slideMotor.move_relative(2500, 600);
                chassis.turnToHeading(60, 1000);
                chassis.moveToPose(-25, -50, 60, 1500,{},false);
                slideMotor.move_relative(-1500, 600);
                clawMotor.move_relative(-1000, 600);
                pros::delay(500);
                chassis.moveToPose(-50, -62,270, 2000,{.forwards=false,.lead=0},false);
                slideMotor.move_relative(-1000, 600);
                clawMotor.move_relative(1500, 600);
                //pin 3
                //clawMotor.move_relative(10000, 600);
                chassis.moveToPose(-64,-63,270,1500,{},false);
                //pros::delay(250);
                clawMotor.move_relative(5000, 600);
                chassis.moveToPose(-50, -60,270, 2000,{.forwards=false},false);
                pros::delay(1000);
                slideMotor.move_relative(3500, 600);
                chassis.turnToHeading(60, 1000);
                chassis.moveToPose(-25, -51, 60, 2000,{},false);
                slideMotor.move_relative(-1500, 400);
                clawMotor.move_relative(-1000, 600);
                pros::delay(500);
                chassis.moveToPose(-50, -63,90, 2500,{.forwards=false,.lead=0},false);
                slideMotor.move_relative(-2000, 600);
                chassis.moveToPose(4, -63,0, 2500,{.forwards=true,.lead=0},false);
                chassis.moveToPoint(4, -67, 1000,{.forwards=false,.minSpeed=100});
                toggleMotor.move_relative(2000, 600);
                pros::delay(750);
                chassis.moveToPose(4, -15 ,0, 2500,{.forwards=true,.lead=0,.minSpeed=100},false);
        }
        else if (autonNumber == 4)
        {
                chassis.setPose(-50,-60,0);
                chassis.turnToHeading(270, 1000);
                clawMotor.move_relative(10000, 600);
                chassis.moveToPose(-65,-60,270,1500,{},false);
                pros::delay(250);
                slideMotor.move_relative(1500, 600);
                chassis.moveToPose(-50, -60,270, 1000,{.forwards=false},false);
                chassis.turnToHeading(60, 1000);
                chassis.moveToPose(-25, -51, 60, 1500,{},false);
                slideMotor.move_relative(-1500, 600);
                clawMotor.move_relative(-1000, 600);
                pros::delay(500);
                chassis.moveToPose(-50, -60,270, 2000,{.forwards=false,.lead=0},false);
                //pin 2
                clawMotor.move_relative(10000, 600);
                chassis.moveToPose(-65,-61,270,1500,{},false);
                pros::delay(250);
                //slideMotor.move_relative(2500, 600);
                chassis.moveToPose(-50, -60,270, 1000,{.forwards=false});
                pros::delay(1000);
                slideMotor.move_relative(2500, 600);
                chassis.turnToHeading(60, 1000);
                chassis.moveToPose(-25, -50, 60, 1500,{},false);
                slideMotor.move_relative(-1500, 600);
                clawMotor.move_relative(-1000, 600);
                pros::delay(500);
                chassis.moveToPose(-50, -62,270, 2000,{.forwards=false,.lead=0},false);
                slideMotor.move_relative(-1000, 600);
                //pin 3
                clawMotor.move_relative(10000, 600);
                chassis.moveToPose(-65,-65,270,1500,{},false);
                pros::delay(250);
                slideMotor.move_relative(3500, 600);
                chassis.moveToPose(-50, -60,270, 1000,{.forwards=false},false);
                chassis.turnToHeading(60, 1000);
                chassis.moveToPose(-25, -51, 60, 2000,{},false);
                slideMotor.move_relative(-1000, 400);
                clawMotor.move_relative(-1000, 600);
                //pros::delay(500);
                chassis.moveToPose(-50, -65,90, 2500,{.forwards=false,.lead=0},false);
                slideMotor.move_relative(-2000, 600);
                chassis.moveToPose(-2, -63,0, 2500,{.forwards=true,.lead=0},false);
                toggleMotor.move_relative(2000, 600);
                pros::delay(750);
                chassis.moveToPose(-2, -15 ,0, 2500,{.forwards=true,.lead=0},false);


                
                //chassis.moveToPose(-50, -60,270, 2000,{.forwards=false,.lead=0},false);
        }
        else if(autonNumber == 2){
                chassis.setPose(0,0,0);
                chassis.turnToHeading(90, 15000);
        }
        else if(autonNumber == 3){
                chassis.setPose(0,0,0);
                chassis.moveToPose(0, 48, 0, 15000);
        }
        
}

/**
 * Runs the operator control code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the operator
 * control mode.
 *
 * If no competition control is connected, this function will run immediately
 * following initialize().
 *
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 */
void opcontrol() {
        //clawMotor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	while (true) {
	// get left y and right x positions
                int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
                int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

        // move the robot
                chassis.arcade(leftY, rightX);
                pros::delay(20); // delay for a short period of time to prevent wasted resources
        }
} //aa