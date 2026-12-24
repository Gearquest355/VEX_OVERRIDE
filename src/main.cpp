#include "main.h"
#include "lemlib/api.hpp"

// left motor group
MotorGroup right_motor_group({8, 7}, pros::MotorGears::blue);

// right motor group
MotorGroup left_motor_group({-3, -4}, pros::MotorGears::blue);


//intake motor 
//pros::Motor intake(5, pros::v5::MotorGears::green); 

//claw motor 
pros::Motor claw(14, pros::v5::MotorGears::green); 

//cascade motors
pros::MotorGroup cascade({-1, 10, 2}, pros::v5::MotorGears::green);

//toggle
pros::Motor toggle(9, pros::v5::MotorGears::green); 

//spin outtake
//pros::Motor spin(8, pros::v5::MotorGears::green);

//move outtake
//pros::Motor move(9, pros::v5::MotorGears::green);


// drivetrain settings
lemlib::Drivetrain drivetrain(
    &left_motor_group,
    &right_motor_group,
    10.1,                              // track width 
    lemlib::Omniwheel::NEW_2,      // 2.75 inch wheels
    450,                             // blue motor RPM
    2                                // horizontal drift
);


// IMU
pros::Imu imu(15);

// rotation sensor vertical 
pros::Rotation rotation_sensor(-6); //revert this (add neg sign) if tracking 

// rotation sensor horizontal  <-- NEW
pros::Rotation horizontal_rotation(-5); //revert this (add neg sign) if tracking 

// vertical tracking wheel
lemlib::TrackingWheel vertical_tracking_wheel(&rotation_sensor, lemlib::Omniwheel::NEW_2, -0.5);

// horizontal tracking wheel  <-- NEW
lemlib::TrackingWheel horizontal_tracking_wheel(&horizontal_rotation, lemlib::Omniwheel::NEW_2, -0.5);
//4.5 is a placeholder

// odometry settings
lemlib::OdomSensors sensors(
    &vertical_tracking_wheel,
    nullptr,
    &horizontal_tracking_wheel,   // <-- changed from nullptr
    nullptr,
    &imu
);

lemlib::ControllerSettings lateral_controller(
    8,    // kP-used to be 10 // between 3.1 to 6
    0.00, // kI
    27,   // kD-used to be 3
    0,      // Anti-windup
    0.2,    // Small error range (0.2 inches)
    100,    // Small error timeout
    1.0,    // Large error range
    500,    // Large error timeout
    0       // Slew rate
);

lemlib::ControllerSettings angular_controller(
    3.1,   // kP-used to be 3
    0.000, // kI
    15,  // kD-used to be 18.5
    0,     // Anti-windup
    0.25,  // Small error range (degrees)
    100,   // Small error timeout
    1.0,   // Large error range
    500,   // Large error timeout
    0      // Slew rate
);

// create chassis
lemlib::Chassis chassis(
    drivetrain,
    lateral_controller,
    angular_controller,
    sensors
);


// controller
pros::Controller controller(pros::E_CONTROLLER_MASTER);


// ---------- auton picker ----------

// these are written further down, this just lets us use them early
void redSideAuto();
void skillsAuton();

// which auton we picked: 0 = red side, 1 = skills, 2 = do nothing
int autonPick = 0;

// puts the current pick on the bottom of the brain screen
void showPick() {
    if (autonPick == 0) pros::lcd::print(7, "Auton: RED SIDE");
    if (autonPick == 1) pros::lcd::print(7, "Auton: SKILLS");
    if (autonPick == 2) pros::lcd::print(7, "Auton: NOTHING");
}

// runs every time you tap the middle button
void changePick() {
    autonPick = autonPick + 1;           // go to the next one
    if (autonPick > 2) autonPick = 0;    // past the last one? start over
    showPick();
}


// initialize
void initialize() {

    pros::lcd::initialize();
    chassis.calibrate();    // this also calibrates the IMU, so keep the robot still

    pros::lcd::register_btn1_cb(changePick);   // middle button switches auton
    showPick();                                // show the starting pick

    pros::Task screen_task([&]() {
        while (true) {

            pros::lcd::print(
                0,
                "X: %f",
                chassis.getPose().x
            );

            pros::lcd::print(
                1,
                "Y: %f",
                chassis.getPose().y
            );

            pros::lcd::print(
                2,
                "Heading: %f",
                chassis.getPose().theta
            );

            // ---------- motor temperatures (Fahrenheit) ----------
            // motors give temp in Celsius, so we do C * 9/5 + 32

            // drivetrain
            double left3  = left_motor_group.get_temperature(0) * 9.0 / 5.0 + 32;//gets motor temp and converts to Fahrenheit
            double left4  = left_motor_group.get_temperature(1) * 9.0 / 5.0 + 32;//gets motor temp and converts to Fahrenheit
            double right8 = right_motor_group.get_temperature(0) * 9.0 / 5.0 + 32;//gets motor temp and converts to Fahrenheit
            double right7 = right_motor_group.get_temperature(1) * 9.0 / 5.0 + 32;//gets motor temp and converts to Fahrenheit

            // cascade
            double cascade1  = cascade.get_temperature(0) * 9.0 / 5.0 + 32;//gets motor temp and converts to Fahrenheit
            double cascade10 = cascade.get_temperature(1) * 9.0 / 5.0 + 32;//gets motor temp and converts to Fahrenheit
            double cascade2  = cascade.get_temperature(2) * 9.0 / 5.0 + 32;//gets motor temp and converts to Fahrenheit

            // claw and toggle
            double clawTemp   = claw.get_temperature() * 9.0 / 5.0 + 32;//gets motor temp and converts to Fahrenheit
            double toggleTemp = toggle.get_temperature() * 9.0 / 5.0 + 32;//gets motor temp and converts to Fahrenheit

            pros::lcd::print(3, "P3: %.0f  P4: %.0f", left3, left4);//displays the temp on the brain screen for each motor
            pros::lcd::print(4, "P8: %.0f  P7: %.0f", right8, right7);//displays the temp on the brain screen for each motor
            pros::lcd::print(5, "P1: %.0f  P10: %.0f  P2: %.0f", cascade1, cascade10, cascade2);//displays the temp on the brain screen for each motor
            pros::lcd::print(6, "Claw P14: %.0f  Tog P9: %.0f", clawTemp, toggleTemp);//displays the temp on the brain screen for each motor

            pros::delay(100);
        }
    });
}



// driver control
void opcontrol() {

    while (true) {

        int leftY = controller.get_analog(
            pros::E_CONTROLLER_ANALOG_LEFT_Y
        );

        int rightY = controller.get_analog(
            pros::E_CONTROLLER_ANALOG_RIGHT_Y
        );

        // Limit speed to 60%
        leftY = leftY; 
        rightY = rightY;

        chassis.tank(leftY, rightY);

        /*
        // Intake controls
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
            intake.move(127);   // Intake / spin forward
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
            intake.move(-127);  // Outtake / reverse
        } else {
            intake.move(0);     // Stop intake
        }
*/
   
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
            cascade.move(127);   // Move up
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
            cascade.move(-127);  // Move down
        } else {
            cascade.move(0);     // Stop
        }

         if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
            claw.move(127);   // Move up
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
            claw.move(-127);  // Move down
        } else {
            claw.move(0);     // Stop
        }

         if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_B)) {
            toggle.move(127);   // Move up
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y)) {
            toggle.move(-127);  // Move down
        } else {
            toggle.move(0);     // Stop
        }
        pros::delay(25);    

/*
         if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
            spin.move(127);   // Move up
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
            spin.move(-127);  // Move down
        } else {
            spin.move(0);     // Stop
        }


         if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)) {
            move.move(127);   // Move up
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
            move.move(-127);  // Move down
        } else {
            move.move(0);     // Stop
        }

        pros::delay(25);
        */

    }
}



/*
void backupAuto() {
    move.tare_position();
    //redSideAuto();
    //runnning the intake slowly to keep the pin 
    spin.move(-5);

    chassis.setPose(0, 0, -47);
    //change toggle 
    chassis.moveToPoint(0, 7, 1000, {.minSpeed = 127}); 
    //change toggle
    chassis.waitUntilDone();
    chassis.moveToPoint(0, -2, 1000,{.forwards = false});
    //change toggle
    chassis.waitUntilDone();
    chassis.moveToPoint(0, 6, 1000,{.minSpeed = 127}); 
    //change toggle
    chassis.waitUntilDone();
    chassis.moveToPoint(0, -2, 1000,{.forwards = false}); 
    //change toggle
    chassis.waitUntilDone();
    chassis.moveToPoint(0, 6, 1000,{.minSpeed = 127}); 
    //change toggle
    chassis.waitUntilDone();
    chassis.moveToPoint(0, -2, 1000,{.forwards = false});
    chassis.waitUntilDone();
    chassis.moveToPoint(0, 6, 1000,{.minSpeed = 127}); 
    //change toggle
    chassis.waitUntilDone();
    chassis.moveToPoint(0, -2, 1000,{.forwards = false});
    chassis.waitUntilDone();


    move.move_absolute(1080, 200); 
    //this is to move the intake arm 

    
    chassis.moveToPoint(13, -6, 1500, {.forwards = false});
    chassis.waitUntilDone();
    //turning to the red goal, position robot in front of the goal(our color)

    spin.move(127);
    pros::delay(200);
    spin.move(0);
    //drop pin in goal(our color)
    pros::delay(300);

    chassis.moveToPoint(0, -6, 1500, {.forwards = true}); //moving back 
    chassis.waitUntilDone();

    chassis.turnToHeading(-36, 1000);
    //turn towards pin on the right of the goal
    chassis.waitUntilDone();
    //lift intake arm
    move.move_absolute(1700, 200); 

    chassis.moveToPoint(17.5, -28.1, 1500, {.forwards = false, .maxSpeed = 60} );
    //move towards the pin exact position

    //move the intake down, also spin the intake 
    chassis.waitUntilDone();
    move.move_absolute(900, -200);

   spin.move(100);
   pros::delay(400);
   spin.move(0);
}
*/

void redSideAuto() {
    cascade.tare_position();

    // keep the preload in the claw
    claw.move(30);

    // robot starting position
    chassis.setPose(0, 0, 0);

    // ---------- 1. flip the toggle to red ----------
    // run toggle 
    toggle.move(127);
    cascade.move_absolute(1500, 100);        // cascade up (change 1000)
    pros::delay(600);                        // CHANGE: how long the toggle needs to flip
    toggle.move(0);

    // ---------- 2. drop the preload in the red goal ----------
   
    //chassis.turnToHeading(90,2000);
    chassis.moveToPoint(-18.86, 15.18, 1000);   // CHANGE to the goal spot 
    chassis.waitUntilDone();

    //cascade.move_absolute(1200, -100);        // cascade up (change 1000)

    claw.move(-127);                         // release the preload
    pros::delay(400);
    claw.move(0);
    

    /*

    // ---------- 3. pick up the pin and cup in front of the goal ----------
    cascade.move_absolute(0, 100);           // cascade down
    chassis.moveToPoint(-8.6, -32, 2000, {.maxSpeed = 60});   // CHANGE to the pieces spot 
    chassis.waitUntilDone();

    claw.move(127);                          // grab them
    pros::delay(600);
    claw.move(30);                           // keep holding

    cascade.move_absolute(1000, 100);        // cascade up
    pros::delay(800);

    // ---------- 4. drop them in the same goal ----------
    chassis.moveToPoint(4.5, -13.6, 1500);
    chassis.waitUntilDone();

    claw.move(-127);                         // release
    pros::delay(400);
    claw.move(0);

    // ---------- 5. park in front of the loader ----------
    cascade.move_absolute(0, 100);           // cascade down
    chassis.moveToPoint(0, -40, 2000);       // CHANGE to the loader spot 
    chassis.waitUntilDone();
    */
}


void skillsAuton(){

    //chassis.setPose(0, 0, -47);
    //change toggle 
    //chassis.moveToPoint(0, 7, 1000, {.minSpeed = 120}); 
    //change toggle
    //chassis.waitUntilDone();
    //chassis.moveToPoint(0, -2, 1000,{.forwards = false});
    //change toggle
    //chassis.waitUntilDone();
    //chassis.moveToPoint(0, 6, 1000,{.minSpeed = 120}); 
    //change toggle
    //chassis.waitUntilDone();
    //chassis.moveToPoint(0, -2, 1000,{.forwards = false}); 
    //change toggle
    //chassis.waitUntilDone();
    //chassis.moveToPoint(0, 6, 1000,{.minSpeed = 120}); 
    //change toggle
    //chassis.waitUntilDone();
    //chassis.moveToPoint(0, -2, 1000,{.forwards = false});
    //chassis.waitUntilDone();

    chassis.moveToPoint(0, -70, 1500, {.forwards = false});
    chassis.waitUntilDone();

}
// autonomous
void autonomous() {
    // run whichever one we picked
    if (autonPick == 0) redSideAuto();
    if (autonPick == 1) skillsAuton();
    // if it's 2, the robot just sits there
}