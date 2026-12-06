/*   MIT License
 *   Copyright (c) [2026] [Base 10 Assets, LLC]
 *
 *   Permission is hereby granted, free of charge, to any person obtaining a copy
 *   of this software and associated documentation files (the "Software"), to deal
 *   in the Software without restriction, including without limitation the rights
 *   to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *   copies of the Software, and to permit persons to whom the Software is
 *   furnished to do so, subject to the following conditions:

 *   The above copyright notice and this permission notice shall be included in all
 *   copies or substantial portions of the Software.

 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *   OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *   SOFTWARE.
 */

package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/*
 * This file includes a teleop (driver-controlled) file for the goBILDA® StarterBot with Mecanum
 * Wheels for the 2026-2027 FIRST® Tech Challenge. On top of a mecanum wheel drivetrain, it uses
 * one motor driving an intake roller, two servos which pull elements out of corners, and a high-speed
 * bigLauncher motor.
 *
 * Likely the most niche concept we'll use in this example is closed-loop motor velocity control.
 * This control method reads the current speed as reported by the motor's encoder and applies a varying
 * amount of power to reach, and then hold a target velocity. The FTC SDK calls this control method
 * "RUN_USING_ENCODER". This contrasts to the default "RUN_WITHOUT_ENCODER" where you control the power
 * applied to the motor directly.
 * Since the dynamics of a bigLauncher wheel system varies greatly from those of most other FTC mechanisms,
 * we will also need to adjust the "PIDF" coefficients with some that are a better fit for our application.
 */

@TeleOp(name = "PeNeLoPe", group = "StarterBot")
//@Disabled
public class penelopemogszipties extends OpMode {

    // Declare OpMode members.
    private DcMotor leftFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor rightBackDrive = null;
    private DcMotorEx bigLauncher = null;
    private DcMotorEx smallLauncher = null;
    private DcMotor intake = null;
    private Servo pinServo = null;
    private IMU imu = null;


    /*
     * These two variables are used to control the velocity of the bigLauncher motor.
     * They are both in encoder ticks per second. The motors we use in the FIRST Tech Challenge
     * have encoders with a resolution of 28 ticks per revolution. We can convert this to RPM
     * by dividing the value by 28, to get to revolutions per second, before multiplying by 60
     * to get revolutions per minute.
     * We pass the target velocity variable to our motor to set the goal. We use the min velocity
     * in the launch() function to only boost the intake when the motor is spinning fast
     * enough to make a successful throw.
     */
    public final double INTAKE_SPEED = 0.100;
    public final double OUTTAKE_SPEED = 0.40;
    public final double LAUNCHER_SCALE = 0.47; // both launchers always run at this fraction of max
    public final double LAUNCHER_READY_FRACTION = 0.95;

    double bigLauncherMaxVelocity;
    double smallLauncherMaxVelocity;
    double bigLauncherTarget;
    double smallLauncherTarget;

    /*
     * pinServo: press CIRCLE and it swings 90 degrees left, then returns after 1.5 seconds.
     * On a standard 180-degree servo, 90 degrees = 0.5 of the 0-1 position range.
     * If your servo has a 300-degree range (e.g. goBILDA default), 90 degrees is about 0.3.
     * If it swings right instead of left, change PIN_LEFT to PIN_HOME + 0.5 (i.e. 1.0).
     */
    public final double PIN_HOME = 0.5;
    public final double PIN_LEFT = 0.0;
    public final double PIN_HOLD_SECONDS = 1.5;

    ElapsedTime pinTimer = new ElapsedTime();
    boolean pinOut = false;
    boolean lastCircle = false;

    /*
     * ======================== DRIVING SETTINGS (PS5 controller, gamepad1) ========================
     *
     *   LEFT STICK  up/down    = drive FORWARD / BACKWARD (straight only)
     *   LEFT STICK  left/right = TURN in place left / right (never drives forward while turning)
     *   RIGHT STICK left/right = STRAFE (slide sideways) left / right. Up/down on it does nothing.
     *   Clicking the sticks (L3 / R3) does nothing.
     *
     * STICK_DEADZONE: stick values smaller than this are ignored, so a stick that doesn't sit
     *                 perfectly at 0 won't make the robot creep.
     *
     * HEADING_HOLD:   when you are NOT turning, the robot uses the gyro (IMU) to keep facing the
     *                 same way. This is what stops the robot drifting/curving when you strafe or
     *                 drive straight.
     *                 >>> If the robot slowly SPINS by itself when you strafe or drive, change
     *                 >>> HEADING_HOLD_SIGN from 1.0 to -1.0. If that still doesn't fix it,
     *                 >>> set HEADING_HOLD to false.
     *
     * MOTOR TEST:     hold a D-PAD button to spin ONE wheel forward slowly, so you can check
     *                 each motor is plugged in / named right and spins the right way:
     *                   D-pad UP = front-left,  RIGHT = front-right,
     *                   DOWN = back-right,      LEFT = back-left
     *                 Every wheel should roll the robot FORWARD. If one rolls backward, flip its
     *                 setDirection(...) line in init(). If the wrong wheel spins, the names in
     *                 the Driver Station robot configuration are on the wrong ports.
     * =============================================================================================
     */
    public final double STICK_DEADZONE = 0.08;
    public final boolean HEADING_HOLD = true;
    public final double HEADING_HOLD_SIGN = 1.0;
    public final double HEADING_HOLD_GAIN = 0.02;   // how hard it corrects (power per degree off)
    public final double HEADING_HOLD_MAX = 0.3;     // max correction power
    public final double MOTOR_TEST_POWER = 0.3;

    double targetHeading = 0;



    /*
     * These four variables store the power we need to apply to the motors. In other cases, we may
     * choose to declare these variables inside the mecanumDrive() function, instead we declare them
     * here so that we can access them in our main loop for telemetry.
     */
    double leftFrontPower;
    double rightFrontPower;
    double leftBackPower;
    double rightBackPower;

    // Create a variable to set to the intake.
    double intakePower;

    /*
     * Code to run ONCE when the driver hits INIT
     */
    @Override
    public void init() {

        /*
         * Initialize the hardware variables. Note that the strings used here as parameters
         * to 'get' must correspond to the names assigned during the robot configuration
         * step.
         * changed names to our camel case convention
         */
        leftFrontDrive = hardwareMap.get(DcMotor.class, "frontLeftMotor"); //CH 0
        rightFrontDrive = hardwareMap.get(DcMotor.class, "frontRightMotor"); //CH 1
        leftBackDrive = hardwareMap.get(DcMotor.class, "backLeftMotor");//CH 2
        rightBackDrive = hardwareMap.get(DcMotor.class, "backRightMotor"); //CH 3
        intake = hardwareMap.get(DcMotor.class, "intake");//EH 0
        bigLauncher = hardwareMap.get(DcMotorEx.class, "bigLauncher"); //CH 1
        smallLauncher = hardwareMap.get(DcMotorEx.class, "smallLauncher"); //CH 1
        pinServo = hardwareMap.get(Servo.class, "pinServo"); //CH 0

        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
        imu.resetYaw();

        /*
         * To drive forward, most robots need the motor on one side to be reversed,
         * because the axles point in opposite directions. Pushing the left stick forward
         * MUST make robot go forward. So adjust these two lines based on your first test drive.
         * Note: The settings here assume direct drive on left and right wheels. Gear
         * Reduction or 90 Deg drives may require direction flips
         */
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        /*
         * Setting zeroPowerBehavior to BRAKE enables a "brake mode". This causes the motor to
         * slow down much faster when it is coasting. This creates a much more controllable
         * drivetrain. As the robot stops much quicker.
         */
        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);

        /*
         * Here we set our bigLauncher to the RUN_USING_ENCODER runmode.
         * If you notice that you have no control over the velocity of the motor, it just jumps
         * right to a number much higher than your set point, make sure that your encoders are plugged
         * into the port right beside the motor itself. And that the motors polarity is consistent
         * through any wiring.
         */

        bigLauncher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        bigLauncher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));

        smallLauncher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        smallLauncher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));

        bigLauncherMaxVelocity = bigLauncher.getMotorType().getAchieveableMaxTicksPerSecond();
        smallLauncherMaxVelocity = smallLauncher.getMotorType().getAchieveableMaxTicksPerSecond();

        /*
         * Put the pin servo in its home position.
         */
        pinServo.setPosition(PIN_HOME);

        /*
         * Tell the driver that initialization is complete.
         */
        telemetry.addData("Status", "Initialized");
    }

    /*
     * Code to run REPEATEDLY after the driver hits INIT, but before they hit START
     */
    @Override
    public void init_loop() {
    }

    /*
     * Code to run ONCE when the driver hits START
     */
    @Override
    public void start() {
    }

    /*
     * Code to run REPEATEDLY after the driver hits START but before they hit STOP
     */
    @Override
    public void loop() {
        // ============================== DRIVING ==============================
        // (see DRIVING SETTINGS at the top of the file for what each stick does)

        // ---- MOTOR TEST: hold a D-pad button to spin one wheel. Skips normal driving. ----
        if (gamepad1.dpad_up || gamepad1.dpad_right || gamepad1.dpad_down || gamepad1.dpad_left) {
            motorTest();
        } else {
            // Read the sticks. Pushing a stick UP gives a negative number, so we flip it.
            double forward = deadzone(-gamepad1.left_stick_y); // LEFT stick up/down    = forward/back
            double turn    = deadzone(gamepad1.left_stick_x);  // LEFT stick left/right = turn
            double strafe  = deadzone(gamepad1.right_stick_x); // RIGHT stick left/right = strafe

            // LEFT stick does ONE thing at a time: whichever way you push it more wins.
            // So turning never also drives forward, and driving never also turns.
            if (Math.abs(turn) > Math.abs(forward)) {
                forward = 0;   // turning only
            } else {
                turn = 0;      // driving only
            }

            // HEADING HOLD: when not turning, use the gyro to keep the robot pointed straight.
            if (turn != 0 || !HEADING_HOLD) {
                targetHeading = getHeading();        // remember where we're facing now
            } else if (forward != 0 || strafe != 0) {
                double error = angleWrap(getHeading() - targetHeading);
                turn = HEADING_HOLD_SIGN * error * HEADING_HOLD_GAIN;
                turn = Math.max(-HEADING_HOLD_MAX, Math.min(HEADING_HOLD_MAX, turn));
            } else {
                targetHeading = getHeading();        // sitting still: nothing to hold
            }

            mecanumDrive(forward, strafe, turn);
        }
        // ============================ END DRIVING ============================

        /*
         * Set the intake power variable to equal the right trigger, minus the left trigger.
         * Each trigger outputs a signal from 0-1, with 0 as fully released, and 1 fully depressed.
         * This gives us proportional control of the intake speed. The speed increases as we pull
         * the right trigger further. It's occasionally helpful to be able to reverse the intake,
         * so we also factor in the left trigger. If the left trigger is fully depressed,
         * the intakePower variable will be -1. If the right trigger is fully depressed, the variable
         * will be 1. If the driver pulls both triggers, the intake will remain off.
         * We use this technique (creating a variable, and setting it to our control inputs) to
         * allow us to avoid setting the same motors/servos power more than once per loop. That can
         * create erratic behavior.
         */
        intakePower = gamepad1.right_trigger * INTAKE_SPEED - gamepad1.left_trigger * OUTTAKE_SPEED;

        launch();
        pin();

        /*
         * Here we set our intake motor and servos to their intake power. The order of operations
         * here is important though. The gamepad triggers define the starting point for the intake
         * power variable in each loop of our code, but inside our launch function we also sometimes
         * change the intake power. So we need to give our launch function a chance to modify the
         * variable before we write it to our motor and servos.
         */

        intakePower = Math.max(-1.0, Math.min(1.0, intakePower));

        intake.setPower(intakePower);

        /*
         * Show motor powers on the Driver Station via telemetry.
         */
        telemetry.addData("Sticks RAW", "LX %.2f  LY %.2f  RX %.2f  RY %.2f",
                gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x, gamepad1.right_stick_y);
        telemetry.addData("Wheels", "LF %.2f  RF %.2f  LB %.2f  RB %.2f",
                leftFrontPower, rightFrontPower, leftBackPower, rightBackPower);
        telemetry.addData("Triggers", "left (%.2f), right (%.2f)", gamepad1.left_trigger, gamepad1.right_trigger);
        telemetry.addData("Big Launcher", "target %.0f, actual %.0f, max %.0f", bigLauncherTarget, bigLauncher.getVelocity(), bigLauncherMaxVelocity);
        telemetry.addData("Small Launcher", "target %.0f, actual %.0f, max %.0f", smallLauncherTarget, smallLauncher.getVelocity(), smallLauncherMaxVelocity);
        telemetry.addData("Pin Servo", pinOut ? "LEFT" : "HOME");
        telemetry.addData("Heading", "%.1f", getHeading());
    }

    /*
     * Code to run ONCE after the driver hits STOP
     */
    @Override
    public void stop() {
    }

    void mecanumDrive(double forward, double strafe, double rotate) {
        leftFrontPower = forward + strafe + rotate;
        rightFrontPower = forward - strafe - rotate;
        leftBackPower = forward - strafe + rotate;
        rightBackPower = forward + strafe - rotate;

        double max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
        max = Math.max(max, Math.abs(leftBackPower));
        max = Math.max(max, Math.abs(rightBackPower));

        if (max > 1.0) {
            leftFrontPower /= max;
            rightFrontPower /= max;
            leftBackPower /= max;
            rightBackPower /= max;
        }

        /*
         * Send calculated power to wheels
         */
        leftFrontDrive.setPower(leftFrontPower);
        rightFrontDrive.setPower(rightFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightBackDrive.setPower(rightBackPower);
    }

    // Ignore tiny stick movements so the robot doesn't creep.
    double deadzone(double value) {
        return Math.abs(value) < STICK_DEADZONE ? 0 : value;
    }

    // Keeps an angle between -180 and 180 degrees.
    double angleWrap(double degrees) {
        while (degrees > 180) degrees -= 360;
        while (degrees < -180) degrees += 360;
        return degrees;
    }

    // MOTOR TEST: hold a D-pad button to spin ONE wheel forward slowly.
    void motorTest() {
        leftFrontPower  = gamepad1.dpad_up    ? MOTOR_TEST_POWER : 0; // D-pad UP    = front-left
        rightFrontPower = gamepad1.dpad_right ? MOTOR_TEST_POWER : 0; // D-pad RIGHT = front-right
        rightBackPower  = gamepad1.dpad_down  ? MOTOR_TEST_POWER : 0; // D-pad DOWN  = back-right
        leftBackPower   = gamepad1.dpad_left  ? MOTOR_TEST_POWER : 0; // D-pad LEFT  = back-left

        leftFrontDrive.setPower(leftFrontPower);
        rightFrontDrive.setPower(rightFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightBackDrive.setPower(rightBackPower);
        targetHeading = getHeading();
    }

    void launch() {
        // Both launchers run at LAUNCHER_SCALE (75%) of max, never higher.
        // Big launcher: R1 or Triangle. Small launcher: L1 or Square.
        bigLauncherTarget = (gamepad1.y || gamepad1.right_bumper)
                ? bigLauncherMaxVelocity * LAUNCHER_SCALE : 0;
        smallLauncherTarget = (gamepad1.x || gamepad1.left_bumper)
                ? smallLauncherMaxVelocity * LAUNCHER_SCALE : 0;

        // Velocity control only (no full-power spin-up bursts).
        bigLauncher.setVelocity(bigLauncherTarget);
        smallLauncher.setVelocity(smallLauncherTarget);

        boolean bigReady = bigLauncherTarget > 0
                && Math.abs(bigLauncher.getVelocity()) > bigLauncherTarget * LAUNCHER_READY_FRACTION;
        boolean smallReady = smallLauncherTarget > 0
                && Math.abs(smallLauncher.getVelocity()) > smallLauncherTarget * LAUNCHER_READY_FRACTION;

        if (bigReady || smallReady) {
            intakePower += 0.5;
        }
    }

    void pin() {
        // Press CIRCLE: swing the pin 90 degrees left and start the timer.
        if (gamepad1.circle && !lastCircle && !pinOut) {
            pinServo.setPosition(PIN_LEFT);
            pinTimer.reset();
            pinOut = true;
        }
        lastCircle = gamepad1.circle;

        // After 1.5 seconds, bring it back home.
        if (pinOut && pinTimer.seconds() >= PIN_HOLD_SECONDS) {
            pinServo.setPosition(PIN_HOME);
            pinOut = false;
        }
    }

    double getHeading() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }
}
