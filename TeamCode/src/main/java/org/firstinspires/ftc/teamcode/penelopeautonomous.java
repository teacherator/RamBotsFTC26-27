package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

/*
 * #########################################################################################
 *  PeNeLoPe Autonomous - simple PARK
 * #########################################################################################
 *
 *  RIGHT NOW IT DOES THIS:
 *    1. Drives FORWARD  2 wheel rotations
 *    2. Waits 0.25 seconds
 *    3. Drives BACKWARD 2 wheel rotations
 *    4. Stops
 *
 *  HOW TO CHANGE IT:
 *    - To change HOW FAR / HOW FAST  -> change the numbers in the "TUNE THESE" box below.
 *    - To change WHICH WAY IT MOVES   -> scroll to the "PARK SECTION" inside runOpMode().
 *      Every move is ONE line. Delete the lines you don't want and copy/paste the
 *      example lines you do want (from the "MOVE MENU" box right above it).
 *
 *  You never need to touch anything below the "HELPER CODE - DO NOT EDIT" line.
 *
 *  Uses the wheel encoders, so the distance is the same every run.
 *  Motor names match the PeNeLoPe TeleOp (penelopemogszipties.java).
 * #########################################################################################
 */

@Autonomous(name = "PeNeLoPe Auto Park", group = "PeNeLoPe")
// "unused" warnings are expected: the strafe/turn moves and their numbers are only used when
// you copy a line from the MOVE MENU into the PARK SECTION.
@SuppressWarnings("unused")
public class penelopeautonomous extends LinearOpMode {

    // Drive motors
    private DcMotor leftFrontDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightBackDrive = null;

    /*
     * ======================== TUNE THESE DAN========================
     *
     * FORWARD_ROTATIONS  = how many wheel rotations to drive forward.
     * BACKWARD_ROTATIONS = how many wheel rotations to drive back.
     * STRAFE_ROTATIONS   = how many wheel rotations to slide sideways (only used if you
     *                      put a strafe line in the PARK SECTION).
     * TURN_ROTATIONS     = how many wheel rotations to spin in place (only used if you
     *                      put a turn line in the PARK SECTION). Test it to find 90 degrees.
     * DRIVE_SPEED        = motor power (0 to 1). Slower = more accurate.
     * PAUSE_MS           = how long to wait between moves (1000 = 1 second).
     *
     * TICKS_PER_ROTATION = encoder ticks for ONE full wheel rotation.
     *   goBILDA 5203 312 RPM motor  = 537.7
     *   goBILDA 5203 435 RPM motor  = 384.5
     *   goBILDA 5203 223 RPM motor  = 751.8
     *   Change this if your drive motors are different.
     * ==========================================================================
     */
    public static final double FORWARD_ROTATIONS = 2.0;
    public static final double BACKWARD_ROTATIONS = 2.0;
    public static final double STRAFE_ROTATIONS = 2.0;
    public static final double TURN_ROTATIONS = 1.0;
    public static final double DRIVE_SPEED = 0.4;
    public static final long PAUSE_MS = 250;
    public static final double TICKS_PER_ROTATION = 537.7;

    @Override
    public void runOpMode() {

        // ---------------------------- SETUP (INIT) - don't edit ----------------------------
        leftFrontDrive = hardwareMap.get(DcMotor.class, "frontLeftMotor");  // CH 0
        rightFrontDrive = hardwareMap.get(DcMotor.class, "frontRightMotor"); // CH 1
        leftBackDrive = hardwareMap.get(DcMotor.class, "backLeftMotor");     // CH 2
        rightBackDrive = hardwareMap.get(DcMotor.class, "backRightMotor");   // CH 3

        // Same directions as the TeleOp so "forward" means forward.
        // !!! If you ever flip a setDirection(...) line in the TeleOp (penelopemogszipties.java),
        // !!! flip the SAME line here too, or the auto will drive the wrong way.
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        setBrake();
        resetEncoders();

        telemetry.addData("Status", "Ready to PARK - press START");
        telemetry.update();

        waitForStart();
        // ---------------------------- END SETUP ----------------------------


        /*
         * =====================================================================================
         *  MOVE MENU  (these are examples - copy a line into the PARK SECTION to use it)
         * =====================================================================================
         *
         *   driveForward(FORWARD_ROTATIONS);    // drive straight FORWARD
         *   driveBackward(BACKWARD_ROTATIONS);  // drive straight BACKWARD
         *   strafeLeft(STRAFE_ROTATIONS);       // slide sideways LEFT  (no turning)
         *   strafeRight(STRAFE_ROTATIONS);      // slide sideways RIGHT (no turning)
         *   turnLeft(TURN_ROTATIONS);           // spin in place to the LEFT  (counter-clockwise)
         *   turnRight(TURN_ROTATIONS);          // spin in place to the RIGHT (clockwise)
         *   pause();                            // wait PAUSE_MS between moves
         *
         *  You can also type a number instead of the name, e.g.  driveForward(3.5);
         *
         *  EXAMPLES:
         *   Only drive forward then stop  -> DELETE the "PARK STEP 2" line (driveBackward).
         *   Only slide right then stop    -> DELETE both lines in the PARK SECTION and put:
         *                                        strafeRight(STRAFE_ROTATIONS);
         *   Forward, then slide left      -> DELETE the "PARK STEP 2" line and put:
         *                                        strafeLeft(STRAFE_ROTATIONS);
         *
         *  NOTE: a sideways (strafe) rotation moves the robot a little LESS distance than a
         *        forward rotation on mecanum wheels, so STRAFE_ROTATIONS may need to be bigger.
         * =====================================================================================
         */


        // #####################################################################################
        // ################################## PARK SECTION #####################################
        // ######## The robot does these lines in order, top to bottom. Edit ONLY here. ########
        // #####################################################################################

        // PARK STEP 1: drive FORWARD.   (delete this line to skip driving forward)
        driveForward(FORWARD_ROTATIONS);

        // short wait so the robot settles (delete this line to skip the wait)
        pause();

        // PARK STEP 2: drive BACKWARD.  (delete this line to skip driving back)
        driveBackward(BACKWARD_ROTATIONS);

        // #####################################################################################
        // ################################ END PARK SECTION ###################################
        // #####################################################################################


        stopMotors();
        telemetry.addData("Status", "PARK complete");
        telemetry.update();
    }


    // =========================================================================================
    // =========================================================================================
    //                              HELPER CODE - DO NOT EDIT
    //   These are the moves listed in the MOVE MENU. You don't need to change anything here.
    // =========================================================================================
    // =========================================================================================

    /** Drives straight FORWARD the given number of wheel rotations. */
    private void driveForward(double rotations) {
        moveWheels(rotations, rotations, rotations, rotations, "Driving FORWARD");
    }

    /** Drives straight BACKWARD the given number of wheel rotations. */
    private void driveBackward(double rotations) {
        moveWheels(-rotations, -rotations, -rotations, -rotations, "Driving BACKWARD");
    }

    /** Slides sideways LEFT (mecanum strafe) the given number of wheel rotations. */
    private void strafeLeft(double rotations) {
        moveWheels(-rotations, rotations, rotations, -rotations, "Strafing LEFT");
    }

    /** Slides sideways RIGHT (mecanum strafe) the given number of wheel rotations. */
    private void strafeRight(double rotations) {
        moveWheels(rotations, -rotations, -rotations, rotations, "Strafing RIGHT");
    }

    /** Spins in place to the LEFT (counter-clockwise) the given number of wheel rotations. */
    private void turnLeft(double rotations) {
        moveWheels(-rotations, rotations, -rotations, rotations, "Turning LEFT");
    }

    /** Spins in place to the RIGHT (clockwise) the given number of wheel rotations. */
    private void turnRight(double rotations) {
        moveWheels(rotations, -rotations, rotations, -rotations, "Turning RIGHT");
    }

    /** Waits PAUSE_MS milliseconds. */
    private void pause() {
        sleep(PAUSE_MS);
    }

    /*
     * Turns each wheel its own number of rotations (positive = that wheel rolls forward),
     * using the encoders, and waits until all four are done.
     */
    private void moveWheels(double lfRot, double rfRot, double lbRot, double rbRot, String label) {
        if (!opModeIsActive()) return;

        int lfTicks = (int) Math.round(lfRot * TICKS_PER_ROTATION);
        int rfTicks = (int) Math.round(rfRot * TICKS_PER_ROTATION);
        int lbTicks = (int) Math.round(lbRot * TICKS_PER_ROTATION);
        int rbTicks = (int) Math.round(rbRot * TICKS_PER_ROTATION);

        leftFrontDrive.setTargetPosition(leftFrontDrive.getCurrentPosition() + lfTicks);
        rightFrontDrive.setTargetPosition(rightFrontDrive.getCurrentPosition() + rfTicks);
        leftBackDrive.setTargetPosition(leftBackDrive.getCurrentPosition() + lbTicks);
        rightBackDrive.setTargetPosition(rightBackDrive.getCurrentPosition() + rbTicks);

        leftFrontDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        rightFrontDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        leftBackDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        rightBackDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        double power = Math.abs(DRIVE_SPEED);
        leftFrontDrive.setPower(power);
        rightFrontDrive.setPower(power);
        leftBackDrive.setPower(power);
        rightBackDrive.setPower(power);

        // Wait until every motor reaches its target (or the match is stopped).
        while (opModeIsActive()
                && (leftFrontDrive.isBusy() || rightFrontDrive.isBusy()
                || leftBackDrive.isBusy() || rightBackDrive.isBusy())) {
            telemetry.addData("Status", label);
            telemetry.addData("LF / RF", "%d / %d",
                    leftFrontDrive.getCurrentPosition(), rightFrontDrive.getCurrentPosition());
            telemetry.addData("LB / RB", "%d / %d",
                    leftBackDrive.getCurrentPosition(), rightBackDrive.getCurrentPosition());
            telemetry.update();
        }

        stopMotors();
    }

    private void stopMotors() {
        leftFrontDrive.setPower(0);
        rightFrontDrive.setPower(0);
        leftBackDrive.setPower(0);
        rightBackDrive.setPower(0);
    }

    private void resetEncoders() {
        leftFrontDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightFrontDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftBackDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightBackDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
    }

    private void setBrake() {
        leftFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }
}
