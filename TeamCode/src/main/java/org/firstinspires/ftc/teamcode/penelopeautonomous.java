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
 *    1. Drives FORWARD 1.5 inches
 *    2. Stops
 *
 *  HOW TO CHANGE IT:
 *    - To change HOW FAR / HOW FAST  -> change the numbers in the "TUNE THESE" box below.
 *    - To change WHICH WAY IT MOVES   -> scroll to the "PARK SECTION" inside runOpMode().
 *      Every move is ONE line. Delete the lines you don't want and copy/paste the
 *      example lines you do want (from the "MOVE MENU" box right above it).
 *
 *  You never need to touch anything below the "HELPER CODE - DO NOT EDIT" line.
 *
 *  HOW IT MEASURES DISTANCE: only the FRONT-LEFT motor has an encoder cable plugged in.
 *  All 4 wheels get power, and the robot stops when the FRONT-LEFT wheel has turned enough.
 *  (Before, it waited for all 4 encoders - the 3 unplugged ones never "arrived", so the robot
 *   kept driving way too far.)  See SAFETY STOPS below: a move can never run long.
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
     * FORWARD_INCHES     = how many INCHES to drive forward (this is what the park uses now).
     * INCHES_PER_ROTATION = how far the robot rolls in ONE wheel rotation.
     *                      goBILDA 104 mm mecanum = 12.9 in,  96 mm = 11.9 in.
     *                      If 3 inches comes out wrong, measure and fix this number.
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
    public static final double FORWARD_INCHES = 1.5;
    public static final double INCHES_PER_ROTATION = 12.9;
    public static final double FORWARD_ROTATIONS = 2.0;
    public static final double BACKWARD_ROTATIONS = 2.0;
    public static final double STRAFE_ROTATIONS = 2.0;
    public static final double TURN_ROTATIONS = 1.0;
    public static final double DRIVE_SPEED = 0.4;
    public static final long PAUSE_MS = 250;
    public static final double TICKS_PER_ROTATION = 537.7;
    // SAFETY STOPS (so it can never drive/spin for long):
    //   MOVE_TIMEOUT_S        = a move can last at most this long, NO MATTER WHAT. Short moves get even
    //                           less: 0.4 s + 1 s per wheel rotation (3 inches -> about 0.6 s).
    //   ENCODER_CHECK_S       = if the front-left encoder hasn't counted ENCODER_MIN_TICKS by this time,
    //                           the encoder isn't working -> stop right away and say so on the screen.
    public static final double MOVE_TIMEOUT_S = 2.0;
    public static final double ENCODER_CHECK_S = 0.3;
    public static final int ENCODER_MIN_TICKS = 10;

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
        // ALL FOUR FLIPPED (Dec 2026) to match the TeleOp.
        leftFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        rightFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotor.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotor.Direction.REVERSE);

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

        // PARK: drive FORWARD 1.5 inches, then stop. That's it.
        //   (change the distance with FORWARD_INCHES in the "TUNE THESE" box)
        driveForward(FORWARD_INCHES / INCHES_PER_ROTATION);

        // #####################################################################################
        // ################################ END PARK SECTION ###################################
        // #####################################################################################


        stopMotors();

        // ---- RESULTS SCREEN: stays on the Driver Station until you press STOP ----
        // Encoders that read 0 are not plugged in (only front-left is expected to count).
        while (opModeIsActive()) {
            telemetry.addData("Status", "PARK finished");
            telemetry.addData("Why it stopped", stopReason);
            telemetry.addData("Encoders", "LF %d  RF %d  LB %d  RB %d",
                    leftFrontDrive.getCurrentPosition(), rightFrontDrive.getCurrentPosition(),
                    leftBackDrive.getCurrentPosition(), rightBackDrive.getCurrentPosition());
            telemetry.addData("If it SPUN", "a wheel is going the wrong way - run the D-pad motor test in TeleOp");
            telemetry.update();
            sleep(100);
        }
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
     * Gives each wheel power in the direction it needs (+ = that wheel rolls forward),
     * then stops when the FRONT-LEFT encoder (the only one plugged in) has turned enough.
     * All four numbers are the same size, so front-left's distance = every wheel's distance.
     */
    private void moveWheels(double lfRot, double rfRot, double lbRot, double rbRot, String label) {
        if (!opModeIsActive()) return;

        int targetTicks = (int) Math.round(Math.abs(lfRot) * TICKS_PER_ROTATION);
        int startPos = leftFrontDrive.getCurrentPosition();

        double p = Math.abs(DRIVE_SPEED);
        leftFrontDrive.setPower(Math.signum(lfRot) * p);
        rightFrontDrive.setPower(Math.signum(rfRot) * p);
        leftBackDrive.setPower(Math.signum(lbRot) * p);
        rightBackDrive.setPower(Math.signum(rbRot) * p);

        // Time limit for THIS move: short moves get a short limit.
        double limit = Math.min(MOVE_TIMEOUT_S, 0.4 + Math.abs(lfRot) * 1.0);

        long startMs = System.currentTimeMillis();
        while (opModeIsActive()) {
            int traveled = Math.abs(leftFrontDrive.getCurrentPosition() - startPos);
            double seconds = (System.currentTimeMillis() - startMs) / 1000.0;

            if (traveled >= targetTicks) {                 // normal finish
                stopReason = "reached target";
                break;
            }
            if (seconds >= ENCODER_CHECK_S && traveled < ENCODER_MIN_TICKS) {
                stopReason = "STOPPED: front-left ENCODER NOT COUNTING (cable unplugged or wrong port?)";
                break;
            }
            if (seconds >= limit) {
                stopReason = String.format("STOPPED: time limit %.1f s (only %d of %d ticks)",
                        limit, traveled, targetTicks);
                break;
            }

            telemetry.addData("Status", label);
            telemetry.addData("Front-left encoder", "%d / %d ticks", traveled, targetTicks);
            telemetry.addData("Time", "%.2f s (limit %.2f)", seconds, limit);
            telemetry.update();
        }

        stopMotors();
    }

    String stopReason = "not started";

    private void stopMotors() {
        leftFrontDrive.setPower(0);
        rightFrontDrive.setPower(0);
        leftBackDrive.setPower(0);
        rightBackDrive.setPower(0);
    }

    private void resetEncoders() {
        // Plain power mode on all four (no RUN_TO_POSITION - the unplugged encoders broke it).
        leftFrontDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftFrontDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightFrontDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftBackDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightBackDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    private void setBrake() {
        leftFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }
}
