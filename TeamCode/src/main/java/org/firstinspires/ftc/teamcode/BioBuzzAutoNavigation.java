
package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@Autonomous(name = "BioBuzz Auto Navigation", group = "BioBuzz")
public class BioBuzzAutoNavigation extends LinearOpMode {

    // ============================================================
    // DRIVE MOTORS
    // ============================================================

    private DcMotor leftFrontDrive;
    private DcMotor rightFrontDrive;
    private DcMotor leftBackDrive;
    private DcMotor rightBackDrive;

    // ============================================================
    // IMU
    // ============================================================

    private IMU imu;

    // ============================================================
    // LIMELIGHT
    // ============================================================

    private BioBuzzLimelight bioBuzzLimelight;

    // ============================================================
    // ENCODER CALIBRATION
    // ============================================================

    // TEMPORARY VALUE. Calibrate with the physical robot.
    private static final double TICKS_PER_INCH = 42.8;

    // ============================================================
    // PRESET ROBOT STARTING POSITION
    // ============================================================

    // Coordinate system:
    // 0 degrees   = East
    // 90 degrees  = North
    // 180 degrees = West
    // 270 degrees = South

    private static final double START_ROBOT_X = 0;
    private static final double START_ROBOT_Y = 0;
    private static final double START_ROBOT_HEADING = 0;

    // ============================================================
    // PRESET BALL POSITIONS
    // ============================================================

    private static final double BALL_1_X = 60;
    private static final double BALL_1_Y = 40;

    private static final double BALL_2_X = 100;
    private static final double BALL_2_Y = 80;

    private static final double BALL_3_X = 140;
    private static final double BALL_3_Y = 40;

    // ============================================================
    // HOOP POSITION
    // ============================================================

    private static final double HOOP_X = 180;
    private static final double HOOP_Y = 100;

    // ============================================================
    // PARKING POSITION
    // ============================================================

    private static final double PARKING_X = 40;
    private static final double PARKING_Y = 140;

    // ============================================================
    // INTERNAL ROBOT POSITION
    // ============================================================

    private double robotX;
    private double robotY;
    private double robotHeading;

    // ============================================================
    // MAIN AUTONOMOUS PROGRAM
    // ============================================================

    @Override
    public void runOpMode() {

        try {

            // ====================================================
            // CONNECT TO DRIVE MOTORS
            // ====================================================

            leftFrontDrive = hardwareMap.get(
                    DcMotor.class,
                    "frontLeftMotor"
            );

            rightFrontDrive = hardwareMap.get(
                    DcMotor.class,
                    "frontRightMotor"
            );

            leftBackDrive = hardwareMap.get(
                    DcMotor.class,
                    "backLeftMotor"
            );

            rightBackDrive = hardwareMap.get(
                    DcMotor.class,
                    "backRightMotor"
            );

            // ====================================================
            // MOTOR DIRECTIONS
            // ====================================================

            leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
            rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
            leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
            rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

            // ====================================================
            // BRAKE
            // ====================================================

            leftFrontDrive.setZeroPowerBehavior(
                    DcMotor.ZeroPowerBehavior.BRAKE
            );

            rightFrontDrive.setZeroPowerBehavior(
                    DcMotor.ZeroPowerBehavior.BRAKE
            );

            leftBackDrive.setZeroPowerBehavior(
                    DcMotor.ZeroPowerBehavior.BRAKE
            );

            rightBackDrive.setZeroPowerBehavior(
                    DcMotor.ZeroPowerBehavior.BRAKE
            );

            // ====================================================
            // ENCODERS
            // ====================================================

            resetEncoders();

            // ====================================================
            // IMU
            // ====================================================

            imu = hardwareMap.get(IMU.class, "imu");

            RevHubOrientationOnRobot orientationOnRobot =
                    new RevHubOrientationOnRobot(
                            RevHubOrientationOnRobot.LogoFacingDirection.UP,
                            RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                    );

            imu.initialize(new IMU.Parameters(orientationOnRobot));
            imu.resetYaw();

            // ====================================================
            // LIMELIGHT INITIALIZATION
            // ====================================================

            bioBuzzLimelight = new BioBuzzLimelight();

            bioBuzzLimelight.initialize(hardwareMap);

            // ====================================================
            // SET INITIAL POSITION
            // ====================================================

            robotX = START_ROBOT_X;
            robotY = START_ROBOT_Y;
            robotHeading = START_ROBOT_HEADING;

            // ====================================================
            // SHOW STARTING INFORMATION
            // ====================================================

            telemetry.addLine("BioBuzz Auto Navigation");
            telemetry.addLine("-----------------------");

            telemetry.addData("Starting X", robotX);
            telemetry.addData("Starting Y", robotY);
            telemetry.addData("Starting Heading", robotHeading);

            telemetry.addLine("");
            telemetry.addLine("Ball 1:");
            telemetry.addData("X", BALL_1_X);
            telemetry.addData("Y", BALL_1_Y);

            telemetry.addLine("");
            telemetry.addLine("Ball 2:");
            telemetry.addData("X", BALL_2_X);
            telemetry.addData("Y", BALL_2_Y);

            telemetry.addLine("");
            telemetry.addLine("Ball 3:");
            telemetry.addData("X", BALL_3_X);
            telemetry.addData("Y", BALL_3_Y);

            telemetry.addLine("");
            telemetry.addLine("Limelight initialized.");
            telemetry.addLine("Pipeline 0 will be selected.");
            telemetry.addLine("Waiting for START...");

            telemetry.update();

            // ====================================================
            // WAIT FOR START
            // ====================================================

            waitForStart();

            if (isStopRequested()) {
                return;
            }

            // ====================================================
            // START LIMELIGHT
            // ====================================================

            bioBuzzLimelight.start();

            telemetry.addLine("Limelight started.");
            telemetry.addLine("Using pipeline 0.");

            updateLimelightTelemetry();

            telemetry.update();

            // ====================================================
            // SINGLE BALL NAVIGATION TEST
            // ====================================================

            if (!navigateToPoint(6, 0, "Test Point")) {
                return;
            }

            stopDrive();

            telemetry.addLine("NAVIGATION TEST COMPLETE!");
            telemetry.update();

            // Continue displaying camera information.
            showLimelightForSeconds(3000);

            // ====================================================
            // FINISHED
            // ====================================================

            telemetry.addLine("");
            telemetry.addLine("======================");
            telemetry.addLine("AUTONOMOUS COMPLETE");
            telemetry.addLine("======================");

            telemetry.addData("Final X", robotX);
            telemetry.addData("Final Y", robotY);
            telemetry.addData("Final Heading", robotHeading);

            updateLimelightTelemetry();

            telemetry.update();

            showLimelightForSeconds(3000);

        } finally {

            // ====================================================
            // ALWAYS CLEAN UP MOTORS AND LIMELIGHT
            // ====================================================

            stopDrive();

            if (bioBuzzLimelight != null) {
                bioBuzzLimelight.stop();
            }
        }
    }

    // ============================================================
    // UPDATE LIMELIGHT TELEMETRY
    // ============================================================

    private void updateLimelightTelemetry() {

        if (bioBuzzLimelight != null) {
            bioBuzzLimelight.addTelemetry(telemetry);
        }
    }

    // ============================================================
    // DISPLAY LIMELIGHT INFORMATION FOR A SET TIME
    // ============================================================

    private void showLimelightForSeconds(long durationMs) {

        long startTime = System.currentTimeMillis();

        while (opModeIsActive()
                && System.currentTimeMillis() - startTime < durationMs) {

            telemetry.addLine("");
            telemetry.addLine("CAMERA MONITOR");

            updateLimelightTelemetry();

            telemetry.update();

            idle();
        }
    }

    // ============================================================
    // NAVIGATE TO A POINT USING BioBuzzNavigationMath
    // ============================================================

    private boolean navigateToPoint(
            double targetX,
            double targetY,
            String name
    ) {

        BioBuzzNavigationMath.MovementPlan plan =
                BioBuzzNavigationMath.createMovementPlan(
                        robotX,
                        robotY,
                        robotHeading,
                        targetX,
                        targetY
                );

        if (!validateMovementPlan(plan)) {

            stopDrive();

            telemetry.addLine("ERROR: Invalid movement plan!");
            telemetry.addLine("Navigation aborted.");

            updateLimelightTelemetry();

            telemetry.update();

            return false;
        }

        telemetry.addLine("");
        telemetry.addLine("======================");
        telemetry.addData("Destination", name);
        telemetry.addLine("======================");

        telemetry.addData("Starting X", plan.startX);
        telemetry.addData("Starting Y", plan.startY);
        telemetry.addData("Starting Heading", plan.startHeading);

        telemetry.addData("Target X", plan.targetX);
        telemetry.addData("Target Y", plan.targetY);

        telemetry.addData("Target Angle", plan.targetAngle);
        telemetry.addData("Turn Direction", plan.turnDirection);
        telemetry.addData("Turn Amount", plan.turnAmount);
        telemetry.addData("Distance", plan.distance);

        updateLimelightTelemetry();

        telemetry.update();

        sleep(500);

        // ========================================================
        // EXECUTE MOVEMENT ACTIONS
        // ========================================================

        for (BioBuzzNavigationMath.MovementAction action : plan.actions) {

            if (!opModeIsActive()) {
                stopDrive();
                return false;
            }

            switch (action.type) {

                case TURN_TO_HEADING:

                    if (!turnToHeading(action.value)) {

                        stopDrive();

                        telemetry.addLine(
                                "ROUTE STOPPED: Turn failed."
                        );

                        updateLimelightTelemetry();

                        telemetry.update();

                        return false;
                    }

                    break;

                case DRIVE_FORWARD:

                    if (!driveForward(action.value)) {

                        stopDrive();

                        telemetry.addLine(
                                "ROUTE STOPPED: Drive failed."
                        );

                        updateLimelightTelemetry();

                        telemetry.update();

                        return false;
                    }

                    break;

                case STOP:

                    stopDrive();
                    break;
            }
        }

        if (!opModeIsActive()) {
            stopDrive();
            return false;
        }

        // ========================================================
        // UPDATE ESTIMATED POSITION
        // ========================================================

        robotX = plan.targetX;
        robotY = plan.targetY;
        robotHeading = plan.targetAngle;

        stopDrive();

        telemetry.addLine("");
        telemetry.addData("Reached", name);
        telemetry.addData("New X", robotX);
        telemetry.addData("New Y", robotY);
        telemetry.addData("New Heading", robotHeading);

        updateLimelightTelemetry();

        telemetry.update();

        sleep(500);

        return opModeIsActive();
    }

    // ============================================================
    // VALIDATE MOVEMENT PLAN
    // ============================================================

    private boolean validateMovementPlan(
            BioBuzzNavigationMath.MovementPlan plan
    ) {

        if (plan == null) {
            return false;
        }

        if (Double.isNaN(plan.startX)
                || Double.isInfinite(plan.startX)
                || Double.isNaN(plan.startY)
                || Double.isInfinite(plan.startY)
                || Double.isNaN(plan.startHeading)
                || Double.isInfinite(plan.startHeading)
                || Double.isNaN(plan.targetX)
                || Double.isInfinite(plan.targetX)
                || Double.isNaN(plan.targetY)
                || Double.isInfinite(plan.targetY)
                || Double.isNaN(plan.targetAngle)
                || Double.isInfinite(plan.targetAngle)
                || Double.isNaN(plan.distance)
                || Double.isInfinite(plan.distance)) {

            return false;
        }

        if (plan.distance < 0) {
            return false;
        }

        if (plan.targetAngle < 0 || plan.targetAngle >= 360) {
            return false;
        }

        if (plan.actions == null || plan.actions.length != 3) {
            return false;
        }

        if (plan.actions[0] == null
                || plan.actions[0].type
                != BioBuzzNavigationMath.ActionType.TURN_TO_HEADING
                || Math.abs(
                        plan.actions[0].value - plan.targetAngle
                ) > 0.001) {

            return false;
        }

        if (plan.actions[1] == null
                || plan.actions[1].type
                != BioBuzzNavigationMath.ActionType.DRIVE_FORWARD
                || Math.abs(
                        plan.actions[1].value - plan.distance
                ) > 0.001) {

            return false;
        }

        if (plan.actions[2] == null
                || plan.actions[2].type
                != BioBuzzNavigationMath.ActionType.STOP) {

            return false;
        }

        return true;
    }

    // ============================================================
    // GET CURRENT IMU HEADING
    // ============================================================

    private double getCurrentHeading() {

        return imu
                .getRobotYawPitchRollAngles()
                .getYaw(AngleUnit.DEGREES);
    }

    // ============================================================
    // GET HEADING ERROR
    // ============================================================

    private double getHeadingError(double targetHeading) {

        double currentHeading = getCurrentHeading();
        double error = targetHeading - currentHeading;

        while (error > 180) {
            error -= 360;
        }

        while (error < -180) {
            error += 360;
        }

        return error;
    }

    // ============================================================
    // TURN TO HEADING
    // ============================================================

    private boolean turnToHeading(double targetHeading) {

        telemetry.addLine("");
        telemetry.addLine("TURNING");
        telemetry.addData("Target", targetHeading);

        updateLimelightTelemetry();

        telemetry.update();

        long turnStartTime = System.currentTimeMillis();

        boolean reachedTarget = false;

        while (opModeIsActive()
                && System.currentTimeMillis() - turnStartTime < 5000) {

            double error = getHeadingError(targetHeading);

            if (Math.abs(error) <= 2) {
                reachedTarget = true;
                break;
            }

            double turnPower = error * 0.01;

            turnPower = Math.max(
                    -0.5,
                    Math.min(0.5, turnPower)
            );

            leftFrontDrive.setPower(-turnPower);
            rightFrontDrive.setPower(turnPower);
            leftBackDrive.setPower(-turnPower);
            rightBackDrive.setPower(turnPower);

            telemetry.addData("Target Heading", targetHeading);
            telemetry.addData("Current Heading", getCurrentHeading());
            telemetry.addData("Error", error);
            telemetry.addData("Power", turnPower);

            updateLimelightTelemetry();

            telemetry.update();

            idle();
        }

        if (opModeIsActive()
                && Math.abs(getHeadingError(targetHeading)) <= 2) {

            reachedTarget = true;
        }

        if (!reachedTarget && opModeIsActive()) {

            telemetry.addLine("WARNING: Turn timed out!");

            updateLimelightTelemetry();

            telemetry.update();
        }

        stopDrive();

        return reachedTarget && opModeIsActive();
    }

    // ============================================================
    // DRIVE FORWARD
    // ============================================================

    private boolean driveForward(double distanceInches) {

        if (distanceInches <= 0.001) {
            stopDrive();
            return opModeIsActive();
        }

        resetEncoders();

        telemetry.addLine("");
        telemetry.addLine("DRIVING");
        telemetry.addData("Target Distance", distanceInches);

        updateLimelightTelemetry();

        telemetry.update();

        long driveStartTime = System.currentTimeMillis();

        boolean reachedTarget = false;

        while (opModeIsActive()
                && System.currentTimeMillis() - driveStartTime < 10000) {

            double distance = getDistanceTraveled();

            if (distance >= distanceInches) {
                reachedTarget = true;
                break;
            }

            double drivePower = 0.2;

            leftFrontDrive.setPower(drivePower);
            rightFrontDrive.setPower(drivePower);
            leftBackDrive.setPower(drivePower);
            rightBackDrive.setPower(drivePower);

            telemetry.addData("Target", distanceInches);
            telemetry.addData("Distance", distance);

            telemetry.addData(
                    "Time Remaining (ms)",
                    Math.max(
                            0,
                            10000 - (
                                    System.currentTimeMillis()
                                            - driveStartTime
                            )
                    )
            );

            updateLimelightTelemetry();

            telemetry.update();

            idle();
        }

        stopDrive();

        boolean success = reachedTarget && opModeIsActive();

        if (!success && opModeIsActive()) {

            telemetry.addLine("WARNING: Drive timed out!");

            updateLimelightTelemetry();

            telemetry.update();
        }

        return success;
    }

    // ============================================================
    // RESET ENCODERS
    // ============================================================

    private void resetEncoders() {

        leftFrontDrive.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER
        );

        rightFrontDrive.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER
        );

        leftBackDrive.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER
        );

        rightBackDrive.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER
        );

        leftFrontDrive.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );

        rightFrontDrive.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );

        leftBackDrive.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );

        rightBackDrive.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );
    }

    // ============================================================
    // GET AVERAGE ENCODER TICKS
    // ============================================================

    private double getAverageEncoderTicks() {

        double leftFront =
                Math.abs(leftFrontDrive.getCurrentPosition());

        double rightFront =
                Math.abs(rightFrontDrive.getCurrentPosition());

        double leftBack =
                Math.abs(leftBackDrive.getCurrentPosition());

        double rightBack =
                Math.abs(rightBackDrive.getCurrentPosition());

        return (
                leftFront
                        + rightFront
                        + leftBack
                        + rightBack
        ) / 4.0;
    }

    // ============================================================
    // GET DISTANCE TRAVELED
    // ============================================================

    private double getDistanceTraveled() {

        return getAverageEncoderTicks() / TICKS_PER_INCH;
    }

    // ============================================================
    // STOP DRIVE SAFELY
    // ============================================================

    private void stopDrive() {

        if (leftFrontDrive != null) {
            leftFrontDrive.setPower(0);
        }

        if (rightFrontDrive != null) {
            rightFrontDrive.setPower(0);
        }

        if (leftBackDrive != null) {
            leftBackDrive.setPower(0);
        }

        if (rightBackDrive != null) {
            rightBackDrive.setPower(0);
        }
    }
}
