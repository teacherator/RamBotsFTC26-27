package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
Description: Autonomous OpMode for the Decode season.
Strafes based on selected alliance, spins up the launcher, feeds game elements, and stops.
 */

@Autonomous(name="Simple Auto One", group="Use This")
public class BioBuzzAutoSimple extends OpMode {
    final double FEED_TIME_SECONDS = 2.0;
    final double STOP_SPEED = 0.0;
    final double FULL_SPEED = 1.0;

    final double LAUNCHER_TARGET_VELOCITY = 1305;//was 1300
    final double LAUNCHER_MIN_VELOCITY = 1265;//was 1250

    private DcMotorEx launcherBig = null;
    private DcMotorEx launcherSmall = null;
    public DcMotor frontLeftMotor;
    public DcMotor frontRightMotor;
    public DcMotor backLeftMotor;
    public DcMotor backRightMotor;
    private DcMotor intake = null;
/*
    private CRServo leftFeeder = null;
    private CRServo rightFeeder = null;
*/
    double frontLeftPower = 0;
    double frontRightPower = 0;
    double backLeftPower = 0;
    double backRightPower = 0;

    double moveTime = 2.0; // seconds - parking moving to the shooter area and then returning for the same time back and forth

    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime shootTimer = new ElapsedTime();

    private enum AutoState  { SPIN_UP, SHOOT, MOVE_BACK, PARK, DONE } //took out move
    private AutoState autoState = AutoState.SPIN_UP;

    private enum Direction { LEFT, RIGHT, FORWARD, BACKWARD }
    private enum Alliance { RED, BLUE }


    private Alliance alliance = Alliance.RED;

    @Override
    public void init() {
        launcherBig = hardwareMap.get(DcMotorEx.class, "launcherBig");
        launcherSmall = hardwareMap.get(DcMotorEx.class, "launcherSmall");
        frontLeftMotor = hardwareMap.get(DcMotor.class, "frontLeftMotor");
        frontRightMotor = hardwareMap.get(DcMotor.class, "frontRightMotor");
        backLeftMotor = hardwareMap.get(DcMotor.class, "backLeftMotor");
        backRightMotor = hardwareMap.get(DcMotor.class, "backRightMotor");
        intake = hardwareMap.get(DcMotor.class, "intake");//EH 0

        // frontRightMotor.setDirection(DcMotor.Direction.REVERSE);
      //  backRightMotor.setDirection(DcMotor.Direction.REVERSE);

        frontLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        frontRightMotor.setDirection(DcMotor.Direction.FORWARD);
        backLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        backRightMotor.setDirection(DcMotor.Direction.FORWARD);


        // launcherBig.setDirection(DcMotor.Direction.REVERSE);
        launcherSmall.setDirection(DcMotor.Direction.REVERSE);

        frontLeftMotor.setZeroPowerBehavior(BRAKE);
        frontRightMotor.setZeroPowerBehavior(BRAKE);
        backLeftMotor.setZeroPowerBehavior(BRAKE);
        backRightMotor.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);
        /*
        launcher.setZeroPowerBehavior(BRAKE);

        leftFeeder = hardwareMap.get(CRServo.class, "left_feeder");
        rightFeeder = hardwareMap.get(CRServo.class, "right_feeder");

        leftFeeder.setDirection(DcMotorSimple.Direction.REVERSE);
        leftFeeder.setPower(STOP_SPEED);
        rightFeeder.setPower(STOP_SPEED);
*/
        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void init_loop() {
        if (gamepad1.square) {
            alliance = Alliance.RED;
        } else if (gamepad1.circle) {
            alliance = Alliance.BLUE;
        }

        telemetry.addData("Press square", "for RED Alliance - move right");
        telemetry.addData("Press circle", "for BLUE Alliance - move left");
        telemetry.addData("Selected Alliance", alliance);
    }

    @Override
    public void start() {
        timer.reset();
        autoState = AutoState.SPIN_UP;
    }

    @Override
    public void loop() {
        switch (autoState) {
            /*case MOVE:
                // Move based on selected alliance (RED = Strafe Left, BLUE = Strafe Right)
                if (alliance == Alliance.RED && timer.seconds()<moveTime) {
                    //move(Direction.LEFT);
                    move(Direction.RIGHT);
                } else if (alliance == Alliance.BLUE && timer.seconds()<moveTime) {
                    //move(Direction.RIGHT);
                    move(Direction.LEFT);
                }

                if (timer.seconds() >= moveTime+0.1) {
                    mecanum_drivetrain(0, 0, 0); // Stop robot drivetrain
                   // move(Direction.BACKWARD);
                    autoState = AutoState.SPIN_UP;
                }
                if (timer.seconds() >= moveTime+2) {
                    move(Direction.BACKWARD);

                }
                if (timer.seconds() >= moveTime+5) {
                    mecanum_drivetrain(0, 0, 0); // Stop robot drivetrain
                    autoState = AutoState.DONE;
                }
                break;
*/
            case SPIN_UP:
                /*if (timer.seconds()<= moveTime) {
                    move(Direction.FORWARD);
                }*/
                launcherSmall.setVelocity(LAUNCHER_TARGET_VELOCITY);
                if (launcherSmall.getVelocity() >= LAUNCHER_MIN_VELOCITY) {
                    shootTimer.reset();
                    autoState = AutoState.SHOOT;
                }
                break;

            case SHOOT:
                //leftFeeder.setPower(FULL_SPEED);
                //rightFeeder.setPower(FULL_SPEED);
                intake.setPower(.75);
                if (shootTimer.seconds() >= FEED_TIME_SECONDS + 2.0) {
                    //leftFeeder.setPower(STOP_SPEED);
                    //rightFeeder.setPower(STOP_SPEED);
                    intake.setPower(STOP_SPEED);
                    launcherSmall.setVelocity(STOP_SPEED);
                    shootTimer.reset();
                    autoState = AutoState.MOVE_BACK;
                }
                break;

            case MOVE_BACK:
                if (alliance == Alliance.RED) {
                    move(Direction.LEFT);
                } else {
                    move(Direction.RIGHT);
                }
                if (shootTimer.seconds() >= moveTime-0.3) {//changed from 0.3 // second time changed back to 0.3
                    timer.reset();
                   // move(Direction.FORWARD);
                    autoState = AutoState.PARK;
                }
                break;
            case PARK:
                telemetry.addData("Got to Park", "got to park");
                if (shootTimer.seconds() >= moveTime - 1.0 && alliance == Alliance.RED) {
                    move(Direction.BACKWARD);
                } else {
                    move(Direction.RIGHT);
                    //if (shootTimer.seconds() >= moveTime- 0.25) { // might need to play around with this because the movetime to park is different
                    //move(Direction.FORWARD);
                }
                timer.reset();
                if (shootTimer.seconds() >= moveTime - 1.0 && alliance == Alliance.RED) {
                    move(Direction.LEFT);
                }
                    //}
                    autoState = AutoState.DONE;
                    break;
//this is a comment so i can push
            case DONE:
                mecanum_drivetrain(0, 0, 0);
                /*launcher.setVelocity(STOP_SPEED);
                leftFeeder.setPower(STOP_SPEED);
                rightFeeder.setPower(STOP_SPEED);*/
                break;
        }

        general_telemetry();
    }

    public void mecanum_drivetrain(double forward, double strafe, double rotate) {

        frontLeftPower = forward + strafe + rotate;
        frontRightPower = forward - strafe - rotate;
        backLeftPower = forward - strafe + rotate;
        backRightPower = forward + strafe - rotate;

        double max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
        max = Math.max(max, Math.abs(backLeftPower));
        max = Math.max(max, Math.abs(backRightPower));

        if (max > 1.0) {
            frontLeftPower /= max;
            frontRightPower /= max;
            backLeftPower /= max;
            backRightPower /= max;
        }

        /*
         * Send calculated power to wheels
         */
        frontLeftMotor.setPower(frontLeftPower);
        frontRightMotor.setPower(frontRightPower);
        backLeftMotor.setPower(backLeftPower);
        backRightMotor.setPower(backRightPower);

       /* double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(r), 1);

        frontLeftPower = (y + x + r) / denominator;
        frontRightPower = (y - x - r) / denominator;
        backLeftPower = (y - x + r) / denominator;
        backRightPower = (y + x - r) / denominator;

        frontLeftMotor.setPower(frontLeftPower);
        frontRightMotor.setPower(frontRightPower);
        backLeftMotor.setPower(backLeftPower);
        backRightMotor.setPower(backRightPower);*/
    }

    private void move(Direction direction) {
        switch (direction) {
            case LEFT:
                mecanum_drivetrain(0, 0.5, 0); // strafe left
                break;
            case RIGHT:
                mecanum_drivetrain(0, -0.5, 0); // strafe right
                break;
            case FORWARD:
                mecanum_drivetrain(0.5, 0, 0); // move forward
                break;
            case BACKWARD:
                mecanum_drivetrain(-0.5, 0, 0); // move backward
                break;
        }
    }

    public void general_telemetry() {
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Auto State", autoState);
        telemetry.addData("Timer (s)", "%.2f", timer.seconds());
        //telemetry.addData("Launcher Speed", launcher.getVelocity());
        telemetry.addData("Motors", "FL: %.2f, FR: %.2f, BL: %.2f, BR: %.2f",
                frontLeftPower, frontRightPower, backLeftPower, backRightPower);
    }
}
