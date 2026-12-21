package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

//import com.google.blocks.ftcrobotcontroller.runtime.Limelight3AAccess;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;



/*
Description: Autonomous OpMode for the BioBuzz season.
Strafes based on selected alliance, spins up the launcher, feeds game elements, and stops.
 */

@Autonomous(name="Simple Auto One Lime", group="Use This")
public class BioBuzzAutoSimpleLime extends OpMode {
    final double FEED_TIME_SECONDS = 2.0;
    final double STOP_SPEED = 0.0;
    final double FULL_SPEED = 1.0;

    final double LAUNCHER_TARGET_VELOCITY = 1305;
    final double LAUNCHER_MIN_VELOCITY = 1265;

    final double ALIGN_KP = 0.02;
    final double ALIGN_DEADBAND_DEG = 1.0;
    final double ALIGN_MAX_TURN = 0.4;
    final double ALIGN_TIMEOUT_SECONDS = 5.0;

    final double PIPELINE_SETTLE_SECONDS = 0.3;
    final double BALL_STOP_TY = -12.0;        // tune: stop when pollen is this low in the image
    final double BALL_DRIVE_POWER = 0.3;
    final double BALL_PUSH_SECONDS = 0.6;     // drive a little further so the intake swallows it
    final double BALL_TIMEOUT_SECONDS = 6.0;
    final double BALL_CONFIDENCE_MIN = 0.6;

    private final ElapsedTime pipelineTimer = new ElapsedTime();
    private boolean ballReached = false;
    private Limelight3A limelight = null;
    static final int REDTAGS = 0;
    static final int BLUETAGS = 1;
    static final int BALL_PIPELINE =2;
    static final int RED_TAPE_PIPELINE = 3; // change to your real slot numbers
    static final int BLUE_TAPE_PIPELINE = 4;

    final double TAPE_SEARCH_SECONDS = 1.0;   // how long to look for tape before giving up
    final double TAPE_STOP_TY = -15.0;        // tune: stop when the tape is this low in the image
    final double PARK_DRIVE_POWER = 0.3;

    private boolean tapeSeen = false;
    final String POLLEN_CLASS = "pollen";     // must match the label your model uses
    private DcMotorEx launcherBig = null;
    private DcMotorEx launcherSmall = null;
    public DcMotor frontLeftMotor;
    public DcMotor frontRightMotor;
    public DcMotor backLeftMotor;
    public DcMotor backRightMotor;
    private DcMotor intake = null;

    double frontLeftPower = 0;
    double frontRightPower = 0;
    double backLeftPower = 0;
    double backRightPower = 0;

    double moveTime = 2.0;

    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime shootTimer = new ElapsedTime();

    private enum AutoState { ALIGN, SPIN_UP, SHOOT, DETECT_APRILTAG, GET_BALLS, CROSS_FIELD, MOVE_BACK, PARK, DONE }
    private AutoState autoState = AutoState.ALIGN;

    private enum Direction { LEFT, RIGHT, FORWARD, BACKWARD }
    private enum Alliance { RED, BLUE }

    private Alliance alliance = Alliance.RED;

    private boolean tagStillVisible = false;
    private int shotsFired = 0;

    final int MAX_SHOTS = 2;
    final double SETTLE_SECONDS = 0.25;
    final double INTAKE_DRIVE_SECONDS = 2.0;   // tune
    final double CROSS_FIELD_SECONDS = 1.5;    // tune

    @Override
    public void init() {
        launcherBig = hardwareMap.get(DcMotorEx.class, "launcherBig");
        launcherSmall = hardwareMap.get(DcMotorEx.class, "launcherSmall");
        frontLeftMotor = hardwareMap.get(DcMotor.class, "frontLeftMotor");
        frontRightMotor = hardwareMap.get(DcMotor.class, "frontRightMotor");
        backLeftMotor = hardwareMap.get(DcMotor.class, "backLeftMotor");
        backRightMotor = hardwareMap.get(DcMotor.class, "backRightMotor");
        intake = hardwareMap.get(DcMotor.class, "intake");

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(0);
        limelight.start();

        frontLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        frontRightMotor.setDirection(DcMotor.Direction.FORWARD);
        backLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        backRightMotor.setDirection(DcMotor.Direction.FORWARD);

        launcherSmall.setDirection(DcMotor.Direction.REVERSE);

        frontLeftMotor.setZeroPowerBehavior(BRAKE);
        frontRightMotor.setZeroPowerBehavior(BRAKE);
        backLeftMotor.setZeroPowerBehavior(BRAKE);
        backRightMotor.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);

        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void init_loop() {
        if (gamepad1.square) {
            alliance = Alliance.RED;
            limelight.pipelineSwitch(REDTAGS);
        } else if (gamepad1.circle) {
            alliance = Alliance.BLUE;
            limelight.pipelineSwitch(BLUETAGS);
        }

        telemetry.addData("Press square", "for RED Alliance - move right");
        telemetry.addData("Press circle", "for BLUE Alliance - move left");
        telemetry.addData("Selected Alliance", alliance);
    }

    @Override
    public void start() {
        timer.reset();

        autoState = AutoState.ALIGN;
    }

    @Override
    public void loop() {
        switch (autoState) {
            case ALIGN:
                LLResult llResult = limelight.getLatestResult();
                double tx;
                if (llResult != null && llResult.isValid()) {
                    for (LLResultTypes.FiducialResult tag: llResult.getFiducialResults()) {
                        telemetry.addData("Tag " + tag.getFiducialId(), "%f deg left/right",
                                tag.getTargetXDegrees());
                    }
                    tx = llResult.getTx();


                    telemetry.addData("Align tx", "%.2f", tx);

                    if (Math.abs(tx) <= ALIGN_DEADBAND_DEG) {
                        mecanum_drivetrain(0, 0, 0);
                        autoState = AutoState.SPIN_UP;
                    } else {
                        double turn = Math.max(-ALIGN_MAX_TURN, Math.min(ALIGN_MAX_TURN, -tx * ALIGN_KP));
                        mecanum_drivetrain(0, 0, turn);
                    }
                } else {
                    mecanum_drivetrain(0, 0, 0);
                    telemetry.addData("Align", "No target found");
                }

                if (timer.seconds() >= ALIGN_TIMEOUT_SECONDS) {
                    mecanum_drivetrain(0, 0, 0);
                    autoState = AutoState.SPIN_UP;
                }
                break;

            case SPIN_UP:
                launcherSmall.setVelocity(LAUNCHER_TARGET_VELOCITY);
                if (launcherSmall.getVelocity() >= LAUNCHER_MIN_VELOCITY) {
                    shootTimer.reset();
                    autoState = AutoState.SHOOT;
                }
                break;

            case SHOOT:
                intake.setPower(.75);
                if (shootTimer.seconds() >= FEED_TIME_SECONDS + 2.0) {
                    intake.setPower(STOP_SPEED);
                    launcherSmall.setVelocity(STOP_SPEED);
                    //shotsFired++;
                    shootTimer.reset();
                    autoState = AutoState.DETECT_APRILTAG;
                }
                break;

            case DETECT_APRILTAG:


                if (shootTimer.seconds() >= SETTLE_SECONDS) {
                    LLResult r = limelight.getLatestResult();
                    tagStillVisible = r != null && r.isValid()
                            && !r.getFiducialResults().isEmpty();

                    if (r != null && r.isValid())  {
                        //ANGLE TO THE TARGET
                        telemetry.addData ("tx (deg)", "%,2f", r.getTx());
                        telemetry.addData ("ty (deg)", "%,2f", r.getTy());
                    }


                    // Robot position on the field (needs a field map set up in the Limelight UI)
                    Pose3D botpose = r.getBotpose();
                    if (botpose != null) {
                        telemetry.addData("Botpose X (m)", "%.2f", botpose.getPosition().x);
                        telemetry.addData("Botpose Y (m)", "%.2f", botpose.getPosition().y);
                        telemetry.addData("Botpose Z (m)", "%.2f", botpose.getPosition().z);
                        telemetry.addData("Botpose Yaw (deg)", "%.1f",
                                botpose.getOrientation().getYaw(AngleUnit.DEGREES));
                    }

                    for (LLResultTypes.FiducialResult tag : r.getFiducialResults()) {
                        tagStillVisible = true;

                        // Tag position relative to the robot
                        Pose3D toRobot = tag.getTargetPoseRobotSpace();
                        telemetry.addData("Tag " + tag.getFiducialId(),
                                "tx %.1f  ty %.1f", tag.getTargetXDegrees(), tag.getTargetYDegrees());
                        telemetry.addData("Tag " + tag.getFiducialId() + " from robot (m)",
                                "x %.2f  y %.2f  z %.2f",
                                toRobot.getPosition().x,
                                toRobot.getPosition().y,
                                toRobot.getPosition().z);
                    }
                }

                telemetry.addData("Tag still visible", tagStillVisible);

                if (shotsFired >= MAX_SHOTS) {
                    mecanum_drivetrain(0, 0, 0);
                    limelight.pipelineSwitch(alliance == Alliance.RED ? RED_TAPE_PIPELINE : BLUE_TAPE_PIPELINE);
                    pipelineTimer.reset();
                    shootTimer.reset();
                    timer.reset();
                    tapeSeen = false;
                    autoState = AutoState.PARK;// this also might be wrong because it goes to look for parking (and I might want this on the else statement
                } else {
                    shootTimer.reset();
                    autoState = AutoState.GET_BALLS;
                }
                break;
            //we need to set the pipeline hear to look for pollen and then orient towards the pollen before or while moving
            case GET_BALLS:
                intake.setPower (1.0);
                move (Direction.FORWARD);
                if (shootTimer.seconds() >= INTAKE_DRIVE_SECONDS){
                    intake.setPower(STOP_SPEED);
                    mecanum_drivetrain (0, 0, 0);
                    shootTimer.reset();
                    timer.reset();
                    if (tagStillVisible) {
                        autoState = AutoState.ALIGN;
                    } else {
                        autoState = AutoState.CROSS_FIELD;
                    }
                }
                break;

            case CROSS_FIELD:
                //not sure about this. is it meant to cross to the other hive to shoot?
                //flip LEFT?RIGHT if it goes the wrong way for your field
                move (alliance == Alliance.RED ? Direction.LEFT : Direction.RIGHT); //idk if this whole case is correct
                if (shootTimer.seconds() >= CROSS_FIELD_SECONDS) {
                    mecanum_drivetrain (0, 0, 0);
                    timer.reset();
                    autoState = AutoState.ALIGN;
                }
                break;

            /*case MOVE_BACK:
                if (alliance == Alliance.RED) {
                    move(Direction.LEFT);
                } else {
                    move(Direction.RIGHT);
                }
                if (shootTimer.seconds() >= moveTime - 0.3) {
                    timer.reset();
                    autoState = AutoState.PARK;
                }
                break;
*/
            case PARK:
                // give the camera a moment to start the new pipeline
                if (pipelineTimer.seconds() < PIPELINE_SETTLE_SECONDS){
                    mecanum_drivetrain(0, 0, 0);
                    break;
                }

                LLResult tr = limelight.getLatestResult();
                LLResultTypes.ColorResult tape = null;

                if (tr != null && tr.isValid()) {
                    for (LLResultTypes.ColorResult c : tr.getColorResults()) {
                        if (tape == null || c.getTargetArea()>tape.getTargetArea()) {
                            tape = c;
                        }
                    }
                }

                if (tape !=null) {
                    tapeSeen = true;
                    double tapeTx = tape.getTargetXDegrees();
                    double tapeTy = tape.getTargetYDegrees();

                    telemetry.addData("Tape tx", "%.2f", tapeTx);
                    telemetry.addData("Tape ty", "%.2f", tapeTy);

                    if (tapeTy <= TAPE_STOP_TY) {
                        mecanum_drivetrain(0, 0, 0);
                        autoState = AutoState.DONE;
                    } else {
                        double turn = Math.max(-ALIGN_MAX_TURN, Math.min(ALIGN_MAX_TURN, -tapeTx * ALIGN_KP));
                        mecanum_drivetrain(PARK_DRIVE_POWER, 0, turn);
                    }
                } else if (tapeSeen) {
                    // we were driving at the tape and it dropped out of view which means we got to park
                    mecanum_drivetrain(0, 0, 0);
                    autoState = AutoState.DONE;
                }else if (timer.seconds() >= TAPE_SEARCH_SECONDS) {
                    mecanum_drivetrain(0, 0, 0);
                    autoState = AutoState.DONE;
                } else {
                    mecanum_drivetrain(0, 0, 0);
                    telemetry.addData("Park", "looking for tape...");

                }
                break;

                /*telemetry.addData("Got to Park", "got to park");
                if (shootTimer.seconds() >= moveTime - 1.0 && alliance == Alliance.RED) {
                    move(Direction.BACKWARD);
                } else {
                    move(Direction.RIGHT);
                }
                timer.reset();
                if (shootTimer.seconds() >= moveTime - 1.0 && alliance == Alliance.RED) {
                    move(Direction.LEFT);
                }
                autoState = AutoState.DONE;
                break;
*/
            case DONE:
                mecanum_drivetrain(0, 0, 0);
                limelight.stop();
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

        frontLeftMotor.setPower(frontLeftPower);
        frontRightMotor.setPower(frontRightPower);
        backLeftMotor.setPower(backLeftPower);
        backRightMotor.setPower(backRightPower);
    }

    private void move(Direction direction) {
        switch (direction) {
            case LEFT:
                mecanum_drivetrain(0, 0.5, 0);
                break;
            case RIGHT:
                mecanum_drivetrain(0, -0.5, 0);
                break;
            case FORWARD:
                mecanum_drivetrain(0.5, 0, 0);
                break;
            case BACKWARD:
                mecanum_drivetrain(-0.5, 0, 0);
                break;
        }
    }

    public void general_telemetry() {
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Auto State", autoState);
        telemetry.addData("Timer (s)", "%.2f", timer.seconds());
        telemetry.addData("Motors", "FL: %.2f, FR: %.2f, BL: %.2f, BR: %.2f",
                frontLeftPower, frontRightPower, backLeftPower, backRightPower);
    }
}
