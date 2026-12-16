package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import java.util.List;

@TeleOp(name = "Limelight Basic Test", group = "Vision")
public class LimelightBasicTest extends LinearOpMode {
    private Limelight3A limelight;

    private static final double TURN_KP = 0.02;
    private static final double DEADBAND_DEG = 1.0;
    private static final double MAX_TURN = 0.5;

    public DcMotor frontLeftMotor;
    public DcMotor frontRightMotor;
    public DcMotor backLeftMotor;
    public DcMotor backRightMotor;

    @Override
    public void runOpMode() throws InterruptedException {
        // Initialize from Robot Config (must match device name, e.g., "limelight")
        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        frontLeftMotor  = hardwareMap.get(DcMotor.class, "leftFront");
        backLeftMotor   = hardwareMap.get(DcMotor.class, "leftBack");
        frontRightMotor = hardwareMap.get(DcMotor.class, "rightFront");
        backRightMotor  = hardwareMap.get(DcMotor.class, "rightBack");

        frontLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        frontRightMotor.setDirection(DcMotor.Direction.FORWARD);
        backRightMotor.setDirection(DcMotor.Direction.FORWARD);

        // set pipeline (0-9) and start polling
        limelight.setPollRateHz(100); // how often to ask the camera for data
        limelight.pipelineSwitch(0); // choose what pipeline to use
        limelight.start(); // begin polling

        telemetry.addLine("Limelight Ready");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            LLResult result = limelight.getLatestResult();
            boolean hasTarget = result != null && result.isValid();
            double turnCmd = 0;

            if (result != null && result.isValid()) {
                double tx = result.getTx(); // Horizontal offset (degrees)
                double ty = result.getTy(); // Vertical offset (degrees)
                double ta = result.getTa(); // Target area (0% - 100%)

                telemetry.addData("Target Found", true);
                telemetry.addData("tx (deg)", "%.2f", tx);
                telemetry.addData("ty (deg)", "%.2f", ty);
                telemetry.addData("ta (deg)", "%.2f", ta);
                telemetry.addData("Latency (ms)", "%.1f", result.getTargetingLatency());

                List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
                for (LLResultTypes.FiducialResult tag : tags) {
                    telemetry.addData("Tag" + tag.getFiducialId(), "x=%.2f, y=%.2f", tag.getTargetXDegrees(),
                            tag.getTargetYDegrees());
                }
                // Hold A to auto-align (turn until tx is near 0)
                if (gamepad1.a && Math.abs(tx) > DEADBAND_DEG) {
                    turnCmd = clip(-tx * TURN_KP, -MAX_TURN, MAX_TURN);
                }
            } else {
                telemetry.addData("Target Found", false);
            }

            // --- Drive (mecanum) ---
            double y  = -gamepad1.left_stick_y;
            double x  = gamepad1.left_stick_x * 1.1;
            double rx = (gamepad1.a && hasTarget) ? turnCmd : gamepad1.right_stick_x;

            double denom = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
            frontLeftMotor.setPower((y + x + rx) / denom);
            backLeftMotor.setPower((y - x + rx) / denom);
            frontRightMotor.setPower((y - x - rx) / denom);
            backRightMotor.setPower((y + x - rx) / denom);

            telemetry.update();
        }
        limelight.stop();
    }

    private static double clip(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }
}
