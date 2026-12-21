
package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.List;

public class BioBuzzLimelight {

    // ============================================================
    // PIPELINE SETTINGS
    // ============================================================

    public static final int PIPELINE_0 = 0;
    public static final int PIPELINE_1 = 1;

    private static final String LIMELIGHT_NAME = "limelight";

    // Reject old camera results.
    private static final long MAX_RESULT_AGE_MS = 250;

    private Limelight3A limelight;

    private boolean initialized = false;
    private boolean started = false;

    // ============================================================
    // ROBOT POSITION DATA
    // ============================================================

    public static class RobotPose {

        public final double x;
        public final double y;
        public final double heading;

        public RobotPose(double x, double y, double heading) {
            this.x = x;
            this.y = y;
            this.heading = heading;
        }
    }

    // ============================================================
    // INITIALIZE LIMELIGHT
    // ============================================================

    public void initialize(HardwareMap hardwareMap) {

        limelight = hardwareMap.get(
                Limelight3A.class,
                LIMELIGHT_NAME
        );

        limelight.setPollRateHz(100);

        initialized = true;
    }

    // ============================================================
    // START CAMERA
    // ============================================================

    public void start() {

        if (!initialized) {
            throw new IllegalStateException(
                    "Limelight must be initialized first."
            );
        }

        limelight.pipelineSwitch(PIPELINE_0);
        limelight.start();

        started = true;
    }

    // ============================================================
    // SWITCH PIPELINES
    // ============================================================

    public boolean switchPipeline(int pipeline) {

        if (!started) {
            return false;
        }

        if (pipeline != PIPELINE_0 && pipeline != PIPELINE_1) {
            return false;
        }

        limelight.pipelineSwitch(pipeline);

        return true;
    }

    // ============================================================
    // GET LATEST CAMERA RESULT
    // ============================================================

    public LLResult getLatestResult() {

        if (!started) {
            return null;
        }

        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()) {
            return null;
        }

        if (result.getStaleness() > MAX_RESULT_AGE_MS) {
            return null;
        }

        return result;
    }

    // ============================================================
    // CHECK FOR APRILTAG
    // ============================================================

    public boolean hasAprilTag() {

        LLResult result = getLatestResult();

        if (result == null) {
            return false;
        }

        List<LLResultTypes.FiducialResult> tags =
                result.getFiducialResults();

        return tags != null && !tags.isEmpty();
    }

    // ============================================================
    // GET ROBOT FIELD POSITION
    // ============================================================

    public RobotPose getRobotPose() {

        LLResult result = getLatestResult();

        if (result == null) {
            return null;
        }

        Pose3D pose = result.getBotpose();

        if (pose == null) {
            return null;
        }

        Position position = pose.getPosition();

        double xInches = DistanceUnit.INCH.fromUnit(
                position.unit,
                position.x
        );

        double yInches = DistanceUnit.INCH.fromUnit(
                position.unit,
                position.y
        );

        double heading = pose.getOrientation().getYaw(
                AngleUnit.DEGREES
        );

        heading = normalizeHeading(heading);

        if (!isFinite(xInches)
                || !isFinite(yInches)
                || !isFinite(heading)) {
            return null;
        }

        return new RobotPose(
                xInches,
                yInches,
                heading
        );
    }

    // ============================================================
    // GET HORIZONTAL TARGET ANGLE
    // ============================================================

    public Double getTargetAngleX() {

        LLResult result = getLatestResult();

        if (result == null || !hasAprilTag()) {
            return null;
        }

        return result.getTx();
    }

    // ============================================================
    // GET DETECTED APRILTAG IDS
    // ============================================================

    public int[] getDetectedAprilTagIds() {

        LLResult result = getLatestResult();

        if (result == null) {
            return new int[0];
        }

        List<LLResultTypes.FiducialResult> tags =
                result.getFiducialResults();

        if (tags == null || tags.isEmpty()) {
            return new int[0];
        }

        int[] ids = new int[tags.size()];

        for (int i = 0; i < tags.size(); i++) {
            ids[i] = tags.get(i).getFiducialId();
        }

        return ids;
    }

    // ============================================================
    // GET ACTIVE PIPELINE
    // ============================================================

    public int getActivePipeline() {

        LLResult result = getLatestResult();

        if (result == null) {
            return -1;
        }

        return result.getPipelineIndex();
    }

    // ============================================================
    // NORMALIZE HEADING
    // ============================================================

    private double normalizeHeading(double heading) {

        heading = heading % 360;

        if (heading < 0) {
            heading += 360;
        }

        return heading;
    }

    // ============================================================
    // CHECK VALID NUMBERS
    // ============================================================

    private boolean isFinite(double value) {
        return !Double.isNaN(value)
                && !Double.isInfinite(value);
    }

    // ============================================================
    // STOP LIMELIGHT
    // ============================================================

    public void stop() {

        if (started && limelight != null) {
            limelight.stop();
        }

        started = false;
    }
}

