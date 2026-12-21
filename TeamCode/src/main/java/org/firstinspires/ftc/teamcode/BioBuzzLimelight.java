
package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.List;

public class BioBuzzLimelight {

    // =========================================================
    // PIPELINES
    // =========================================================

    public static final int PIPELINE_0 = 0;
    public static final int PIPELINE_1 = 1;

    private static final String LIMELIGHT_NAME = "limelight";
    private static final int POLL_RATE_HZ = 100;
    private static final long MAX_RESULT_AGE_MS = 250;

    // =========================================================
    // CAMERA STATE
    // =========================================================

    private Limelight3A limelight;

    private boolean initialized = false;
    private boolean started = false;

    private int requestedPipeline = PIPELINE_0;

    // =========================================================
    // INITIALIZATION
    // =========================================================

    public void initialize(HardwareMap hardwareMap) {

        limelight = hardwareMap.get(
                Limelight3A.class,
                LIMELIGHT_NAME
        );

        limelight.setPollRateHz(POLL_RATE_HZ);

        initialized = true;
    }

    // =========================================================
    // START CAMERA
    // =========================================================

    public void start() {

        if (!initialized) {
            throw new IllegalStateException(
                    "Limelight not initialized."
            );
        }

        limelight.start();
        started = true;

        if (!limelight.pipelineSwitch(PIPELINE_0)) {

            limelight.stop();
            started = false;

            throw new IllegalStateException(
                    "Could not select Limelight pipeline 0."
            );
        }

        requestedPipeline = PIPELINE_0;
    }

    public boolean isStarted() {
        return started;
    }

    public boolean isConnected() {

        return initialized
                && limelight != null
                && limelight.isConnected();
    }

    // =========================================================
    // PIPELINE MANAGEMENT
    // =========================================================

    public boolean switchPipeline(int pipeline) {

        if (!started) {
            return false;
        }

        if (pipeline != PIPELINE_0
                && pipeline != PIPELINE_1) {
            return false;
        }

        boolean accepted = limelight.pipelineSwitch(pipeline);

        if (accepted) {
            requestedPipeline = pipeline;
        }

        return accepted;
    }

    public int getRequestedPipeline() {
        return requestedPipeline;
    }

    public int getActivePipeline() {

        LLResult result = getLatestResult();

        if (result == null) {
            return -1;
        }

        return result.getPipelineIndex();
    }

    // =========================================================
    // GET LATEST VALID CAMERA RESULT
    // =========================================================

    public LLResult getLatestResult() {

        if (!started || limelight == null) {
            return null;
        }

        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()) {
            return null;
        }

        long age = result.getStaleness();

        if (age < 0 || age > MAX_RESULT_AGE_MS) {
            return null;
        }

        if (result.getPipelineIndex() != requestedPipeline) {
            return null;
        }

        return result;
    }

    // =========================================================
    // APRILTAG DETECTION
    // =========================================================

    public boolean hasAprilTag() {

        LLResult result = getLatestResult();

        if (result == null) {
            return false;
        }

        List<LLResultTypes.FiducialResult> tags =
                result.getFiducialResults();

        return tags != null && !tags.isEmpty();
    }

    public int getAprilTagCount() {

        LLResult result = getLatestResult();

        if (result == null) {
            return 0;
        }

        List<LLResultTypes.FiducialResult> tags =
                result.getFiducialResults();

        if (tags == null) {
            return 0;
        }

        return tags.size();
    }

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

    // =========================================================
    // TARGET ANGLES
    // =========================================================

    public Double getTargetAngleX() {

        LLResult result = getLatestResult();

        if (!hasAprilTag(result)) {
            return null;
        }

        double angle = result.getTx();

        if (Double.isNaN(angle)
                || Double.isInfinite(angle)) {
            return null;
        }

        return angle;
    }

    public Double getTargetAngleY() {

        LLResult result = getLatestResult();

        if (!hasAprilTag(result)) {
            return null;
        }

        double angle = result.getTy();

        if (Double.isNaN(angle)
                || Double.isInfinite(angle)) {
            return null;
        }

        return angle;
    }

    public Double getTargetArea() {

        LLResult result = getLatestResult();

        if (!hasAprilTag(result)) {
            return null;
        }

        return result.getTa();
    }

    private boolean hasAprilTag(LLResult result) {

        if (result == null) {
            return false;
        }

        List<LLResultTypes.FiducialResult> tags =
                result.getFiducialResults();

        return tags != null && !tags.isEmpty();
    }

    // =========================================================
    // TELEMETRY
    // =========================================================

    public void addTelemetry(Telemetry telemetry) {

        telemetry.addData(
                "Limelight Connected",
                isConnected()
        );

        telemetry.addData(
                "Requested Pipeline",
                requestedPipeline
        );

        LLResult result = getLatestResult();

        if (result == null) {

            telemetry.addLine(
                    "Limelight: Waiting for fresh results"
            );

            return;
        }

        telemetry.addData(
                "Active Pipeline",
                result.getPipelineIndex()
        );

        telemetry.addData(
                "Result Age (ms)",
                result.getStaleness()
        );

        List<LLResultTypes.FiducialResult> tags =
                result.getFiducialResults();

        if (tags == null || tags.isEmpty()) {

            telemetry.addLine(
                    "AprilTags: None detected"
            );

            return;
        }

        telemetry.addData(
                "AprilTags Detected",
                tags.size()
        );

        for (LLResultTypes.FiducialResult tag : tags) {

            telemetry.addData(
                    "AprilTag ID",
                    tag.getFiducialId()
            );
        }

        telemetry.addData(
                "Target Horizontal Angle (tx)",
                "%.2f degrees",
                result.getTx()
        );

        telemetry.addData(
                "Target Vertical Angle (ty)",
                "%.2f degrees",
                result.getTy()
        );

        telemetry.addData(
                "Target Area",
                "%.2f%%",
                result.getTa()
        );
    }

    // =========================================================
    // STOP CAMERA
    // =========================================================

    public void stop() {

        if (started && limelight != null) {
            limelight.stop();
        }

        started = false;
    }
}
