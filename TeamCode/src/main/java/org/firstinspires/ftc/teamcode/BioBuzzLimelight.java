
package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.List;

public class BioBuzzLimelight {

    // ============================================================
    // PIPELINE SETTINGS
    // ============================================================

    public static final int PIPELINE_0 = 0;
    public static final int PIPELINE_1 = 1;

    private static final String LIMELIGHT_NAME = "limelight";

    private static final long MAX_RESULT_AGE_MS = 250;

    private Limelight3A limelight;

    private boolean initialized = false;
    private boolean started = false;

    private int requestedPipeline = PIPELINE_0;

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
    // START LIMELIGHT
    // ============================================================

    public void start() {

        if (!initialized) {
            throw new IllegalStateException(
                    "Limelight must be initialized first."
            );
        }

        if (!limelight.pipelineSwitch(PIPELINE_0)) {
            throw new IllegalStateException(
                    "Could not select Limelight pipeline 0."
            );
        }

        requestedPipeline = PIPELINE_0;

        limelight.start();

        started = true;
    }

    // ============================================================
    // CHECK CAMERA STATE
    // ============================================================

    public boolean isStarted() {
        return started;
    }

    // ============================================================
    // SWITCH PIPELINES
    // ============================================================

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

    // ============================================================
    // GET LATEST VALID RESULT
    // ============================================================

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

        // Ignore results from the previous pipeline.
        if (result.getPipelineIndex() != requestedPipeline) {
            return null;
        }

        return result;
    }

    // ============================================================
    // CHECK FOR APRILTAG
    // ============================================================

    public boolean hasAprilTag() {

        LLResult result = getLatestResult();

        return hasAprilTag(result);
    }

    private boolean hasAprilTag(LLResult result) {

        if (result == null) {
            return false;
        }

        List<LLResultTypes.FiducialResult> tags =
                result.getFiducialResults();

        return tags != null && !tags.isEmpty();
    }

    // ============================================================
    // GET APRILTAG IDS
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
    // GET HORIZONTAL TARGET ANGLE
    // ============================================================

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
    // STOP LIMELIGHT
    // ============================================================

    public void stop() {

        if (started && limelight != null) {
            limelight.stop();
        }

        started = false;
    }
}
