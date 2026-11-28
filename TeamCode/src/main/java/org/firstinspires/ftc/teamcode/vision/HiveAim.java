package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class HiveAim {
    private Limelight3A limelight;
    private int pipeline;

    public HiveAim() {}

    public HiveAim(Limelight3A limelight) {
        this.limelight = limelight;
    }

    public void init(HardwareMap hardwareMap){
        limelight = hardwareMap.tryGet(Limelight3A.class, LimelightTuning.LIMELIGHT_HARDWARE_NAME);
        start();
    }

    public void start() {
        pipeline = LimelightTuning.APRIL_TAG_PIPELINE;
        if (limelight != null) {
            limelight.pipelineSwitch(pipeline);
            limelight.start();
        }
    }

    public int getPipelineIndex() {
        return pipeline;
    }

    public void stop() {
        if (limelight != null) {
            limelight.stop();
        }
    }

    private boolean isTip(LLResult data, int startId, int endId) {
        if (data == null || !data.isValid() || data.getPipelineIndex() != pipeline
                || data.getStaleness() > 100 || data.getFiducialResults() == null) return false;
        for (LLResultTypes.FiducialResult tag : data.getFiducialResults()) {
            if (tag.getFiducialId() >= startId && tag.getFiducialId() <= endId) return true;
        }
        return false;
    }

    private boolean isTip(int startId, int endId) {
        return limelight != null && isTip(limelight.getLatestResult(), startId, endId);
    }

    public boolean isTipRedAudience() { return isTip(30, 33); }
    public boolean isTipRedScoring() { return isTip(34, 37); }
    public boolean isTipBlueAudience() { return isTip(38, 41); }
    public boolean isTipBlueScoring() { return isTip(42, 45); }

    public LimelightTuning.HiveTarget getVisibleHive() {
        LLResult data = limelight != null ? limelight.getLatestResult() : null;
        if (LimelightTuning.ALLIANCE == LimelightTuning.Alliance.RED) {
            if (isTip(data, 30, 33)) return LimelightTuning.HiveTarget.RED_AUDIENCE;
            if (isTip(data, 34, 37)) return LimelightTuning.HiveTarget.RED_SCORING;
        } else {
            if (isTip(data, 38, 41)) return LimelightTuning.HiveTarget.BLUE_AUDIENCE;
            if (isTip(data, 42, 45)) return LimelightTuning.HiveTarget.BLUE_SCORING;
        }
        return LimelightTuning.HiveTarget.NONE;
    }
}
