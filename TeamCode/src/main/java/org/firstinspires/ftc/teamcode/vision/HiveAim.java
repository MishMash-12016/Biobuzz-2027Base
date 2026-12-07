package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Subsystem.DriveTrain;
import org.firstinspires.ftc.teamcode.vision.LimelightTuning.Alliance;
import org.firstinspires.ftc.teamcode.vision.LimelightTuning.HiveTarget;

public class HiveAim {
    private final HiveAimMath turn = new HiveAimMath();
    private LimelightOdometry odometry;
    private DriveTrain drive;
    private Alliance alliance;
    private HiveTarget target;
    private boolean hasFieldReference;
    private boolean aiming;

    private Limelight3A limelight;
    private int pipeline;

    public HiveAim() {}

    public HiveAim(Limelight3A limelight) {
        this.limelight = limelight;
    }

    public void init(HardwareMap hardwareMap) {
        limelight = hardwareMap.tryGet(Limelight3A.class, LimelightTuning.LIMELIGHT_HARDWARE_NAME);
        start();
    }

    public void init(HardwareMap hardwareMap, DriveTrain drive, Alliance alliance) {
        this.drive = drive;
        this.alliance = alliance;
        LimelightTuning.ALLIANCE = alliance;
        target = alliance == Alliance.RED ? HiveTarget.RED_AUDIENCE : HiveTarget.BLUE_SCORING;
        hasFieldReference = drive.restoredFromAuto;
        init(hardwareMap);
        odometry = new LimelightOdometry(drive.pinpoint,
                heading -> limelight != null && limelight.updateRobotOrientation(heading), drive.restoredFromAuto);
    }

    public boolean updateAim(boolean aimPressed, boolean driverOverride) {
        boolean connected = limelight != null && limelight.isConnected();
        LLResult frame = connected ? limelight.getLatestResult() : null;
        odometry.updateHeading(pipeline, frame, connected);
        HiveTarget visible = alliance == Alliance.RED ? getVisibleRedHive(frame) : getVisibleBlueHive(frame);
        if (!aiming && visible != HiveTarget.NONE) target = visible;
        if (((!hasFieldReference && !aiming) || aimPressed) && odometry.syncFieldPoseFromTags(pipeline, frame)) {
            hasFieldReference = true;
        }

        if (aimPressed) {
            boolean useConfiguredStart = visible == target && odometry.hasConfiguredFieldPose();
            turn.cancelTurn();
            LimelightTuning.HivePosition position = LimelightTuning.getHivePosition(target);
            if ((hasFieldReference || useConfiguredStart) && position != null && position.configured) {
                turn.startTurnTo(drive, DistanceUnit.INCH.fromMeters(position.xMeters),
                        DistanceUnit.INCH.fromMeters(position.yMeters));
            }
        }
        if (driverOverride) turn.cancelTurn();
        aiming = turn.updateTurn(drive);
        return aiming;
    }

    public void clearFieldReference() {
        hasFieldReference = false;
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
        if (odometry != null) odometry.close();
        if (limelight != null) {
            limelight.stop();
        }
    }

    private boolean hasFreshTags(LLResult data) {
        return data != null && data.isValid() && data.getPipelineIndex() == pipeline
                && data.getStaleness() <= 100 && data.getFiducialResults() != null;
    }

    private boolean isTip(LLResult data, int startId, int endId) {
        if (!hasFreshTags(data)) return false;
        for (LLResultTypes.FiducialResult tag : data.getFiducialResults()) {
            if (tag.getFiducialId() >= startId && tag.getFiducialId() <= endId) return true;
        }
        return false;
    }

    private boolean isTip(int startId, int endId) {
        return limelight != null && isTip(limelight.getLatestResult(), startId, endId);
    }

    public boolean isTipRedScoring() { return isTip(30, 33); }
    public boolean isTipRedAudience() { return isTip(34, 37); }
    public boolean isTipBlueAudience() { return isTip(38, 41); }
    public boolean isTipBlueScoring() { return isTip(42, 45); }

    public LimelightTuning.HiveTarget getDetectedHive() {
        return getDetectedHive(limelight != null ? limelight.getLatestResult() : null);
    }

    private LimelightTuning.HiveTarget getDetectedHive(LLResult data) {
        HiveTarget red = getVisibleRedHive(data);
        return red != HiveTarget.NONE ? red : getVisibleBlueHive(data);
    }

    private HiveTarget getVisibleRedHive(LLResult data) {
        if (isTip(data, 34, 37)) return HiveTarget.RED_AUDIENCE;
        if (isTip(data, 30, 33)) return HiveTarget.RED_SCORING;
        return HiveTarget.NONE;
    }

    private LimelightTuning.HiveTarget getVisibleBlueHive(LLResult data) {
        if (isTip(data, 38, 41)) return LimelightTuning.HiveTarget.BLUE_AUDIENCE;
        if (isTip(data, 42, 45)) return LimelightTuning.HiveTarget.BLUE_SCORING;
        return LimelightTuning.HiveTarget.NONE;
    }

    public LimelightTuning.HiveTarget getVisibleHive() {
        LimelightTuning.HiveTarget detected = getDetectedHive();
        boolean isRed = LimelightTuning.ALLIANCE == LimelightTuning.Alliance.RED;
        if (isRed && (detected == LimelightTuning.HiveTarget.RED_AUDIENCE
                || detected == LimelightTuning.HiveTarget.RED_SCORING)) return detected;
        if (!isRed && (detected == LimelightTuning.HiveTarget.BLUE_AUDIENCE
                || detected == LimelightTuning.HiveTarget.BLUE_SCORING)) return detected;
        return LimelightTuning.HiveTarget.NONE;
    }
}
