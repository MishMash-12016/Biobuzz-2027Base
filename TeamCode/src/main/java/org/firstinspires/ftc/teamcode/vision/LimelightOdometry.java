package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import java.util.function.DoublePredicate;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.atomic.AtomicBoolean;

public final class LimelightOdometry {
    private static final long CORRECTION_INTERVAL_NANOS = 50_000_000L;
    private static final long MAX_YAW_AGE_NANOS = 150_000_000L;
    private static final double MAX_YAW_DRIFT_DEG = 5.0;

    private final GoBildaPinpointDriver pinpoint;
    private final DoublePredicate sendHeading;
    private final ExecutorService yawExecutor = Executors.newSingleThreadExecutor(r -> {
        Thread t = new Thread(r, "LimelightYaw");
        t.setDaemon(true);
        return t;
    });
    private final AtomicBoolean yawInFlight = new AtomicBoolean(false);

    private boolean initialized;
    private long lastVisionUpdate = Long.MIN_VALUE;
    private double lastFrame = Double.NaN;
    private volatile long lastYawSentNanos = Long.MIN_VALUE;
    private volatile double lastYawSentDeg = Double.NaN;

    LimelightOdometry(GoBildaPinpointDriver pinpoint, DoublePredicate sendHeading, boolean alreadyInitialized) {
        this.pinpoint = pinpoint;
        this.sendHeading = sendHeading;
        this.initialized = alreadyInitialized;
    }

    public void close() {
        yawExecutor.shutdownNow();
    }

    public double updateHeading(int aprilTagPipeline, LLResult frame, boolean connected) {
        pinpoint.update();
        if (pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            return Double.NaN;
        }

        if (!LimelightTuning.FIELD_CONFIGURED) {
            initialized = false;
            lastYawSentNanos = Long.MIN_VALUE;
            return pinpoint.getPosition().getHeading(AngleUnit.DEGREES);
        }

        if (!initialized) {
            initializeFieldPose();
            pinpoint.update();
        }

        Pose2D pose = pinpoint.getPosition();
        double heading = pose.getHeading(AngleUnit.DEGREES);
        if (!LimelightTuning.ENABLE_MEGATAG2 || !connected) {
            lastYawSentNanos = Long.MIN_VALUE;
            return heading;
        }

        correctPosition(pose, heading, aprilTagPipeline, frame);
        return heading;
    }

    public boolean syncFieldPoseFromTags(int aprilTagPipeline, LLResult frame) {
        if (pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) return false;

        if (frame == null || !frame.isValid() || frame.getPipelineIndex() != aprilTagPipeline
                || frame.getStaleness() > 100 || frame.getBotposeTagCount() < 2) return false;

        // MegaTag1 estimates heading from the tags independently of the Pinpoint heading.
        Pose3D observation = frame.getBotpose();
        if (observation == null || observation.getPosition() == null
                || observation.getOrientation() == null) return false;
        Position position = observation.getPosition().toUnit(DistanceUnit.METER);
        double yaw = observation.getOrientation().getYaw(AngleUnit.DEGREES);
        if (!Double.isFinite(position.x) || !Double.isFinite(position.y) || !Double.isFinite(yaw)
                || (position.x == 0.0 && position.y == 0.0 && position.z == 0.0)) return false;

        pinpoint.setPosition(new Pose2D(DistanceUnit.METER, position.x, position.y, AngleUnit.DEGREES, yaw));
        initialized = true;
        lastFrame = frame.getTimestamp();
        lastYawSentNanos = Long.MIN_VALUE;
        return true;
    }

    public boolean hasConfiguredFieldPose() {
        return LimelightTuning.FIELD_CONFIGURED && initialized;
    }

    private void initializeFieldPose() {
        double x = LimelightTuning.START_X_METERS;
        double y = LimelightTuning.START_Y_METERS;
        double heading = LimelightTuning.START_HEADING_DEG;
        if (Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(heading)) {
            pinpoint.setPosition(new Pose2D(DistanceUnit.METER, x, y, AngleUnit.DEGREES, heading));
            initialized = true;
        }
    }

    private void sendYawAsync(double heading, long sampledNanos) {
        if (!Double.isFinite(heading) || yawExecutor.isShutdown() || !yawInFlight.compareAndSet(false, true)) {
            return;
        }
        yawExecutor.execute(() -> {
            try {
                if (sendHeading.test(heading)) {
                    lastYawSentDeg = heading;
                    lastYawSentNanos = sampledNanos;
                }
            } finally {
                yawInFlight.set(false);
            }
        });
    }

    private void correctPosition(Pose2D pose, double heading, int aprilTagPipeline, LLResult frame) {
        long now = System.nanoTime();
        if (lastVisionUpdate != Long.MIN_VALUE
                && now - lastVisionUpdate < CORRECTION_INTERVAL_NANOS) return;
        lastVisionUpdate = now;

        sendYawAsync(heading, now);

        long yawNanos = lastYawSentNanos;
        double yawDeg = lastYawSentDeg;
        if (yawNanos == Long.MIN_VALUE || now - yawNanos > MAX_YAW_AGE_NANOS
                || !Double.isFinite(yawDeg)
                || Math.abs(Math.IEEEremainder(heading - yawDeg, 360.0)) > MAX_YAW_DRIFT_DEG) {
            return;
        }

        double turnSpeed = Math.abs(pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES));
        if (!Double.isFinite(turnSpeed) || turnSpeed > LimelightTuning.MAX_TURN_SPEED_DEG_PER_SEC) return;

        if (frame == null || !frame.isValid() || frame.getPipelineIndex() != aprilTagPipeline
                || frame.getStaleness() > 100 || frame.getBotposeTagCount() == 0) return;

        double timestamp = frame.getTimestamp();
        if (!Double.isFinite(timestamp) || timestamp <= 0 || timestamp == lastFrame) return;

        Pose3D mt2 = frame.getBotpose_MT2();
        if (mt2 == null || mt2.getPosition() == null) return;
        Position vision = mt2.getPosition().toUnit(DistanceUnit.METER);
        if (!Double.isFinite(vision.x) || !Double.isFinite(vision.y)
                || (vision.x == 0.0 && vision.y == 0.0 && vision.z == 0.0)) return;

        lastFrame = timestamp;

        double x = pose.getX(DistanceUnit.METER);
        double y = pose.getY(DistanceUnit.METER);
        double dx = vision.x - x;
        double dy = vision.y - y;
        double maxError = LimelightTuning.MAX_POSITION_ERROR_METERS;
        double weight = LimelightTuning.CORRECTION_WEIGHT;
        if (!Double.isFinite(maxError) || !(Math.hypot(dx, dy) <= maxError)
                || !(weight > 0 && weight <= 1)) return;

        pinpoint.setPosX(x + weight * dx, DistanceUnit.METER);
        pinpoint.setPosY(y + weight * dy, DistanceUnit.METER);
    }
}
