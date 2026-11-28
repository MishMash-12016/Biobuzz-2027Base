package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.Subsystem.DriveTrain;

public final class HiveAimMath {

    private static final long TURN_TIMEOUT_NANOS = 3_000_000_000L;


    private boolean turning;
    private double targetHeadingDegrees;
    private long turnStartedNanos;


    public double getDistances(LLResult result) {
        if (result == null || !result.isValid()) {
            return Double.NaN;
        }
        double angleRadians = Math.toRadians(
                LimelightTuning.CAMERA_PITCH_DEGREES + result.getTy());
        return (LimelightTuning.TARGET_HEIGHT_METERS - LimelightTuning.LENS_HEIGHT_METERS)
                / Math.tan(angleRadians);
    }

    public void cancelTurn() {
        turning = false;
    }

    public void startTurnTo(DriveTrain drive, double targetXInches, double targetYInches) {
        if (turning) {
            return;
        }

        drive.update();
        if (drive.pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            return;
        }

        Pose2D pose = drive.getPosition();
        double dx = targetXInches - pose.getX(DistanceUnit.INCH);
        double dy = targetYInches - pose.getY(DistanceUnit.INCH);

        if (!Double.isFinite(dx) || !Double.isFinite(dy) || (dx == 0.0 && dy == 0.0)) {
            return;
        }

        // יורה מאחורה (180°)
        targetHeadingDegrees = Math.IEEEremainder(Math.toDegrees(Math.atan2(dy, dx)) + 180.0, 360.0);
        turnStartedNanos = System.nanoTime();
        turning = true;
    }

    public boolean updateTurn(DriveTrain drive) {
        if (!turning) {
            return false;
        }

        drive.update();
        if (drive.pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
                && System.nanoTime() - turnStartedNanos < TURN_TIMEOUT_NANOS) {
            double headingDegrees = drive.getPosition().getHeading(AngleUnit.DEGREES);
            double errorDegrees = Math.IEEEremainder(
                    targetHeadingDegrees - headingDegrees, 360.0);

            if (Double.isFinite(errorDegrees) && Math.abs(errorDegrees) > LimelightTuning.TURN_TOLERANCE_DEGREES) {
                double turnSpeed = drive.pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
                if (!Double.isFinite(turnSpeed)) turnSpeed = 0.0;

                double pd = LimelightTuning.TURN_KP * errorDegrees - LimelightTuning.TURN_KD * turnSpeed;
                double power = Range.clip(pd, -LimelightTuning.MAX_TURN_POWER, LimelightTuning.MAX_TURN_POWER);
                if (Math.abs(power) < LimelightTuning.MIN_TURN_POWER
                        && Math.signum(pd) == Math.signum(errorDegrees)) {
                    power = Math.copySign(LimelightTuning.MIN_TURN_POWER, errorDegrees);
                }
                drive.driveRobotCentric(0.0, 0.0, -power);
                return true;
            }
        }

        drive.driveRobotCentric(0.0, 0.0, 0.0);
        turning = false;
        return false;
    }
}