package org.firstinspires.ftc.teamcode.Subsystem;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.MecanumKinematics;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.PoseVelocity2dDual;
import com.acmerobotics.roadrunner.Time;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.command.Command;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import org.firstinspires.ftc.teamcode.Librarys.MecanumDrive;
import org.firstinspires.ftc.teamcode.Librarys.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.RobotSystem;

public class DriveTrain extends SubsystemBase {
    private static final MecanumKinematics POWER_KINEMATICS = new MecanumKinematics(1.0);
    public static double lastHeading ;
    private static volatile Pose2D savedAutoPose;
    public boolean restoredFromAuto = false;

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;
    public static GoBildaPinpointDriver pinpoint;

    private FtcDashboard Dashboard;

    public static void clearSavedAutoPose() {
        savedAutoPose = null;
    }

    public static void saveFinalAutoPose(MecanumDrive drive) {
        PinpointLocalizer pinpoint = (PinpointLocalizer) drive.localizer;
        if (!Thread.currentThread().isInterrupted()) {
            try {
                pinpoint.update();
            } catch (RuntimeException e) {
                RobotLog.ww("DriveTrain", e, "Could not read the final Pinpoint pose");
            }
        }
        savePoseFromAuto(pinpoint.getLastMeasuredPose());
    }

    public static void savePoseFromAuto(Pose2d pose) {
        if (pose == null || !Double.isFinite(pose.position.x) || !Double.isFinite(pose.position.y)
                || !Double.isFinite(pose.heading.toDouble())) return;
        savedAutoPose = new Pose2D(DistanceUnit.INCH, pose.position.x, pose.position.y,
                AngleUnit.RADIANS, pose.heading.toDouble());
    }
    public void init(HardwareMap hardwareMap) {
        initDriveMotors(hardwareMap);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        if (savedAutoPose != null) {
            configurePinpoint(false);
            pinpoint.setPosition(savedAutoPose);
            savedAutoPose = null;
            restoredFromAuto = true;
        } else {
            boolean hasSavedHeading = lastHeading != 0.0;
            configurePinpoint(!hasSavedHeading);
            if (hasSavedHeading) {
                pinpoint.setHeading(lastHeading, AngleUnit.DEGREES);
                lastHeading = 0.0;
            }
            restoredFromAuto = false;
        }
    }

    public void initDriveMotors(HardwareMap hardwareMap) {
        frontLeft = hardwareMap.get(DcMotor.class,  "fl");
        frontRight = hardwareMap.get(DcMotor.class, "fr");
        backLeft = hardwareMap.get(DcMotor.class,   "bl");
        backRight = hardwareMap.get(DcMotor.class,  "br");

        // TODO Change
        frontLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void configurePinpoint() {
        configurePinpoint(true);
    }

    public void configurePinpoint(boolean resetImu) {
        // Odometry pod offsets relative to the tracking center (in millimeters)
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.REVERSED);
        if (resetImu) {
            pinpoint.resetPosAndIMU();
        }
    }


    public void update() {
        pinpoint.update();
    }

    public void drive(Gamepad gamepad) {
        driveRobotCentric(gamepad.left_stick_x, -gamepad.left_stick_y, gamepad.right_stick_x);
    }

    public void driveRobotCentric(double strafeRightPower, double driveForwardPower, double turnRightPower) {
        setDrivePowers(new PoseVelocity2d(new Vector2d(driveForwardPower, -strafeRightPower), -turnRightPower));
    }
    public void driveRobotCentricslow(double strafeRightPower, double driveForwardPower, double turnRightPower) {
        setslowDrivePowers(new PoseVelocity2d(new Vector2d(driveForwardPower, -strafeRightPower), -turnRightPower));
    }

    public void setDrivePowers(PoseVelocity2d powers) {
        MecanumKinematics.WheelVelocities<Time> wheels =
                POWER_KINEMATICS.inverse(PoseVelocity2dDual.constant(powers, 1));
        double normalization = Math.max(1.0,
                Math.abs(powers.linearVel.x) + Math.abs(powers.linearVel.y) + Math.abs(powers.angVel));
        frontLeft.setPower(wheels.leftFront.value() / normalization);
        backLeft.setPower(wheels.leftBack.value() / normalization);
        frontRight.setPower(wheels.rightFront.value() / normalization);
        backRight.setPower(wheels.rightBack.value() / normalization);
    }

    public void fieldOrientedDrive(Gamepad gamepad) {
        pinpoint.update();
        double fieldForwardPower = Math.abs(gamepad.left_stick_y) > 0.1 ? -gamepad.left_stick_y : 0.0;
        double fieldRightPower = Math.abs(gamepad.left_stick_x) > 0.1 ? gamepad.left_stick_x : 0.0;
        double turnRightPower = Math.abs(gamepad.right_stick_x) > 0.1 ? gamepad.right_stick_x : 0.0;

        double robotHeadingRadians = pinpoint.getHeading(AngleUnit.RADIANS)-Math.toRadians(90);
        double robotStrafeRightPower = fieldRightPower * Math.cos(-robotHeadingRadians)
                - fieldForwardPower * Math.sin(-robotHeadingRadians);
        double robotDriveForwardPower = fieldRightPower * Math.sin(-robotHeadingRadians)
                + fieldForwardPower * Math.cos(-robotHeadingRadians);

        driveRobotCentric(robotStrafeRightPower, robotDriveForwardPower, turnRightPower);
    }



    public Pose2D getPosition() {
        return pinpoint.getPosition();
    }

    public void resetPose() {
        pinpoint.resetPosAndIMU();
    }

    public void resetHeading(){
        pinpoint.setHeading(Math.toRadians(90), AngleUnit.RADIANS);
    }

    public void locationPacket() {
        if (Dashboard == null || pinpoint == null) return;
        TelemetryPacket locationPacket = new TelemetryPacket();
        locationPacket.put("Field Location", pinpoint.getPosition());
        Dashboard.sendTelemetryPacket(locationPacket);
    }
    public void setslowDrivePowers(PoseVelocity2d powers) {
        MecanumKinematics.WheelVelocities<Time> wheels =
                POWER_KINEMATICS.inverse(PoseVelocity2dDual.constant(powers, 1));
        double normalization = Math.max(1.0,
                Math.abs(powers.linearVel.x) + Math.abs(powers.linearVel.y) + Math.abs(powers.angVel));
        frontLeft.setPower(wheels.leftFront.value() / normalization/3);
        backLeft.setPower(wheels.leftBack.value() / normalization/3);
        frontRight.setPower(wheels.rightFront.value() / normalization/3);
        backRight.setPower(wheels.rightBack.value() / normalization/3);
    }
}
