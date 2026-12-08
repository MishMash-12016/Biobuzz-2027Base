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
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.drivebase.MecanumDrive;
import com.seattlesolvers.solverslib.hardware.motors.Motor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import org.firstinspires.ftc.teamcode.Opmode.TeleOp.ManualDrive;

public class DriveTrain extends SubsystemBase {
    private static final MecanumKinematics POWER_KINEMATICS = new MecanumKinematics(1.0);
    public static double lastHeading;
    public static Pose2D savedAutoPose = null;
    public boolean restoredFromAuto = false;

    private Motor frontLeft;
    private Motor frontRight;
    private Motor backLeft;
    private Motor backRight;
    private MecanumDrive mecanumDrive;
    public GoBildaPinpointDriver pinpoint;

    private FtcDashboard Dashboard;

    public static void savePoseFromAuto(Pose2d pose) {
        if (pose == null) return;
        savedAutoPose = new Pose2D(DistanceUnit.INCH, pose.position.x, pose.position.y,
                AngleUnit.RADIANS, pose.heading.toDouble());
    }

    public void init(HardwareMap hardwareMap) {
        Dashboard = FtcDashboard.getInstance();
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
        // Initialize motors
        frontLeft =  new Motor(hardwareMap,"fl");
        frontRight =new Motor (hardwareMap, "fr");
        backLeft = new Motor(hardwareMap,   "bl");
        backRight = new Motor(hardwareMap, "br");

        frontLeft.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);

        mecanumDrive = new MecanumDrive(frontLeft, frontRight, backLeft, backRight);
    }

    public void configurePinpoint() {
        configurePinpoint(true);
    }

    public void configurePinpoint(boolean resetImu) {
        // Odometry pod offsets relative to the tracking center (in millimeters)
        pinpoint.setOffsets(-84.0, -168.0, DistanceUnit.MM);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.REVERSED);
        if (resetImu) {
            pinpoint.resetPosAndIMU();
        }
    }

    /**
     * Updates the Pinpoint odometry computer.
     */
    public void update() {
        pinpoint.update();
    }

    public void drive(Gamepad gamepad) {
        driveRobotCentric(gamepad.left_stick_x, -gamepad.left_stick_y, gamepad.right_stick_x);
    }

    public void driveRobotCentric(double strafeRightPower, double driveForwardPower, double turnRightPower) {
        setDrivePowers(new PoseVelocity2d(new Vector2d(driveForwardPower, -strafeRightPower), -turnRightPower));
    }

    public void setDrivePowers(PoseVelocity2d powers) {
        MecanumKinematics.WheelVelocities<Time> wheels = //delete later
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

        double robotHeadingRadians = pinpoint.getPosition().getHeading(AngleUnit.RADIANS);
        double robotStrafeRightPower = fieldRightPower * Math.cos(-robotHeadingRadians)
                - fieldForwardPower * Math.sin(-robotHeadingRadians);
        double robotDriveForwardPower = fieldRightPower * Math.sin(-robotHeadingRadians)
                + fieldForwardPower * Math.cos(-robotHeadingRadians);

        mecanumDrive.driveRobotCentric(robotStrafeRightPower, robotDriveForwardPower, turnRightPower);
    }


    /**
     * Returns the current Pose2D position and heading from the Pinpoint localizer.
     */
    public Pose2D getPosition() {
        return pinpoint.getPosition();
    }
    /**
     * Resets the Pinpoint position and IMU heading back to zero.
     */
    public void resetPose() {
        pinpoint.resetPosAndIMU();
    }

    public void resetHeading(){
        pinpoint.setHeading(0, AngleUnit.RADIANS);
    }

    public void locationPacket() {
        if (Dashboard == null || pinpoint == null) return;
        TelemetryPacket locationPacket = new TelemetryPacket();
        locationPacket.put("Field Location", pinpoint.getPosition());
        Dashboard.sendTelemetryPacket(locationPacket);
    }
}
