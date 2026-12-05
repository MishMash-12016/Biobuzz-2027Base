package org.firstinspires.ftc.teamcode.Opmode.TeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Subsystem.DriveTrain;
import org.firstinspires.ftc.teamcode.Subsystem.Intake;
import org.firstinspires.ftc.teamcode.Subsystem.Shooter;
import org.firstinspires.ftc.teamcode.Subsystem.Stopper;
import org.firstinspires.ftc.teamcode.Subsystem.Transfer;
import org.firstinspires.ftc.teamcode.vision.HiveAim;
import org.firstinspires.ftc.teamcode.vision.HiveAimMath;
import org.firstinspires.ftc.teamcode.vision.LimelightOdometry;
import org.firstinspires.ftc.teamcode.vision.LimelightTuning;

@TeleOp(name = "ManualDrive", group = "A_Competition")
public class ManualDrive extends LinearOpMode {
    @Override
    public void runOpMode() {
        for (LynxModule module : hardwareMap.getAll(LynxModule.class)) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        DriveTrain dt = new DriveTrain();
        Intake intake = new Intake();
        Shooter shooter = new Shooter();
        Transfer transfer = new Transfer();
        Stopper stopper = new Stopper();

        dt.init(hardwareMap);
        intake.init(hardwareMap);
        shooter.init(hardwareMap);
        transfer.init(hardwareMap);
        stopper.init(hardwareMap);

        Limelight3A limelight = hardwareMap.tryGet(
                Limelight3A.class, LimelightTuning.LIMELIGHT_HARDWARE_NAME);
        HiveAim hiveCamera = new HiveAim(limelight);
        HiveAimMath hiveAim = new HiveAimMath();
        LimelightOdometry odometry = new LimelightOdometry(dt.pinpoint, limelight, dt.restoredFromAuto);

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        try {
            hiveCamera.start();
            waitForStart();
            boolean xWasDown = gamepad1.x;
            LimelightTuning.HiveTarget targetHive = LimelightTuning.ALLIANCE == LimelightTuning.Alliance.RED
                    ? LimelightTuning.HiveTarget.RED_AUDIENCE : LimelightTuning.HiveTarget.BLUE_AUDIENCE;

            while (opModeIsActive()) {
                odometry.updateHeading(hiveCamera.getPipelineIndex());
                LimelightTuning.HiveTarget visibleHive = hiveCamera.getVisibleHive();
                if (visibleHive != LimelightTuning.HiveTarget.NONE) targetHive = visibleHive;

                boolean xDown = gamepad1.x;
                if (xDown && !xWasDown && (LimelightTuning.FIELD_CONFIGURED || dt.restoredFromAuto)) {
                    LimelightTuning.HivePosition target = LimelightTuning.getHivePosition(targetHive);
                    if (target != null && target.configured) {
                        hiveAim.startTurnTo(
                                dt,
                                DistanceUnit.INCH.fromMeters(target.xMeters),
                                DistanceUnit.INCH.fromMeters(target.yMeters));
                    }
                }
                xWasDown = xDown;

                if (Math.abs(gamepad1.left_stick_x) > 0.15
                        || Math.abs(gamepad1.left_stick_y) > 0.15
                        || Math.abs(gamepad1.right_stick_x) > 0.15) {
                    hiveAim.cancelTurn();
                }

                boolean aiming = hiveAim.updateTurn(dt);
                if (!aiming) {
                    dt.fieldOrientedDrive(gamepad1);
                    if (gamepad1.options && !LimelightTuning.FIELD_CONFIGURED && !dt.restoredFromAuto) {
                        dt.resetHeading();
                    }
                }

                // Intake + Transfer
                if (gamepad1.right_bumper) {
                    Intake.collect();
                    transfer.TransferRunning();
                } else if (gamepad1.left_bumper) {
                    Intake.eject();
                    transfer.eject();
                } else {
                    Intake.stop();
                    transfer.stop();
                }

                // Shooter
                if (gamepad1.right_trigger_pressed) {
                    shooter.targetVel = Shooter.OP_MODE_TARGET_VEL;
                }
                if (gamepad1.left_trigger_pressed) {
                    shooter.targetVel = 0;
                }
                shooter.spin(shooter.targetVel);

                // Stopper
                if (gamepad1.dpad_up) {
                    stopper.up();
                }
                if (gamepad1.dpad_down) {
                    stopper.down();
                }

                shooter.printVelocity();
                Pose2D pose = dt.getPosition();
                telemetry.addData("Pinpoint", dt.pinpoint.getDeviceStatus());
                telemetry.addData("Pose (m, deg)", "%.2f, %.2f, %.1f",
                        pose.getX(DistanceUnit.METER), pose.getY(DistanceUnit.METER),
                        pose.getHeading(AngleUnit.DEGREES));
                telemetry.addData("Limelight", limelight != null && limelight.isConnected() ? "OK" : "OFF");
                telemetry.addData("Alliance", LimelightTuning.ALLIANCE);
                telemetry.addData("Seen / Target", "%s / %s", hiveCamera.getDetectedHive(), targetHive);
                telemetry.addData("Aiming (x/cross)", "%s (%s/%s)", aiming, gamepad1.x, gamepad1.cross);
                telemetry.update();
            }
        } finally {
            dt.driveRobotCentric(0.0, 0.0, 0.0);
            shooter.stop();
            Intake.stop();
            transfer.stop();
            odometry.close();
            hiveCamera.stop();
        }
    }
}
