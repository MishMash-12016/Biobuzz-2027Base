package org.firstinspires.ftc.teamcode.Opmode.TeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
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
import org.firstinspires.ftc.teamcode.vision.LimelightTuning;

@TeleOp(name = "TeleopBlue", group = "A_Competition")
public class TeleopBlue extends LinearOpMode {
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

        HiveAim hiveAim = new HiveAim();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        try {
            hiveAim.init(hardwareMap, dt, LimelightTuning.Alliance.BLUE);
            waitForStart();
            boolean xWasDown = gamepad1.x;
            while (opModeIsActive()) {
                boolean xDown = gamepad1.x;
                boolean driverOverride = Math.abs(gamepad1.left_stick_x) > 0.15
                        || Math.abs(gamepad1.left_stick_y) > 0.15 || Math.abs(gamepad1.right_stick_x) > 0.15;
                boolean aiming = hiveAim.updateAim(xDown && !xWasDown, driverOverride);
                xWasDown = xDown;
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
                    shooter.targetVel = 1165;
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
                telemetry.addData("Aiming (x/cross)", "%s (%s/%s)", aiming, gamepad1.x, gamepad1.cross);
                telemetry.update();
            }
        } finally {
            dt.driveRobotCentric(0.0, 0.0, 0.0);
            shooter.stop();
            Intake.stop();
            transfer.stop();
            hiveAim.stop();
        }
    }
}

