package org.firstinspires.ftc.teamcode.Opmode.TeleOp;


import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;


import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.RobotSystem;

import org.firstinspires.ftc.teamcode.Subsystem.Intake;
import org.firstinspires.ftc.teamcode.vision.HiveAim;
import org.firstinspires.ftc.teamcode.vision.LimelightTuning;

@TeleOp(name = "TeleopBlue", group = "A_Competition")
public class TeleopBlue extends LinearOpMode {
    @Override
    public void runOpMode() {
        for (LynxModule module : hardwareMap.getAll(LynxModule.class)) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        RobotSystem robotSystem=new RobotSystem();
        robotSystem.initTele(hardwareMap);

        try {
            robotSystem.hiveAim.init(hardwareMap, robotSystem.driveTrain, LimelightTuning.Alliance.BLUE);
            while (opModeInInit()) {
                sleep(20);
            }
            waitForStart();
            boolean xWasDown = gamepad1.x;

            while (opModeIsActive()) {
                boolean xDown = gamepad1.x;
                boolean driverOverride = Math.abs(gamepad1.left_stick_x) > 0.15
                        || Math.abs(gamepad1.left_stick_y) > 0.15 || Math.abs(gamepad1.right_stick_x) > 0.15;
                boolean aiming = robotSystem.hiveAim.updateAim(xDown && !xWasDown, driverOverride);
                xWasDown = xDown;
                if (!aiming) {
                    if (gamepad1.options && !LimelightTuning.FIELD_CONFIGURED && !robotSystem.driveTrain.restoredFromAuto) {
                        robotSystem.driveTrain.resetHeading();
                    }
                }
                robotSystem.driveTrain.fieldOrientedDrive(gamepad1);

                // Intake + Transfer
                if (gamepad1.right_bumper) {
                    robotSystem.intake.collect();
                    robotSystem.transfer.TransferRunning();
                } else if (gamepad2.left_bumper) {
                    robotSystem.intake.eject();
                    robotSystem.transfer.eject();
                } else {
                    robotSystem.intake.stop();
                    robotSystem.transfer.stop();
                }
                if (gamepad2.dpad_down){
                    robotSystem.flowerIntake.down();
                }
                if (gamepad2.dpad_up){
                    robotSystem.flowerIntake.up();
                }

                // Shooter
                if (gamepad1.right_trigger_pressed) {
                    robotSystem.shooter.targetVel = 1145;
                }
                if (gamepad1.left_trigger_pressed) {
                    robotSystem.shooter.targetVel = 0;
                    robotSystem.stopper.up();
                }
                robotSystem.shooter.spin(robotSystem.shooter.targetVel);
                if (gamepad2.a){
                    robotSystem.shooter.reverse();
                    sleep(1000);
                    robotSystem.shooter.stop();
                }

                // Stopper
                if (gamepad2.b){
                    robotSystem.stopper.down();
                }else {robotSystem.stopper.up();}


                robotSystem.shooter.printVelocity();
                Pose2D pose = robotSystem.driveTrain.getPosition();
                telemetry.addData("Pinpoint", robotSystem.driveTrain.pinpoint.getDeviceStatus());
                telemetry.addData("Pose (m, deg)", "%.2f, %.2f, %.1f",
                        pose.getX(DistanceUnit.METER), pose.getY(DistanceUnit.METER),
                        pose.getHeading(AngleUnit.DEGREES));
                telemetry.addData("Aiming (x/cross)", "%s (%s/%s)", aiming, gamepad1.x, gamepad1.cross);
                telemetry.update();
            }
        } finally {
            robotSystem.driveTrain.driveRobotCentric(0.0, 0.0, 0.0);
            robotSystem.shooter.stop();
            Intake.stop();
            robotSystem.intake.stop();
            robotSystem.hiveAim.stop();
        }
    }
}

