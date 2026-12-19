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
import org.firstinspires.ftc.teamcode.Subsystem.Transfer;
import org.firstinspires.ftc.teamcode.vision.HiveAim;
import org.firstinspires.ftc.teamcode.vision.LimelightTuning;

@TeleOp
(name = "TeleopRed", group = "A_Competition")
public class TeleopRed extends LinearOpMode {


    @Override
    public void runOpMode() {
        for (LynxModule module : hardwareMap.getAll(LynxModule.class)) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        RobotSystem robotSystem=new RobotSystem();
        robotSystem.initTele(hardwareMap);
        robotSystem.flowerIntake.up();
        try {
            robotSystem.hiveAim.init(hardwareMap, robotSystem.driveTrain, LimelightTuning.Alliance.RED);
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
                if (!aiming){
                    robotSystem.driveTrain.fieldOrientedDrive(gamepad1);
                }

                if (gamepad1.options) {
                    robotSystem.driveTrain.resetHeading();

                }

                // Intake + Transfer
                if (gamepad1.right_bumper) {
                    robotSystem.intake.collect();
                    robotSystem.transfer.TransferRunning();
                } else if (gamepad1.left_bumper) {
                    robotSystem.intake.eject();
                    robotSystem.transfer.eject();
                } else {
                    robotSystem.intake.stop();
                    robotSystem.transfer.stop();
                }


                // Shooter

                robotSystem.shooter.spin(robotSystem.shooter.targetVel);
                if (gamepad1.right_trigger_pressed) {
                    robotSystem.shooter.targetVel = 1680;
                }

                else if (gamepad1.left_trigger_pressed) {
                    robotSystem.shooter.targetVel = 0;
                }


                // Gamepad 2

                //Shooter reverse
                if (gamepad2.dpad_left){
                    robotSystem.shooter.reverse();
                    sleep(2000);
                    robotSystem.shooter.stop();
                }

                // Stopper
                if (gamepad2.left_bumper) {
                    robotSystem.stopper.down();
                }else {
                    robotSystem.stopper.up();
                }

                //Flower
                if (gamepad2.a){
                    robotSystem.flowerIntake.down();
                }
                if (gamepad2.b){
                    robotSystem.flowerIntake.up();
                }

                robotSystem.shooter.printVelocity();
                Pose2D pose = robotSystem.driveTrain.getPosition();
                telemetry.addData("Pinpoint", robotSystem.driveTrain.pinpoint.getDeviceStatus());
                telemetry.addData("Pose (m, deg)", "%.2f, %.2f, %.1f", pose.getX(DistanceUnit.METER), pose.getY(DistanceUnit.METER), pose.getHeading(AngleUnit.DEGREES));
                telemetry.addData("isup",robotSystem.stopper.isIsup());
                telemetry.addData("vel",robotSystem.shooter.getcorentspeed());

                telemetry.update();
            }
        } finally {
            robotSystem.driveTrain.driveRobotCentric(0.0, 0.0, 0.0);
            robotSystem.shooter.stop();
            Intake.stop();
            robotSystem.intake.stop();
            robotSystem.hiveAim.stop();
        }
    }}


