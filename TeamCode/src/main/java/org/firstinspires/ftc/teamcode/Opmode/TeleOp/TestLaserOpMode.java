package org.firstinspires.ftc.teamcode.Opmode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Subsystem.Intake;
import org.firstinspires.ftc.teamcode.Subsystem.LaserData_Yahel;

@TeleOp(name = "Laser Intake Linear TeleOp", group = "Test")
public class TestLaserOpMode extends LinearOpMode {
    private Intake intakeSubsystem;
    private LaserData_Yahel laserData;

    @Override
    public void runOpMode() {
        intakeSubsystem = new Intake();
        intakeSubsystem.init(hardwareMap);

        laserData = new LaserData_Yahel();
        laserData.init(hardwareMap);

        telemetry.addLine("Initialized - Ready");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.a) {
                Intake.collect();
            } else if (gamepad1.b) {
                Intake.eject();
            } else if (gamepad1.x) {
                Intake.stop();
            }

            if (gamepad1.y) {
                laserData.reset();
            }

            laserData.update();

            if (laserData.fullsicle()) {
                laserData.reset();
            }
            telemetry.addData("Ball In", laserData.getBallIn());
            telemetry.addData("Ball Out", laserData.getBallOut());
            telemetry.addData("Balls Inside", laserData.getBallsInside());
            telemetry.addData("Intake Sensor", laserData.isBallInDetected());
            telemetry.addData("Shooter Sensor", laserData.isBallOutDetected());
            telemetry.update();
        }
    }
}
