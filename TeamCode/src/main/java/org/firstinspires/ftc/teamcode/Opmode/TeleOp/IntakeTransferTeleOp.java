package org.firstinspires.ftc.teamcode.Opmode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "IntakeTransferTeleOp", group = "TeleOp")
public class IntakeTransferTeleOp extends OpMode {

    AnalogInput intakeLaser;
    AnalogInput shooterLaser;
    DcMotor intakeShaftA;
    DcMotor intakeShaftB;
    DcMotor transferShaft;

    int balls = 0;
    boolean lastIntake = false;
    boolean lastShooter = false;
    double threshold = 80.0;

    @Override
    public void init() {
        intakeLaser = hardwareMap.get(AnalogInput.class, "intakeLaser");
        shooterLaser = hardwareMap.get(AnalogInput.class, "shooterLaser");

        intakeShaftA = hardwareMap.get(DcMotor.class, "intakeShaftA");
        intakeShaftB = hardwareMap.get(DcMotor.class, "intakeShaftB");
        transferShaft = hardwareMap.get(DcMotor.class, "transferShaft");
    }

    @Override
    public void loop() {
        // reset
        if (gamepad1.y) {
            balls = 0;
            lastIntake = false;
            lastShooter = false;
            intakeShaftA.setPower(0);
            intakeShaftB.setPower(0);
            transferShaft.setPower(0);
            telemetry.addData("balls", balls);
            telemetry.update();
            return;
        }

        double intakeDist = (intakeLaser.getVoltage() / 3.3) * 1000.0;
        double shooterDist = (shooterLaser.getVoltage() / 3.3) * 1000.0;

        boolean intakeNow = intakeDist < threshold;
        if (intakeNow && !lastIntake) {
            balls++;
        }
        lastIntake = intakeNow;

        boolean shooterNow = shooterDist < threshold;
        if (shooterNow && !lastShooter) {
            balls--;
            if (balls < 0) {
                balls = 0;
            }
        }
        lastShooter = shooterNow;

        double intakePower = 0;
        if (gamepad1.right_bumper) {
            if (balls >= 4) {
                intakePower = -0.7;
            } else {
                intakePower = 0.8;
            }
        }

        double transferPower = 0;
        if (gamepad1.b) {
            transferPower = -0.6;
        } else if (gamepad1.right_bumper || gamepad1.a) {
            transferPower = 0.85;
        }

        intakeShaftA.setPower(intakePower);
        intakeShaftB.setPower(intakePower);
        transferShaft.setPower(transferPower);

        telemetry.addData("balls", balls);
        telemetry.addData("intake dist", intakeDist);
        telemetry.addData("shooter dist", shooterDist);
        telemetry.update();
    }
}