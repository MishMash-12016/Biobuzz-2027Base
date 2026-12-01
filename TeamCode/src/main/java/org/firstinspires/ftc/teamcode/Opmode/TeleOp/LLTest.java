package org.firstinspires.ftc.teamcode.Opmode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.vision.HiveAim;

@TeleOp(name = "LLTest", group = "Test")
public class LLTest extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        HiveAim LL = new HiveAim();
        LL.init(hardwareMap);

        try {
            waitForStart();

            while(opModeIsActive()){
                telemetry.addData("isBlueAudience", LL.isTipBlueAudience());
                telemetry.addData("isRedAudience", LL.isTipRedAudience());
                telemetry.addData("isBlueStage", LL.isTipBlueScoring());
                telemetry.addData("isRedStage", LL.isTipRedScoring());
                telemetry.update();
            }
        } finally {
            LL.stop();
        }
    }
}
