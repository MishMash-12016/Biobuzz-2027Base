package org.firstinspires.ftc.teamcode.Opmode.TeleOp;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.vision.HiveAim;

@TeleOp(name = "LLTest", group = "Test")
public class LLTest extends LinearOpMode {
    Limelight3A limelight = hardwareMap.tryGet(Limelight3A.class,"limelight");
    @Override
    public void runOpMode() throws InterruptedException {
      HiveAim LL = new HiveAim(limelight);
      LL.init(hardwareMap);


      waitForStart();

      while(opModeIsActive()){
        telemetry.addData("isBlueAudience", LL.isTipBlueAudience());
        telemetry.addData("isRedAudience", LL.isTipRedAudience());
        telemetry.addData("isBlueStage", LL.isTipBlueScoring());
        telemetry.addData("isRedStage", LL.isTipRedScoring());
        telemetry.update();
      }

      LL.stop();

    }
}
