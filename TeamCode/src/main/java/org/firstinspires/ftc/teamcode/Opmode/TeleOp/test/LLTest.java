package org.firstinspires.ftc.teamcode.Opmode.TeleOp.test;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RobotSystem;
import org.firstinspires.ftc.teamcode.vision.HiveAim;
import org.firstinspires.ftc.teamcode.vision.HiveAimMath;
@Disabled

@TeleOp(name = "LLTest", group = "Test")
public class LLTest extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        Limelight3A limelight = hardwareMap.tryGet(Limelight3A.class,"limelight");


        RobotSystem robotSystem=new RobotSystem();
        robotSystem.init(hardwareMap);

      waitForStart();

      while(opModeIsActive()){
        telemetry.addData("isBlueAudience", robotSystem.hiveAim.isTipBlueAudience());
        telemetry.addData("isRedAudience", robotSystem.hiveAim.isTipRedAudience());
        telemetry.addData("isBlueStage",robotSystem.hiveAim.isTipBlueScoring());
        telemetry.addData("isRedStage", robotSystem.hiveAim.isTipRedScoring());
        telemetry.addData("dis",robotSystem.hiveAim.getdis() );

          telemetry.update();
      }


      robotSystem.hiveAim.stop();

    }
}
