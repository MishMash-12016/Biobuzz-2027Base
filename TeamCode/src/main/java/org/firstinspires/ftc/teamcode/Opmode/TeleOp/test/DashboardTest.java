package org.firstinspires.ftc.teamcode.Opmode.TeleOp.test;


import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@Disabled
@TeleOp(name = "DashboardTest", group = "Test")
public class DashboardTest extends LinearOpMode {


    public static double Test = 0;

    private DcMotorEx Intake;

    @Override
    public void runOpMode()  {
        Intake = hardwareMap.get(DcMotorEx.class, "intake");

        telemetry = new MultipleTelemetry(telemetry , FtcDashboard.getInstance().getTelemetry());

        waitForStart();

        while (opModeIsActive()){

            Intake.setPower(Test);

            telemetry.addData("Power" , Intake.getPower());
            telemetry.addData("target Speed" , Test);
            telemetry.update();
        }

    }
}
