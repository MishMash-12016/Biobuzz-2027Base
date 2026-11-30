package org.firstinspires.ftc.teamcode.Opmode.TeleOp;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

import org.firstinspires.ftc.teamcode.Subsystem.LaserData;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class ShowLaserDistance  {


    public void loop(){
        LaserData distance2=new LaserData();
        distance2.init(hardwareMap);
        telemetry.addData("Ditance_mm: ",distance2.getDistance());

    }



}
