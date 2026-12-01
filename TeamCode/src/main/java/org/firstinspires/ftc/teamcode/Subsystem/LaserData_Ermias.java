package org.firstinspires.ftc.teamcode.Subsystem;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.AnalogInput;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class LaserData {
    private static final double MAX_VOLTS = 3.3;
    private static final double MAX_DISTANCE_MM = 1000.0;

    private AnalogInput laserAnalog;
    //* 0.0V →   0 mm
    // * 3.3V → 1000 mm`

    public void init(HardwareMap hardwareMap){
        laserAnalog = hardwareMap.get(AnalogInput.class,"laserAnalogInput");
        double volts = laserAnalog.getVoltage();

        double vtomm=MAX_VOLTS/MAX_DISTANCE_MM;// 1 mm in volts
        double distnce= volts/vtomm; //distance in mm




    }


}
