package org.firstinspires.ftc.teamcode.Subsystem;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class LaserData_Yahel {
    private static final double MAX_VOLTS = 3.3;
    private static final double MAX_DISTANCE_MM = 1000.0;
    private static final double BALL_THRESHOLD_MM = 80.0; // מרחק סף לזיהוי כדור - יש להתאים לרובוט
    private static final int MAX_BALLS = 4;

    private AnalogInput laserAnalog;

    private boolean ballDetectedLastLoop = false;
    private int ballCount = 0;

    // * 0.0V ->   0 mm
    // * 3.3V -> 1000 mm

    public void init(HardwareMap hardwareMap) {
        laserAnalog = hardwareMap.get(AnalogInput.class, "laserAnalogInput");
    }

    public double getDistanceMm() {
        double volts = laserAnalog.getVoltage();
        double vtomm = MAX_VOLTS / MAX_DISTANCE_MM; // 1 mm in volts
        double distance = volts / vtomm; // distance in mm
        return distance;
    }

    // קוראים למתודה הזו בכל מחזור של ה-loop ב-OpMode
    public void update() {
        double distance = getDistanceMm();
        boolean ballPresentNow = distance < BALL_THRESHOLD_MM;

        if (ballPresentNow) {
            // סופרים רק ברגע שהכדור נכנס (כשבלולאה הקודמת לא היה כדור)
            if (!ballDetectedLastLoop) {
                ballCount++;
            }
            ballDetectedLastLoop = true;
        } else {

            ballDetectedLastLoop = false;
        }
    }

    public boolean shouldReverseIntake() {
        return ballCount >= MAX_BALLS;
    }

    public int getBallCount() {
        return ballCount;
    }

    public void reset() {
        ballCount = 0;
        ballDetectedLastLoop = false;
    }
}