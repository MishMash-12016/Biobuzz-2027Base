package org.firstinspires.ftc.teamcode.Subsystem;

import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class LaserData_Yahel {
    private static final int MAX_BALLS_IN = 4;

    private DigitalChannel intakeSensor;
    private DigitalChannel shooterSensor;

    private int ballIn = 0;
    private int ballOut = 0;

    private boolean wasIntakeDetected = false;
    private boolean wasShooterDetected = false;

    public static int getMaxBallsIn() {
        return MAX_BALLS_IN;
    }

    public void init(HardwareMap hardwareMap) {
        intakeSensor = hardwareMap.get(DigitalChannel.class, "laserSensor");
        intakeSensor.setMode(DigitalChannel.Mode.INPUT);

        shooterSensor = hardwareMap.get(DigitalChannel.class, "shooterLaserSensor");
        shooterSensor.setMode(DigitalChannel.Mode.INPUT);

        reset();
    }

    public boolean isBallInDetected() {
        if (intakeSensor == null) return false;
        return intakeSensor.getState();
    }

    public boolean isBallOutDetected() {
        if (shooterSensor == null) return false;
        return shooterSensor.getState();
    }

    public void update() {
        boolean intakeDetected = isBallInDetected();
        boolean shooterDetected = isBallOutDetected();

        if (intakeDetected && !wasIntakeDetected) {
            ballIn++;
            if (ballIn >= MAX_BALLS_IN) {
                Intake.stop();
            }
        }

        if (shooterDetected && !wasShooterDetected) {
            ballOut++;
        }

        wasIntakeDetected = intakeDetected;
        wasShooterDetected = shooterDetected;
    }




    public int getBallIn() {
        return ballIn;
    }
    public boolean fullsicle() {


        if (ballIn > 0 && ballOut >= ballIn) {
            return true;
        }
        return false;
    }
    public int getBallOut() {
        return ballOut;
    }

    public int getBallsInside() {
        return Math.max(0, ballIn - ballOut);
    }

    public void reset() {
        ballIn = 0;
        ballOut = 0;
        wasIntakeDetected = isBallInDetected();
        wasShooterDetected = isBallOutDetected();
    }

    public void setBallOut(int ballOut) {
        this.ballOut = ballOut;
    }
}
