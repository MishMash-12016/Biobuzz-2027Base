package org.firstinspires.ftc.teamcode.Subsystem;

import static java.lang.Thread.sleep;

import androidx.annotation.NonNull;

import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.util.InterpLUT;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.controller.PIDFController;

@Config
public class Shooter  extends SubsystemBase {
    private DcMotorEx ShooterL;
    private DcMotorEx ShooterR;
    //1165
    public double targetVel;
    public static double OP_MODE_TARGET_VEL = 1680;
    private VoltageSensor voltageSensor;

    private PIDFController pidController;
    private FtcDashboard Dashboard;
    private boolean continuousActive = true;

    // Tunable via FTC Dashboard (must be public static double primitive)
    public static double IdealVoltage = 11.5;
    public static double KP = 0.065;
    public static double KI = 0;
    public static double KD = 0;
    public static double KF = 0.0007570;
    public static double KS = 0.0;
    InterpLUT lut = new InterpLUT();

    public Shooter() {}

    public Shooter(HardwareMap hardwareMap) {
        init(hardwareMap);
    }

    public void init(HardwareMap hardwareMap) {
        Dashboard = FtcDashboard.getInstance();
        ShooterL = hardwareMap.get(DcMotorEx.class, "ShooterL");
        ShooterR = hardwareMap.get(DcMotorEx.class, "ShooterR");

        ShooterL.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        ShooterL.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        ShooterR.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        ShooterL.setDirection(DcMotorSimple.Direction.FORWARD);
        ShooterR.setDirection(DcMotorSimple.Direction.FORWARD);

        ShooterL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        ShooterR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        pidController = new PIDFController(KP, KI, KD, KF);

        voltageSensor = hardwareMap.voltageSensor.iterator().next();

        // Adding each val with a key
//        lut.add(1.1, 0.2);
//        lut.add(2.7, .5);
//        lut.add(3.6, 0.75);
//        lut.add(4.1, 0.9);
//        lut.add(5, 1);
//        lut.createLUT();
    }

//    public double interpolate(double distance) {
//        return lut.get(distance);
//    }

    public void applyPIDF(double vel) {
        targetVel = vel;
        if (vel <= 0) {
            stop();
            return;
        }
        pidController.setP(KP);
        pidController.setI(KI);
        pidController.setD(KD);
        pidController.setF(KF);
        double pidfPower = pidController.calculate(ShooterL.getVelocity(), vel);
        double voltage = Math.max(voltageSensor.getVoltage(), 8.0);
        double power = Range.clip((KS + pidfPower) * IdealVoltage / voltage, 0.0, 1.0);
        ShooterL.setPower(power);
        ShooterR.setPower(power);
    }

    /** Spins Shooter to the given target velocity using PIDF. */
    public void spin(double vel) {
        applyPIDF(vel);
    }
    public boolean getToVel(double vel) {
        while (true){
            if (ShooterL.getVelocity() >= vel-50){
                return true;
            }
        }
    }

    public void setVoltage(double power) {
        ShooterL.setPower(power);
        if (ShooterR != null) {
            ShooterR.setPower(power);
        }
    }

    /** Stops both shooter motors. */
    public void stop() {
        ShooterL.setPower(0);
        if (ShooterR != null) {
            ShooterR.setPower(0);
        }
    }

    /** Sends velocity and PIDF telemetry to FTC Dashboard. */
    public void printVelocity() {
        TelemetryPacket velocityPacket = new TelemetryPacket();
        velocityPacket.put("ShooterL velocity (ticks/s)", ShooterL.getVelocity());
        velocityPacket.put("Target velocity (ticks/s)", targetVel);
        Dashboard.sendTelemetryPacket(velocityPacket);
    }

    public void reverse() {
        ShooterL.setPower(-1);
        ShooterR.setPower(-1);
    }

    public double getcorentspeed() {
        return ShooterL.getVelocity();
    }
    // ==================== Actions (Road Runner) ====================

    public class SpinAction implements Action {
        private final double vel;

        public SpinAction(double vel) {
            this.vel = vel;
        }

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            targetVel = vel;
            spin(vel);
            packet.put("shooterVelocity", ShooterL.getVelocity());
            packet.put("targetVelocity", vel);
            return false;
        }
    }

    public class SetVoltageAction implements Action {
        private final double power;

        public SetVoltageAction(double power) {
            this.power = power;
        }

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            setVoltage(power);
            packet.put("shooterPower", power);
            return false;
        }
    }

    public class StopAction implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            continuousActive = false;
            targetVel = 0;
            stop();
            packet.put("shooterVelocity", ShooterL != null ? ShooterL.getVelocity() : 0.0);
            return false;
        }
    }

    /** Continuous PIDF action intended to run in parallel with autonomous code. */
    public class ContinuousAction implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            if (!continuousActive) {
                stop();
                return false;
            }
            if (targetVel > 0) {
                applyPIDF(targetVel);
            } else {
                stop();
            }
            if (ShooterL != null) {
                packet.put("shooterVelocity", ShooterL.getVelocity());
            }
            packet.put("targetVelocity", targetVel);
            return true;
        }
    }

    public Action continuousAction() {
        continuousActive = true;
        return new ContinuousAction();
    }

    public Action spinAction(double vel) {
        return new SpinAction(vel);
    }

    public Action setVoltageAction(double power) {
        return new SetVoltageAction(power);
    }

    public Action stopAction() {
        return new StopAction();
    }

    /**
     * Non-blocking Road Runner Action that applies PIDF control and continues returning
     * {@code true} until the shooter reaches the target velocity (or safety timeout elapsed).
     */
//    public class WaitForVelocityAction implements Action {
//        private final double vel;
//        private final double tolerance;
//        private final double maxWaitSeconds;
//        private double startTime = -1;
//
//        public WaitForVelocityAction(double vel, double tolerance, double maxWaitSeconds) {
//            this.vel = vel;
//            this.tolerance = tolerance;
//            this.maxWaitSeconds = maxWaitSeconds;
//        }

//        public WaitForVelocityAction(double vel) {
//            this(vel, 50.0, 3.0);
//        }
//
//        @Override
//        public boolean run(@NonNull TelemetryPacket packet) {
//            if (startTime < 0) {
//                startTime = System.currentTimeMillis() / 1000.0;
//            }
//            targetVel = vel;
//            applyPIDF(vel);
//
//            double currentVel = ShooterL != null ? ShooterL.getVelocity() : 0;
//            double elapsed = (System.currentTimeMillis() / 1000.0) - startTime;
//
//            packet.put("shooterVelocity", currentVel);
//            packet.put("targetVelocity", vel);
//
//            // Finish when target velocity reached (within tolerance) OR timeout reached
//            if (currentVel >= vel - tolerance || elapsed >= maxWaitSeconds) {
//                return false; // Action complete, proceed to next action
//            }
//            return true; // Still accelerating
//        }
//    }
//
//    public Action waitForVelocityAction(double vel) {
//        return new WaitForVelocityAction(vel);
//    }

//    public Action waitForVelocityAction(double vel, double tolerance, double maxWaitSeconds) {
//        return new WaitForVelocityAction(vel, tolerance, maxWaitSeconds);
//    }
}
