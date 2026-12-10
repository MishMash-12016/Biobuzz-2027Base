package org.firstinspires.ftc.teamcode.Subsystem;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.command.SubsystemBase;

@Config
public class Stopper   extends SubsystemBase {
    private static Servo servo;
    private FtcDashboard Dashboard;
    public static double down = 0.6;
    public static double up = 0.9;

    public void init(HardwareMap hardwareMap ){
        Dashboard = FtcDashboard.getInstance();
        servo = hardwareMap.tryGet(Servo.class, "stopper");
        if (servo != null) {
            servo.scaleRange(0.0, 1.0);
        }
    }

    public void up (){
        if (servo != null) {
            servo.setPosition(up);
        }
    }

    public void printServoPosition() {
    }

    public static class Up implements Action{
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            if (servo != null) {
                servo.setPosition(up);
            }
            return false;
        }
        public static Action up(){
            return new Up();
        }
    }

    public void down(){
        if (servo != null) {
            servo.setPosition(down);
        }
    }
    public void setPosition(double position) {
        servo.setPosition(position);
    }

    public static class Down implements Action{
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            if (servo != null) {
                servo.setPosition(down);
            }
            return false;
        }
        public static Action down(){
            return new Down();
        }
    }

    public Action upAction() { return new Up(); }

    public Action downAction() { return new Down(); }

    public void PosePacket(){
        if (Dashboard == null || servo == null) return;
        TelemetryPacket posepacket = new TelemetryPacket();
        posepacket.put("Servo Position" , Stopper.servo.getPosition());
        posepacket.put("Servo Direction" , Stopper.servo.getDirection());
        Dashboard.sendTelemetryPacket(posepacket);
    }
}
