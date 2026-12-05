package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Subsystem.DriveTrain;
import org.firstinspires.ftc.teamcode.Subsystem.Intake;
import org.firstinspires.ftc.teamcode.Subsystem.Shooter;
import org.firstinspires.ftc.teamcode.Subsystem.Stopper;
import org.firstinspires.ftc.teamcode.Subsystem.Transfer;
import org.firstinspires.ftc.teamcode.vision.HiveAim;


public class RobotSystem {
    public DriveTrain driveTrain;
    public Intake intake;
    public Shooter shooter;
    public Stopper stopper;
    public Transfer transfer;
    public HiveAim hiveAim;
    Limelight3A limelight = hardwareMap.tryGet(Limelight3A.class,"limelight");


    public void initTele(HardwareMap hardwareMap) {
        driveTrain = new DriveTrain();
        driveTrain.init(hardwareMap);

        intake = new Intake();
        intake.init(hardwareMap);

        shooter = new Shooter();
        shooter.init(hardwareMap);

        stopper = new Stopper();
        stopper.init(hardwareMap);

        transfer = new Transfer();
        transfer.init(hardwareMap);

        hiveAim = new HiveAim(limelight);
        hiveAim.init(hardwareMap);
    }

    public void initAuto(HardwareMap hardwareMap) {
        intake = new Intake();
        intake.init(hardwareMap);

        shooter = new Shooter();
        shooter.init(hardwareMap);

        stopper = new Stopper();
        stopper.init(hardwareMap);

        transfer = new Transfer();
        transfer.init(hardwareMap);

        hiveAim = new HiveAim(limelight);
        hiveAim.init(hardwareMap);
    }

}
