package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Subsystem.DriveTrain;
import org.firstinspires.ftc.teamcode.Subsystem.FlowerIntake;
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
    public FlowerIntake flowerIntake;
    public HiveAim aprilTag;
    public HiveAim hiveAim;

    public void init(HardwareMap hardwareMap) {
        initAuto(hardwareMap);
    }

    public void initTele(HardwareMap hardwareMap) {
        driveTrain = new DriveTrain();
        driveTrain.init(hardwareMap);

        initAuto(hardwareMap);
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

        aprilTag = new HiveAim();
        aprilTag.init(hardwareMap);
        hiveAim = aprilTag;
        flowerIntake= new FlowerIntake();
        flowerIntake.init(hardwareMap);
    }
}
