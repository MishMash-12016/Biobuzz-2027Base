package org.firstinspires.ftc.teamcode.Opmode.Auto.Red;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.RaceAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Librarys.MecanumDrive;
import org.firstinspires.ftc.teamcode.RobotSystem;
import org.firstinspires.ftc.teamcode.Subsystem.DriveTrain;
import org.firstinspires.ftc.teamcode.Subsystem.Intake;

@Config
@Autonomous(group = "AutonomousRed")
public class forward extends LinearOpMode {

    public static double Forward_Target_x = 6.7;  //:)

    @Override
    public void runOpMode() throws InterruptedException {


        // Init for the Drivetrain and establishing an Initial Position
        Pose2d startPose = new Pose2d(-68, -16, Math.toRadians(180));
        MecanumDrive drive = new MecanumDrive(hardwareMap, startPose);

        RobotSystem robotSystem = new RobotSystem();
        robotSystem.initAuto(hardwareMap);

        // Build trajectory to drive forward
        TrajectoryActionBuilder driveForward = drive.actionBuilder(startPose)

                .lineToX(Forward_Target_x);

        Action forwardAction = driveForward.build();

        telemetry.addData("Status", "Initialized. Ready to Start");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;
        Action route = new SequentialAction(
                forwardAction
        );

        try {
            Actions.runBlocking(
                    new RaceAction(
                            packet -> !isStopRequested(),
                            robotSystem.shooter.continuousAction(),
                            route
                    )
            );
        } finally {
            try {
                robotSystem.shooter.stop();
                Intake.stop();
                robotSystem.transfer.stop();
                robotSystem.flowerIntake.up();
                robotSystem.hiveAim.stop();
            } finally {
                DriveTrain.saveFinalAutoPose(drive);
            }
        }
    }
}

