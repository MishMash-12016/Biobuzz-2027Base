package org.firstinspires.ftc.teamcode.Opmode.Auto.Blue;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.AccelConstraint;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.PathBuilder;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.RaceAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.VelConstraint;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Actions.ConditionalAction;
import org.firstinspires.ftc.teamcode.Librarys.MecanumDrive;
import org.firstinspires.ftc.teamcode.RobotSystem;
import org.firstinspires.ftc.teamcode.Subsystem.DriveTrain;
import org.firstinspires.ftc.teamcode.Subsystem.FlowerIntake;
import org.firstinspires.ftc.teamcode.Subsystem.Intake;

@Config
@Autonomous(group = "AutonomousBlue")
public class teambetterthanusblue extends LinearOpMode {

    public static double SHOOTER_VELOCITY = 1650;
    public static double INTAKE_TRANSFER_TIME = 2.0;


    @Override
    public void runOpMode() throws InterruptedException {

        // Init for the Drivetrain and establishing an Initial Position
        Pose2d startPose = new Pose2d(-68, -16, Math.toRadians(180));
        MecanumDrive drive = new MecanumDrive(hardwareMap, startPose);
        VelConstraint slowdrive=new TranslationalVelConstraint(30.0);
        AccelConstraint slowaccsel=new ProfileAccelConstraint(-15.0,15.0);

        RobotSystem robotSystem = new RobotSystem();
        robotSystem.initAuto(hardwareMap);
        TrajectoryActionBuilder fromStartToScoreTwo =
                drive
                        .actionBuilder(startPose)
                        .setTangent(Math.toRadians(0))
                        .splineToLinearHeading(new Pose2d(-59, -16, Math.toRadians(180)), Math.toRadians(0));
        TrajectoryActionBuilder fromSecondShootPoseToPark =
                fromStartToScoreTwo.endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(90))
                        .splineToLinearHeading(new Pose2d(-44, -62, Math.toRadians(0)), Math.toRadians(90),slowdrive,slowaccsel);


        Action ActionFromStartPoseToShoot = fromStartToScoreTwo.build();
        Action ActionFromShootPoseToPark = fromSecondShootPoseToPark.build();
        // endregion

        telemetry.addData("Status", "Initialized. Ready to Start");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        Action route = new SequentialAction(
                robotSystem.stopper.upAction(),
                FlowerIntake.Up.up(),
                ActionFromStartPoseToShoot,
                robotSystem.stopper.downAction(),
                new RaceAction(
                        packet -> !robotSystem.hiveAim.isTipBlueAudience() || getRuntime() > 20
                ),
                new SleepAction(3),
                robotSystem.shooter.spinAction(SHOOTER_VELOCITY),
                new SleepAction(1.5),
                robotSystem.intake.collectAction(),
                robotSystem.transfer.runTransfer(),
                new SleepAction(1.5),

                ActionFromShootPoseToPark


        );
        Actions.runBlocking(
                new RaceAction(
                        packet -> !isStopRequested(),
                        robotSystem.shooter.continuousAction(),
                        route
                ));
        try {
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



    }}