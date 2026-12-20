package org.firstinspires.ftc.teamcode.Opmode.Auto.Blue;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.AccelConstraint;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.ParallelAction;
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
public class BlueTwoTipAndPark extends LinearOpMode {

    public static double SHOOTER_VELOCITY = 1650;
    public static double INTAKE_TRANSFER_TIME = 2.0;

    @Override
    public void runOpMode() throws InterruptedException {

        // Init for the Drivetrain and establishing an Initial Position
        Pose2d startPose = new Pose2d(62, -13, Math.toRadians(0));
        MecanumDrive drive = new MecanumDrive(hardwareMap, startPose);
        VelConstraint slowdrive=new TranslationalVelConstraint(30.0);
        AccelConstraint slowaccsel=new ProfileAccelConstraint(-15.0,15.0);

        RobotSystem robotSystem = new RobotSystem();
        robotSystem.initAuto(hardwareMap);

        // region TRAJECTORY

        TrajectoryActionBuilder fromStartToScore =
                drive
                        .actionBuilder(new Pose2d(62, -13, Math.toRadians(0)))
                        .setTangent(Math.toRadians(180))
                        .splineToLinearHeading(new Pose2d(59, -13, Math.toRadians(0)), Math.toRadians(180));

        TrajectoryActionBuilder fromScoreToGarden =
                fromStartToScore.endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(250))
                        .splineToLinearHeading(new Pose2d(59, -62, Math.toRadians(0)), Math.toRadians(0));
        TrajectoryActionBuilder gardenexit =
                fromScoreToGarden
                        .endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(180))
                        .splineToLinearHeading(new Pose2d(55, -59, Math.toRadians(0)), Math.toRadians(180));
        TrajectoryActionBuilder gardenagain =
                gardenexit
                        .endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(0))
                        .splineToLinearHeading(new Pose2d(59, -62, Math.toRadians(0)), Math.toRadians(180),slowdrive,slowaccsel);

        TrajectoryActionBuilder fromGardenToCheckHive =
                gardenagain
                        .endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(180))
                        .splineToLinearHeading(new Pose2d(55, -13, Math.toRadians(0)), Math.toRadians(0));

        TrajectoryActionBuilder fromCheckHiveToTurn =
                fromGardenToCheckHive
                        .endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(180))
                        .splineToSplineHeading(new Pose2d(23, -41, Math.toRadians(180)), Math.toRadians(180))
                        .splineToSplineHeading(new Pose2d(-24, -42, Math.toRadians(180)), Math.toRadians(180))
                        .splineToLinearHeading(new Pose2d(-47, -10, Math.toRadians(180)), Math.toRadians(115));

        // Pose2d hiveDownFlowerPose = new Pose2d(-57, -28, Math.toRadians(0));
        // Pose2d secondShootPose = new Pose2d(-50, -10, Math.toRadians(180));
        TrajectoryActionBuilder fromSecondShootToFlower =
                fromCheckHiveToTurn
                        .endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(180))
                        .strafeToLinearHeading(new Vector2d(-47, -20), Math.toRadians(180),slowdrive,slowaccsel)
                        .strafeToLinearHeading(new Vector2d(-58, -20), Math.toRadians(180),slowdrive,slowaccsel);

        TrajectoryActionBuilder fromFlowerToSecondShootPose =
                fromSecondShootToFlower
                        .endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(0))
                        .splineToLinearHeading(new Pose2d(-50, -13, Math.toRadians(180)), Math.toRadians(0));

        TrajectoryActionBuilder fromSecondShootPoseToPark =
                fromFlowerToSecondShootPose
                        .endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(270))
                        .splineToLinearHeading(new Pose2d(-44, -60, Math.toRadians(180)), Math.toRadians(270),slowdrive,slowaccsel);

        TrajectoryActionBuilder fromShootHiveUpToCloseFlower =
                fromGardenToCheckHive
                        .endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(200))
                        .splineToLinearHeading(new Pose2d(17, -60, Math.toRadians(270)), Math.toRadians(250),slowdrive,slowaccsel);

        TrajectoryActionBuilder fromCloseFlowerExitAndReenter=
                fromShootHiveUpToCloseFlower.endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(90))
                        .splineToLinearHeading(new Pose2d(17, -50, Math.toRadians(270)), Math.toRadians(90));

        TrajectoryActionBuilder fromCloseFlowerEnter=
                fromCloseFlowerExitAndReenter.endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(270))
                        .splineToLinearHeading(new Pose2d(17, -57, Math.toRadians(270)), Math.toRadians(90));


        TrajectoryActionBuilder fromCloseFlowerToSecondShootPose =
                fromCloseFlowerEnter
                        .endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(150))
                        .splineToSplineHeading(new Pose2d(-30, -34, Math.toRadians(180)), Math.toRadians(150))
                        .splineToSplineHeading(new Pose2d(-52, -13, Math.toRadians(180)), Math.toRadians(105));

        // endregion

        // region MAKIG FOLLOW TRAJECTORY ACTION
        Action ActionFromStartToScore = fromStartToScore.build();
        Action ActionIntakeFromGarden = fromScoreToGarden.build();
        Action ActionGardenExitToReenter = gardenexit.build();
        Action ActionGardenReenter = gardenagain.build();
        Action ActionFromGardenToHiveCheck = fromGardenToCheckHive.build();

        Action ActionFromCheckHiveToTurnPoint = fromCheckHiveToTurn.build();
        Action ActionFromSecondShootPoseToFlower = fromSecondShootToFlower.build();
        Action ActionFromFlowerToSecondPose = fromFlowerToSecondShootPose.build();
        Action ActionFromSecondShootPoseToPark = fromSecondShootPoseToPark.build();

        Action ActionFromShootHiveUpToCloseFlower = fromShootHiveUpToCloseFlower.build();
        Action ActionCloseFlowerExit=fromCloseFlowerExitAndReenter.build();
        Action ActionCloseFlowerEnter=fromCloseFlowerEnter.build();
        Action ActionFromCloseFlowerToSecondShootPose = fromCloseFlowerToSecondShootPose.build();
        // endregion

        telemetry.addData("Status", "Initialized. Ready to Start");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        Action route = new SequentialAction(
                robotSystem.stopper.upAction(),
                FlowerIntake.Up.up(),
                robotSystem.shooter.spinAction(SHOOTER_VELOCITY),
                ActionFromStartToScore,
                new SleepAction(1),
                robotSystem.stopper.downAction(),
                robotSystem.intake.collectAction(),
                robotSystem.transfer.runTransfer(),
                new SleepAction(3),
                robotSystem.stopper.upAction(),
                robotSystem.intake.collectAction(),
                robotSystem.transfer.runTransfer(),
                ActionIntakeFromGarden,
                ActionGardenExitToReenter,
                ActionGardenReenter,
                ActionFromGardenToHiveCheck,
                new SleepAction(2),
                new ConditionalAction(
                        () -> robotSystem.hiveAim.isTipBlueScoring(),
                        new SequentialAction(
                                robotSystem.intake.collectAction(),
                                robotSystem.transfer.runTransfer(),
                                robotSystem.stopper.downAction(),
                                new SleepAction(1),
                                robotSystem.stopper.upAction(),
                                FlowerIntake.Down.down(),
                                ActionFromShootHiveUpToCloseFlower,
                                ActionCloseFlowerExit,
                                ActionCloseFlowerEnter,
                                ActionFromCloseFlowerToSecondShootPose,
                                FlowerIntake.Up.up(),
                                robotSystem.stopper.downAction(),
                                new SleepAction(1),
                                robotSystem.stopper.upAction(),
                                //   FlowerIntake.Down.down(),
                                //    robotSystem.intake.collectAction(),
                                //   robotSystem.transfer.runTransfer(),
                                //  ActionFromSecondShootPoseToFlower,
                                //    ActionFromFlowerToSecondPose,
                                //   FlowerIntake.Up.up(),
                                //     robotSystem.intake.collectAction(),
                                //     robotSystem.transfer.runTransfer(),
                                //     robotSystem.stopper.downAction(),

                                //   new SleepAction(1),
                                ActionFromSecondShootPoseToPark
                        ),
                        new SequentialAction(
                                ActionFromCheckHiveToTurnPoint,
                                FlowerIntake.Down.down(),
                                robotSystem.intake.collectAction(),
                                robotSystem.transfer.runTransfer(),
                                robotSystem.stopper.downAction(),
                                new SleepAction(1),
                                robotSystem.stopper.upAction(),
                                FlowerIntake.Down.down(),
                                robotSystem.intake.collectAction(),
                                robotSystem.transfer.runTransfer(),
                                ActionFromSecondShootPoseToFlower,
                                ActionFromFlowerToSecondPose,
                                FlowerIntake.Up.up(),
                                robotSystem.stopper.downAction(),
                                new SleepAction(1.5),
                                ActionFromSecondShootPoseToPark
                        )
                )
        );

        Actions.runBlocking(
                new RaceAction(
                        packet -> !isStopRequested(),
                        robotSystem.shooter.continuousAction(),
                        route
                )
        );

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
    }
}

// private Action collectFromFlowerAndReturn(RobotSystem robotSystem, Action returnToShootPose)
// {
//     return new SequentialAction(
//         new SleepAction(INTAKE_TRANSFER_TIME),
//         flowerIntake.Up.up(),
//          robotSystem.transfer.stopAction(),
//        returnToShootPose,
//         robotSystem.stopper.downAction(),
//          robotSystem.transfer.transferRunningAction()
//   );
