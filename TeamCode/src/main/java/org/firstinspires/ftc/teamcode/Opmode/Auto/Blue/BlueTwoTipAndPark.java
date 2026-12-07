
package org.firstinspires.ftc.teamcode.Opmode.Auto.Blue;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Actions.ConditionalAction;
import org.firstinspires.ftc.teamcode.Librarys.MecanumDrive;
import org.firstinspires.ftc.teamcode.RobotSystem;

@Config
@Autonomous(group = "AutonomousBlue")
public class BlueTwoTipAndPark extends LinearOpMode {

    public static double SHOOTER_VELOCITY = 1143;
    public static double INTAKE_TRANSFER_TIME = 2.0;

    @Override
    public void runOpMode() throws InterruptedException {

        // Init for the Drivetrain and establishing an Initial Position
        Pose2d startPose = new Pose2d(-62, 13, Math.toRadians(180));
        MecanumDrive drive = new MecanumDrive(hardwareMap, startPose);

        RobotSystem robotSystem = new RobotSystem();
        robotSystem.initAuto(hardwareMap);

        // region TRAJECTORY

        TrajectoryActionBuilder fromStartToScore =
                drive
                        .actionBuilder(new Pose2d(-62, 13, Math.toRadians(180)))
                        .setTangent(Math.toRadians(0))
                        .splineToLinearHeading( new Pose2d(-59, 13, Math.toRadians(180)),Math.toRadians(0));

        TrajectoryActionBuilder fromScoreToGarden =
                fromStartToScore.endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(70))
                        .splineToLinearHeading(new Pose2d(-61, 62, Math.toRadians(180)), Math.toRadians(180));
        TrajectoryActionBuilder gardenexit =
                fromScoreToGarden.endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(0))
                        .splineToLinearHeading(new Pose2d(-58, 61, Math.toRadians(180)),Math.toRadians(0));
        TrajectoryActionBuilder gardenagain=
                gardenexit.endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(180))
                        .splineToLinearHeading(new Pose2d(-61, 61, Math.toRadians(180)),Math.toRadians(0));



        TrajectoryActionBuilder fromGardenToCheckHive=
                gardenagain.endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(0))
                        .splineToLinearHeading(new Pose2d(-43, 28, Math.toRadians(180)),Math.toRadians(0));

        TrajectoryActionBuilder fromCheckHiveToTurn=
                fromGardenToCheckHive.endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(0))
                        .splineToLinearHeading(new Pose2d(-23, 41, Math.toRadians(180)),Math.toRadians(0))

                        .splineToSplineHeading(new Pose2d(24, 42, Math.toRadians(180)),Math.toRadians(0));

        TrajectoryActionBuilder fromTurnPointToSecondShootPose=
                fromCheckHiveToTurn.endTrajectory()
                        .fresh()
                        .splineToSplineHeading(new Pose2d(53, 10, Math.toRadians(360)),Math.toRadians(0));

        TrajectoryActionBuilder fromSecondShootToFlower =
                fromTurnPointToSecondShootPose.endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(0))

                        .splineToLinearHeading(new Pose2d(68, 24, Math.toRadians(360)),Math.toRadians(0));

        TrajectoryActionBuilder fromFlowerToSecondShootPose=
                fromSecondShootToFlower.endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(180))

                        .splineToLinearHeading(new Pose2d(50, 10, Math.toRadians(360)),Math.toRadians(180));

        TrajectoryActionBuilder fromSecondShootPoseToPark=
                fromFlowerToSecondShootPose.endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(90))

                        .splineToLinearHeading(new Pose2d(44, 60, Math.toRadians(360)),Math.toRadians(90));


        TrajectoryActionBuilder fromCheckHiveToShooot=
                fromGardenToCheckHive.endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(255))
                        .splineToLinearHeading( new Pose2d(-57, 10, Math.toRadians(180)), Math.toRadians(230))
                        .waitSeconds(0.3);

        TrajectoryActionBuilder fromShootHiveUpToSecondPosition=
                fromCheckHiveToShooot.endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(0))
                        .splineToSplineHeading(new Pose2d(-23, 2, Math.toRadians(360)), Math.toRadians(0))

                        .splineToSplineHeading(new Pose2d(47, 2, Math.toRadians(360)), Math.toRadians(0));

        TrajectoryActionBuilder fromOtherSideIfHiveWasUpToFlower=
                fromShootHiveUpToSecondPosition.endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(0))
                        .splineToLinearHeading(new Pose2d(65.6, 21.6, Math.toRadians(360)), Math.toRadians(0));

        // endregion

        // region MAKIG FOLLOW TRAJECTORY ACTION
        Action ActionFromStartToScore = fromStartToScore.build();
        Action ActionIntakeFromGarden = fromScoreToGarden.build();
        Action ActionGardenExitToReenter=gardenexit.build();
        Action ActionGardenReenter=gardenagain.build();
        Action ActionFromGardenToHiveCheck = fromGardenToCheckHive.build();

        Action ActionFromCheckHiveToTurnPoint = fromCheckHiveToTurn.build();
        Action ActionFromTurnPoseToSecondShootPose = fromTurnPointToSecondShootPose.build();
        Action ActionFromSecondShootPoseToFlower = fromSecondShootToFlower.build();
        Action ActionFromFlowerToSecondPose=fromFlowerToSecondShootPose.build();
        Action ActionFromSecondShootPoseToPark=fromSecondShootPoseToPark.build();

        Action ActionScoreIntakeFromGarden = fromCheckHiveToShooot.build();
        Action ActionFromShootHiveUpToSecondPosition= fromShootHiveUpToSecondPosition.build();
        Action ActionFromOtherSideIfHiveWasUpToFlower=fromOtherSideIfHiveWasUpToFlower.build();
        //endregion

        telemetry.addData("Status", "Initialized. Ready to Start");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        Actions.runBlocking(
                new ParallelAction(
                        // Continuous PIDF shooter action running in parallel with all other actions
                        robotSystem.shooter.continuousAction(),

                        // Main autonomous sequence
                        new SequentialAction(
                                // 1. stopper up
                                robotSystem.stopper.upAction(),

                                // 2. shooter spin (switches targetVel to SHOOTER_VELOCITY)
                                robotSystem.shooter.spinAction(SHOOTER_VELOCITY),

                                ActionFromStartToScore,

                                // 3. wait until shooter gets to target velocity
                                robotSystem.shooter.waitForVelocityAction(SHOOTER_VELOCITY),

                                // 4. stopper down
                                robotSystem.stopper.downAction(),

                                // 5. intake, transfer run
                                new ParallelAction(
                                        robotSystem.intake.collectAction(),
                                        robotSystem.transfer.transferRunningAction()
                                ),

                                new SleepAction(INTAKE_TRANSFER_TIME),

                                robotSystem.stopper.upAction(),
                                robotSystem.intake.collectAction(),

                                ActionIntakeFromGarden,

                                ActionGardenExitToReenter,

                                ActionGardenReenter,

                                ActionFromGardenToHiveCheck,

                                new SleepAction(1),

                                new ConditionalAction(
                                        () -> robotSystem.hiveAim.isTipBlueScoring(),
                                        new SequentialAction(
                                                ActionScoreIntakeFromGarden,
                                                robotSystem.stopper.downAction(),
                                                new SleepAction(0.5),
                                                ActionFromShootHiveUpToSecondPosition,

                                                // 5. intake, transfer run
                                                new ParallelAction(
                                                        robotSystem.intake.collectAction(),
                                                        robotSystem.transfer.transferRunningAction()
                                                ),

                                                ActionFromOtherSideIfHiveWasUpToFlower,

                                                new SleepAction(INTAKE_TRANSFER_TIME),

                                                robotSystem.transfer.stopAction(),

                                                ActionFromFlowerToSecondPose,

                                                robotSystem.stopper.downAction(),

                                                new SleepAction(0.3),

                                                ActionFromSecondShootPoseToPark
                                        ),
                                        new SequentialAction(

                                                ActionFromCheckHiveToTurnPoint,

                                                ActionFromTurnPoseToSecondShootPose,

                                                robotSystem.stopper.downAction(),
                                                new SleepAction(1),

                                                new ParallelAction(
                                                        robotSystem.intake.collectAction(),
                                                        robotSystem.transfer.transferRunningAction()
                                                ),

                                                //      ActionFromSecondShootPoseToFlower,
                                                //      new SleepAction(INTAKE_TRANSFER_TIME),
                                                //     new ParallelAction(
                                                //       robotSystem.transfer.stopAction(),
                                                //        robotSystem.stopper.upAction()
                                                //  ActionFromFlowerToSecondPose,
                                                //   robotSystem.stopper.downAction(),
                                                //      ),
                                                new SleepAction(1.5),
                                                ActionFromSecondShootPoseToPark
                                        )
                                )
                        )
                )
        );

        robotSystem.shooter.stop();
    }

}





