package org.firstinspires.ftc.teamcode.Opmode.Auto.Red;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.RaceAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Actions.ConditionalAction;
import org.firstinspires.ftc.teamcode.Librarys.MecanumDrive;
import org.firstinspires.ftc.teamcode.RobotSystem;
import org.firstinspires.ftc.teamcode.Subsystem.FlowerIntake;

@Config
@Autonomous(group = "AutonomousRed")
public class RedTwoTipAndPark extends LinearOpMode {

    public static double SHOOTER_VELOCITY = 1145;
    public static double INTAKE_TRANSFER_TIME = 2.0;

    @Override
    public void runOpMode() throws InterruptedException {

        // Init for the Drivetrain and establishing an Initial Position
        Pose2d startPose = new Pose2d(62, -13, Math.toRadians(0));
        MecanumDrive drive = new MecanumDrive(hardwareMap, startPose);

        RobotSystem robotSystem = new RobotSystem();
        robotSystem.initAuto(hardwareMap);

        // region TRAJECTORY

        TrajectoryActionBuilder fromStartToScore =
                drive
                        .actionBuilder(new Pose2d(62, -13, Math.toRadians(0)))
                        .setTangent(Math.toRadians(180))
                        .splineToLinearHeading( new Pose2d(59, -13, Math.toRadians(0)),Math.toRadians(180));

        TrajectoryActionBuilder fromScoreToGarden =
                fromStartToScore.endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(250))
                        .splineToLinearHeading(new Pose2d(61, -61, Math.toRadians(0)), Math.toRadians(0));
        TrajectoryActionBuilder gardenexit =
                fromScoreToGarden.endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(180))
                        .splineToLinearHeading(new Pose2d(55,-61,Math.toRadians(0)),Math.toRadians(180));
        TrajectoryActionBuilder gardenagain=
                gardenexit.endTrajectory()
                        .fresh()
             .setTangent(Math.toRadians(0))
                .splineToLinearHeading(new Pose2d(61,-61,Math.toRadians(0)),Math.toRadians(180));



                TrajectoryActionBuilder fromGardenToCheckHive=
                gardenagain.endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(180))
                        .splineToLinearHeading(new Pose2d(43,-28,Math.toRadians(0)),Math.toRadians(180));

        TrajectoryActionBuilder fromCheckHiveToTurn=
                fromGardenToCheckHive.endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(180))
                        .splineToLinearHeading(new Pose2d(23,-41,Math.toRadians(0)),Math.toRadians(180))

                        .splineToSplineHeading(new Pose2d(-24, -42, Math.toRadians(0)),Math.toRadians(180));

        TrajectoryActionBuilder fromTurnPointToSecondShootPose=
                fromCheckHiveToTurn.endTrajectory()
                        .fresh()
                .splineToSplineHeading(new Pose2d(-53, -10, Math.toRadians(180)),Math.toRadians(180));

        Pose2d hiveDownFlowerPose = new Pose2d(-57, -28, Math.toRadians(0));
        Pose2d secondShootPose = new Pose2d(-50, -10, Math.toRadians(180));
        TrajectoryActionBuilder fromSecondShootToFlower =
                fromTurnPointToSecondShootPose.endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(180))

                        .splineToLinearHeading(new Pose2d(-68, -24, Math.toRadians(180)),Math.toRadians(180));

        TrajectoryActionBuilder fromFlowerToSecondShootPose=
                fromSecondShootToFlower.endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(0))

                        .splineToLinearHeading(new Pose2d(-50, -10, Math.toRadians(180)),Math.toRadians(0));

        TrajectoryActionBuilder fromSecondShootPoseToPark=
                fromFlowerToSecondShootPose.endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(270))

                        .splineToLinearHeading(new Pose2d(-44, -60, Math.toRadians(180)),Math.toRadians(270));


        TrajectoryActionBuilder fromCheckHiveToShooot=
                fromGardenToCheckHive.endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(75))
                        .splineToLinearHeading( new Pose2d(57, -10, Math.toRadians(0)), Math.toRadians(50))
                        .waitSeconds(0.3);

        TrajectoryActionBuilder fromShootHiveUpToCloseFlower =
                fromCheckHiveToShooot.endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(180))
                        .splineToLinearHeading(new Pose2d(34, -10, Math.toRadians(90)), Math.toRadians(180));

        TrajectoryActionBuilder fromCloseFlowerToGarden =
                fromShootHiveUpToCloseFlower.endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(270))
                        .splineToSplineHeading(new Pose2d(22, -60, Math.toRadians(90)), Math.toRadians(270));

        TrajectoryActionBuilder fromCloseFlowerToSecondShootPose =
                fromCloseFlowerToGarden.endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(180))
                        .splineToSplineHeading(new Pose2d(-30, -34, Math.toRadians(180)), Math.toRadians(100))
                        .splineToSplineHeading(new Pose2d(-52, -12, Math.toRadians(180)), Math.toRadians(180));

        // endregion

        // region MAKIG FOLLOW TRAJECTORY ACTION
        Action ActionFromStartToScore = fromStartToScore.build();
        Action ActionIntakeFromGarden = fromScoreToGarden.build();
        Action ActionGardenExitToReenter = gardenexit.build();
        Action ActionGardenReenter = gardenagain.build();
        Action ActionFromGardenToHiveCheck = fromGardenToCheckHive.build();

        Action ActionFromCheckHiveToTurnPoint = fromCheckHiveToTurn.build();
        Action ActionFromTurnPoseToSecondShootPose = fromTurnPointToSecondShootPose.build();
        Action ActionFromSecondShootPoseToFlower = fromSecondShootToFlower.build();
        Action ActionFromFlowerToSecondPose = fromFlowerToSecondShootPose.build();
        Action ActionFromSecondShootPoseToPark = fromSecondShootPoseToPark.build();

        Action ActionScoreIntakeFromGarden = fromCheckHiveToShooot.build();
        Action ActionFromShootHiveUpToCloseFlower = fromShootHiveUpToCloseFlower.build();
        Action ActionFromCloseFlowerToGarden = fromCloseFlowerToGarden.build();
        Action ActionFromCloseFlowerToSecondShootPose = fromCloseFlowerToSecondShootPose.build();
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
                        () -> robotSystem.hiveAim.isTipRedAudience(),//fix
                        new SequentialAction(
                            ActionScoreIntakeFromGarden,
                            robotSystem.stopper.downAction(),
                            new SleepAction(1),
                               FlowerIntake.Down.down(),
                                robotSystem.transfer.transferRunningAction(),//fix
                                robotSystem.intake.collectAction(),
                                ActionFromShootHiveUpToCloseFlower,
                                new SleepAction(0.5),
                                FlowerIntake.Up.up(),


                                ActionFromCloseFlowerToSecondShootPose,
                                robotSystem.stopper.downAction(),
                            new SleepAction(0.5),
                                robotSystem.stopper.upAction(),
                                // 5. intake, transfer run
                                new ParallelAction(
                                        robotSystem.intake.collectAction(),
                                        robotSystem.transfer.transferRunningAction()
                                ),
                                FlowerIntake.Down.down(),
                            ActionFromSecondShootPoseToFlower,

                                new SleepAction(0.5),
                                FlowerIntake.Up.up(),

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
                                FlowerIntake.Down.down(),
                                    ActionFromSecondShootPoseToFlower,

                                new SleepAction(0.5),
                                FlowerIntake.Up.up(),
                                    ActionFromFlowerToSecondPose,
                                new SleepAction(1.5),
                                        ActionFromSecondShootPoseToPark
                                )
                            )
                )
            )
        );

        robotSystem.shooter.stop();
    }

    //private Action collectFromFlowerAndReturn(RobotSystem robotSystem, Action returnToShootPose) {
   //     return new SequentialAction(
       //         new SleepAction(INTAKE_TRANSFER_TIME),
       //         flowerIntake.Up.up(),
      //          robotSystem.transfer.stopAction(),
        //        returnToShootPose,
       //         robotSystem.stopper.downAction(),
      //          robotSystem.transfer.transferRunningAction()
     //   );
    }

