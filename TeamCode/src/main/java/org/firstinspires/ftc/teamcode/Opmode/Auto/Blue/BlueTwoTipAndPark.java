
package org.firstinspires.ftc.teamcode.Opmode.Auto.Blue;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.InstantAction;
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
import org.firstinspires.ftc.teamcode.Subsystem.DriveTrain;
import org.firstinspires.ftc.teamcode.Subsystem.FlowerIntake;
import org.firstinspires.ftc.teamcode.Subsystem.Intake;

@Config
@Autonomous(group = "AutonomousBlue")
public class BlueTwoTipAndPark extends LinearOpMode {

    public static double SHOOTER_VELOCITY = 1138;
    public static double INTAKE_TRANSFER_TIME = 2.0 ;

    @Override
    public void runOpMode() throws InterruptedException {

        // Init for the Drivetrain and establishing an Initial Position
        Pose2d startPose = new Pose2d(-62, 13, Math.toRadians(180));
        DriveTrain.clearSavedAutoPose();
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

        Pose2d hiveDownFlowerPose = new Pose2d(56.1471, 30, Math.toRadians(160));
        Pose2d secondShootPose = new Pose2d(50, 10, Math.toRadians(360));
        TrajectoryActionBuilder fromSecondShootToFlower =
                fromTurnPointToSecondShootPose.endTrajectory()
                        .fresh()
                        .strafeToLinearHeading(hiveDownFlowerPose.position, hiveDownFlowerPose.heading);

        TrajectoryActionBuilder fromFlowerToSecondShootPose =
                fromSecondShootToFlower.endTrajectory()
                        .fresh()
                        .strafeToLinearHeading(secondShootPose.position, secondShootPose.heading);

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
                        .setTangent(Math.toRadians(90))
                        .splineToLinearHeading(new Pose2d(60, 30, Math.toRadians(360)), Math.toRadians(0));

        TrajectoryActionBuilder fromHiveUpFlowerToSecondShootPose =
                fromOtherSideIfHiveWasUpToFlower.endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(180))
                        .splineToLinearHeading(secondShootPose, Math.toRadians(270));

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

        Action route = new SequentialAction(
                                FlowerIntake.Up.up(),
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

                                                robotSystem.stopper.upAction(),
                                                FlowerIntake.Down.down(),
                                                new SleepAction(FlowerIntake.LOWERING_TIME_SECONDS),
                                                ActionFromOtherSideIfHiveWasUpToFlower,
                                                collectFromFlowerAndReturn(robotSystem, fromHiveUpFlowerToSecondShootPose.build()),

                                                new SleepAction(0.3),

                                                ActionFromSecondShootPoseToPark
                                        ),
                                        new SequentialAction(

                                                ActionFromCheckHiveToTurnPoint,

                                                ActionFromTurnPoseToSecondShootPose,

                                                robotSystem.stopper.downAction(),
                                                new SleepAction(1),

                                                robotSystem.stopper.upAction(),
                                                FlowerIntake.Down.down(),
                                                new SleepAction(FlowerIntake.LOWERING_TIME_SECONDS),
                                                ActionFromSecondShootPoseToFlower,
                                                collectFromFlowerAndReturn(robotSystem, ActionFromFlowerToSecondPose),
                                                new SleepAction(1.5),
                                                ActionFromSecondShootPoseToPark
                                        )
                                ),
                                new InstantAction(() -> DriveTrain.saveParkingPose(drive))
                        );

        try {
            Actions.runBlocking(new RaceAction(packet -> !isStopRequested(),
                    robotSystem.shooter.continuousAction(), route));
        } finally {
            robotSystem.shooter.stop();
            Intake.stop();
            robotSystem.transfer.stop();
            robotSystem.flowerIntake.up();
            robotSystem.hiveAim.stop();
        }
    }

    private Action collectFromFlowerAndReturn(RobotSystem robotSystem, Action returnToShootPose) {
        return new SequentialAction(
                new SleepAction(INTAKE_TRANSFER_TIME),
                FlowerIntake.Up.up(),
                robotSystem.transfer.stopAction(),
                returnToShootPose,
                robotSystem.stopper.downAction(),
                robotSystem.transfer.transferRunningAction()
        );
    }

}





