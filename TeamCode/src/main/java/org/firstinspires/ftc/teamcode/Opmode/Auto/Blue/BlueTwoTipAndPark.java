package org.firstinspires.ftc.teamcode.Opmode.Auto.Blue;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.RaceAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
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
                        .splineToLinearHeading(new Pose2d(59, -13, Math.toRadians(0)), Math.toRadians(180));

        TrajectoryActionBuilder fromScoreToGarden =
                fromStartToScore
                        .endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(250))
                        .splineToLinearHeading(new Pose2d(68, -59, Math.toRadians(0)), Math.toRadians(0));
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
                        .splineToLinearHeading(new Pose2d(68, -59, Math.toRadians(0)), Math.toRadians(180));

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
                        .strafeToLinearHeading(new Vector2d(-47, -19), Math.toRadians(180))
                        .strafeToLinearHeading(new Vector2d(-59, -19), Math.toRadians(180));

        TrajectoryActionBuilder fromFlowerToSecondShootPose =
                fromSecondShootToFlower
                        .endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(0))
                        .splineToLinearHeading(new Pose2d(-47, -13, Math.toRadians(180)), Math.toRadians(0));

        TrajectoryActionBuilder fromSecondShootPoseToPark =
                fromFlowerToSecondShootPose
                        .endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(270))
                        .splineToLinearHeading(new Pose2d(-44, -60, Math.toRadians(180)), Math.toRadians(270));

        TrajectoryActionBuilder fromShootHiveUpToCloseFlower =
                fromGardenToCheckHive
                        .endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(200))
                        .splineToLinearHeading(new Pose2d(29, -62, Math.toRadians(270)), Math.toRadians(250));

        TrajectoryActionBuilder fromCloseFlowerToSecondShootPose =
                fromShootHiveUpToCloseFlower
                        .endTrajectory()
                        .fresh()
                        .setTangent(Math.toRadians(150))
                        .splineToSplineHeading(new Pose2d(-30, -34, Math.toRadians(180)), Math.toRadians(150))
                        .splineToSplineHeading(new Pose2d(-47, -13, Math.toRadians(180)), Math.toRadians(105));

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
        Action ActionFromCloseFlowerToSecondShootPose = fromCloseFlowerToSecondShootPose.build();
        // endregion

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
                                        robotSystem.transfer.transferRunningAction()),
                                new SleepAction(INTAKE_TRANSFER_TIME),
                                robotSystem.stopper.upAction(),
                                ActionIntakeFromGarden,
                                ActionGardenExitToReenter,
                                ActionGardenReenter,
                                ActionFromGardenToHiveCheck,
                                new SleepAction(1),
                                new ConditionalAction(
                                        () -> robotSystem.hiveAim.isTipBlueScoring(), // fix
                                        new SequentialAction(
                                                robotSystem.stopper.downAction(),
                                                new SleepAction(1),
                                                FlowerIntake.Down.down(),
                                                new ParallelAction(
                                                        robotSystem.intake.collectAction(),
                                                        robotSystem.transfer.transferRunningAction()),
                                                ActionFromShootHiveUpToCloseFlower,
                                                new SleepAction(1),
                                                FlowerIntake.Up.up(),
                                                ActionFromCloseFlowerToSecondShootPose,
                                                robotSystem.stopper.downAction(),
                                                new SleepAction(1),
                                                robotSystem.stopper.upAction(),
                                                // 5. intake, transfer run
                                                new ParallelAction(
                                                        robotSystem.intake.collectAction(),
                                                        robotSystem.transfer.transferRunningAction()),
                                                FlowerIntake.Down.down(),
                                                ActionFromSecondShootPoseToFlower,
                                                new SleepAction(0.5),
                                                FlowerIntake.Up.up(),
                                                ActionFromFlowerToSecondPose,
                                                robotSystem.stopper.downAction(),
                                                new SleepAction(0.3),
                                                ActionFromSecondShootPoseToPark),
                                        new SequentialAction(
                                                ActionFromCheckHiveToTurnPoint,
                                                FlowerIntake.Down.down(),
                                                robotSystem.stopper.downAction(),
                                                new SleepAction(1.5),
                                                new ParallelAction(
                                                        robotSystem.intake.collectAction(),
                                                        robotSystem.transfer.transferRunningAction()),
                                                ActionFromSecondShootPoseToFlower,
                                                new SleepAction(0.5),
                                                FlowerIntake.Up.up(),
                                                ActionFromFlowerToSecondPose,
                                                new SleepAction(1.5),
                                                ActionFromSecondShootPoseToPark)))));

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
