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

import org.firstinspires.ftc.teamcode.Librarys.MecanumDrive;
import org.firstinspires.ftc.teamcode.RobotSystem;
import org.firstinspires.ftc.teamcode.Subsystem.DriveTrain;
import org.firstinspires.ftc.teamcode.Subsystem.Intake;

@Config
@Autonomous(group = "AutonomousRed")
public class RedOneTipAndPark extends LinearOpMode {

  public static double SHOOTER_VELOCITY = 1135;
  public static double WAIT_SHOOTER_SPIN = 1.5;
  public static double INTAKE_TRANSFER_TIME = 2.0;

  @Override
  public void runOpMode() throws InterruptedException {

    // Init for the Drivetrain and establishing an Initial Position
    Pose2d startPose = new Pose2d(62, -13, Math.toRadians(0));
    Pose2d shootPose = new Pose2d(61, -13, Math.toRadians(0));
    DriveTrain.clearSavedAutoPose();
    MecanumDrive drive = new MecanumDrive(hardwareMap, startPose);

    RobotSystem robotSystem = new RobotSystem();
    robotSystem.initAuto(hardwareMap);

    // region TRAJECTORY

    TrajectoryActionBuilder fromStartToScore =
            drive
                    .actionBuilder(startPose)
                    .setTangent(180)
                    .splineToLinearHeading(shootPose, Math.toRadians(180));

    TrajectoryActionBuilder FromScoreToGarden =
            drive
                    .actionBuilder(shootPose)
                    .setTangent(Math.toRadians(250))
                    .splineToLinearHeading(new Pose2d(61, -60.5, Math.toRadians(0)), Math.toRadians(0));

    TrajectoryActionBuilder fromGardenToShoot =
            FromScoreToGarden.endTrajectory()
                    .fresh()
                    .setTangent(Math.toRadians(180))
                    .splineToLinearHeading(shootPose, Math.toRadians(50))
                    .waitSeconds(0.3);

    TrajectoryActionBuilder fromShootToPark =
            fromGardenToShoot.endTrajectory()
                    .fresh()
                    .setTangent(Math.toRadians(240))
                    .splineToLinearHeading(new Pose2d(-24, -56, 0), Math.toRadians(180));

    // endregion

    telemetry.addData("Status", "Initialized. Ready to Start");
    telemetry.update();

    Action ActionFromStartToScore = fromStartToScore.build();
    Action ActionIntakeFromGarden = FromScoreToGarden.build();
    Action ActionScoreIntakeFromGarden = fromGardenToShoot.build();
    Action ActionPark = fromShootToPark.build();

    waitForStart();

    if (isStopRequested()) return;

    Action route = new SequentialAction(
                    // 1. stopper up
                    robotSystem.stopper.upAction(),

                    // 2. shooter spin (switches targetVel to SHOOTER_VELOCITY)
                    robotSystem.shooter.spinAction(SHOOTER_VELOCITY),

                    ActionFromStartToScore,

                    // 3. wait (time for shooter to accelerate to speed)
                    // TODO: wait until shooter get to vel
                    new SleepAction(4),

                    // 4. stopper down
                    robotSystem.stopper.downAction(),

                    // 5. intake, transfer run
                    new ParallelAction(
                            robotSystem.intake.collectAction(),
                            robotSystem.transfer.transferRunningAction()),

                    new SleepAction(INTAKE_TRANSFER_TIME),

                    new ParallelAction(
                            robotSystem.transfer.stopAction(),
                            robotSystem.stopper.upAction()),

                    ActionIntakeFromGarden,

                    new SleepAction(1),

                    ActionScoreIntakeFromGarden,

                    robotSystem.stopper.downAction(),

                    // 5. intake, transfer run
                    new ParallelAction(
                            robotSystem.intake.collectAction(),
                            robotSystem.transfer.transferRunningAction()),

                    new SleepAction(INTAKE_TRANSFER_TIME),

                    new ParallelAction(
                            robotSystem.transfer.stopAction(),
                            robotSystem.stopper.upAction()
                    ),

                    ActionPark
            );

    try {
        Actions.runBlocking(new RaceAction(packet -> !isStopRequested(),
                robotSystem.shooter.continuousAction(), route));
    } finally {
        try {
            robotSystem.shooter.stop();
            Intake.stop();
            robotSystem.transfer.stop();
            robotSystem.hiveAim.stop();
        } finally {
            DriveTrain.saveFinalAutoPose(drive);
        }
    }
  }

}
