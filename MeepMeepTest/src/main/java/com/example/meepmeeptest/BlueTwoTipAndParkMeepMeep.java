package com.example.meepmeeptest;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import org.rowlandhall.meepmeep.MeepMeep;
import org.rowlandhall.meepmeep.roadrunner.DefaultBotBuilder;
import org.rowlandhall.meepmeep.roadrunner.DriveShim;
import org.rowlandhall.meepmeep.roadrunner.entity.RoadRunnerBotEntity;
import org.rowlandhall.meepmeep.roadrunner.trajectorysequence.TrajectorySequence;

import javax.imageio.ImageIO;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;

import static java.lang.Math.toRadians;

public class BlueTwoTipAndParkMeepMeep {
    private static final Pose2d START = pose(-62, 13, 180);
    private static final double INTAKE_TRANSFER_SECONDS = 2.0;

    public static void main(String[] args) throws IOException {
        MeepMeep sim = new MeepMeep(800);
        RoadRunnerBotEntity bot = new DefaultBotBuilder(sim)
                .setConstraints(50, 50, Math.PI, Math.PI, 5843.1549551694525 * 0.001933)
                .setStartPose(START)
                .followTrajectorySequence(BlueTwoTipAndParkMeepMeep::buildRoute);

        Path field = Path.of("src/main/java/com/example/meepmeeptest/FieldPictures/DarkField_Image.png");
        if (!Files.isRegularFile(field)) field = Path.of("MeepMeepTest").resolve(field);
        if (Files.isRegularFile(field)) sim.setBackground(ImageIO.read(field.toFile()));
        else sim.setBackground(MeepMeep.Background.GRID_BLUE);
        sim.setDarkMode(true).setBackgroundAlpha(0.95f).addEntity(bot).start();
    }

    // The continuous two-stop preview follows the false branch of isTipBlueScoring().
    static TrajectorySequence buildRoute(DriveShim drive) {
        return drive.trajectorySequenceBuilder(START)
                .setTangent(toRadians(0))
                .splineToLinearHeading(pose(-59, 13, 180), toRadians(0))
                .waitSeconds(INTAKE_TRANSFER_SECONDS)

                .setTangent(toRadians(70))
                .splineToLinearHeading(pose(-61, 62, 180), toRadians(180))
                .setTangent(toRadians(0))
                .splineToLinearHeading(pose(-58, 61, 180), toRadians(0))
                .setTangent(toRadians(180))
                .splineToLinearHeading(pose(-61, 61, 180), toRadians(0))
                .setTangent(toRadians(0))
                .splineToLinearHeading(pose(-43, 28, 180), toRadians(0))
                .waitSeconds(1)

                .setTangent(toRadians(0))
                .splineToLinearHeading(pose(-23, 41, 180), toRadians(0))
                .splineToSplineHeading(pose(24, 42, 180), toRadians(0))
                .setTangent(toRadians(0))
                .splineToSplineHeading(pose(53, 10, 360), toRadians(0))
                .waitSeconds(1)

                // Wait for the flower intake to lower before driving to the flower.
                .waitSeconds(0.5)
                .lineToLinearHeading(pose(56.1471, 33, 165))
                .waitSeconds(INTAKE_TRANSFER_SECONDS)

                // Retract at the flower, return to shoot, then park.
                .lineToLinearHeading(pose(50, 10, 360))
                .waitSeconds(1.5)

                .setTangent(toRadians(90))
                .splineToLinearHeading(pose(44, 60, 360), toRadians(90))
                .build();
    }

    private static Pose2d pose(double x, double y, double headingDegrees) {
        return new Pose2d(x, y, toRadians(headingDegrees));
    }
}
