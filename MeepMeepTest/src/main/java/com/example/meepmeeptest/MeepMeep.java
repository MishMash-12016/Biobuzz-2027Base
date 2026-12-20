package com.example.meepmeeptest;

import com.acmerobotics.roadrunner.geometry.Pose2d;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import javax.imageio.ImageIO;

import org.rowlandhall.meepmeep.roadrunner.DefaultBotBuilder;
import org.rowlandhall.meepmeep.roadrunner.entity.RoadRunnerBotEntity;

public class MeepMeep {

  public static void main(String[] args) throws IOException {
    org.rowlandhall.meepmeep.MeepMeep meepMeep = new org.rowlandhall.meepmeep.MeepMeep(800);

    RoadRunnerBotEntity myBot =
        new DefaultBotBuilder(meepMeep)
            // Set bot constraints: maxVel, maxAccel, maxAngVel, maxAngAccel, track width
            .setConstraints(50, 50, 50, 50, 17.5)
            .followTrajectorySequence(drive -> {
                return drive
                        .trajectorySequenceBuilder(new Pose2d(62, -13, Math.toRadians(0)))
                        .setTangent(Math.toRadians(200))
                        .splineToLinearHeading(new Pose2d(17, -60, Math.toRadians(270)), Math.toRadians(250))
                        .setTangent(Math.toRadians(90))
                        .splineToLinearHeading(new Pose2d(17, -50, Math.toRadians(270)), Math.toRadians(90))
                        .setTangent(Math.toRadians(270))
                        .splineToLinearHeading(new Pose2d(17, -57, Math.toRadians(270)), Math.toRadians(90))
                        .build();
            });

    Path field = Path.of("src/main/java/com/example/meepmeeptest/FieldPictures/DarkField_Image.png");
    if (!Files.isRegularFile(field)) field = Path.of("MeepMeepTest").resolve(field);
    if (Files.isRegularFile(field)) {
      meepMeep.setBackground(ImageIO.read(field.toFile()));
    } else {
      meepMeep.setBackground(org.rowlandhall.meepmeep.MeepMeep.Background.GRID_BLUE);
    }

    meepMeep
        .setDarkMode(true)
        .setBackgroundAlpha(0.95f)
        .addEntity(myBot)
        .start();
  }
}

