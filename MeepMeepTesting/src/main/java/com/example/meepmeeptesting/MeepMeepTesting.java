package com.example.meepmeeptesting;

import com.acmerobotics.roadrunner.geometry.Pose2d;

import org.rowlandhall.meepmeep.MeepMeep;
import org.rowlandhall.meepmeep.roadrunner.DefaultBotBuilder;
import org.rowlandhall.meepmeep.roadrunner.entity.RoadRunnerBotEntity;

import java.awt.Image;
import java.io.File;
import java.io.IOException;

import javax.imageio.ImageIO;

public class MeepMeepTesting {
    public static void main(String[] args) {
        MeepMeep meepMeep = new MeepMeep(800);

        RoadRunnerBotEntity myBot;
        myBot = new DefaultBotBuilder(meepMeep)
                // Set bot constraints: maxVel, maxAccel, maxAngVel, maxAngAccel, track width
                .setConstraints(60, 60, Math.toRadians(180), Math.toRadians(180), 15)
                .followTrajectorySequence(drive -> drive.trajectorySequenceBuilder(new Pose2d(-16, -62, Math.toRadians(90)))
                                .turn(Math.toRadians(90))
                                .forward(45)
                                .back(22)
                                .turn(Math.toRadians(-90))
                                .forward(120)
                                .turn(Math.toRadians(-90))
                                .forward(25)
                                .turn(Math.toRadians(-90))
                                .strafeRight(47)
                                .forward(5)
                                .build());

        Image img = null;
        try { img = ImageIO.read(new File("C:/Users/Charlie/Pictures/field_field.png/")); } //Set this to your image path and instead of \ use /
        catch(IOException e) {}

        meepMeep.setBackground(img)

                .setDarkMode(true)
                .setBackgroundAlpha(0.95f)
                .addEntity(myBot)
                .start();
    }
}
