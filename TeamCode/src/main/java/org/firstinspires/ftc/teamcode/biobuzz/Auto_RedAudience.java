package org.firstinspires.ftc.teamcode.biobuzz;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.reusable.*;
import org.firstinspires.ftc.teamcode.roadrunner.MecanumDrive;

@Autonomous(name = "Red Audience Auto")
public class Auto_RedAudience extends LinearOpMode {
    private Shooter shooter;
    private Intake intake;

    private ElapsedTime runtime = new ElapsedTime();

    public void runOpMode() {
        FtcDashboard dashboard = FtcDashboard.getInstance();
        telemetry.addData("Status", "Initializing...");
        telemetry.update();

        //this is the intial starting pose (we are just left of the hive)
        Pose2d startPose = new Pose2d(-30, -63, Math.toRadians(90));
        MecanumDrive drive = new MecanumDrive(hardwareMap, startPose);

        initHardware();

        double flowerX = -58, flowerY = -24;
        double approachX = flowerX + 12;
        Pose2d flowerPose = new Pose2d(flowerX, flowerY, Math.toRadians(180));

        double shoot2X = -30, shoot2Y = 50;
        double laneX = -46;

        //strafe a little bit in front of the flower, then u can turn the robot and just scoop right underneath
        Action traj1_toFlower = drive.actionBuilder(startPose)
                .strafeToLinearHeading(new Vector2d(approachX, flowerY), Math.toRadians(180))
                .strafeTo(new Vector2d(flowerX, flowerY), new TranslationalVelConstraint(10))
                .build();

        //back out of the flower, and then u can go to the new shooting pose
        Action traj2_toOtherSide = drive.actionBuilder(flowerPose)
                .strafeTo(new Vector2d(approachX, flowerY))
                .strafeToLinearHeading(new Vector2d(laneX, shoot2Y), Math.toRadians(-90))
                .strafeTo(new Vector2d(shoot2X, shoot2Y))
                .build();

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        // Create telemetry thread
        Thread telemetryThread = new Thread(() -> {
            while (!isStopRequested()) {
                TelemetryPacket packet = new TelemetryPacket();
                packet.put("Runtime (seconds)", runtime.seconds());
                dashboard.sendTelemetryPacket(packet);
                try {
                    Thread.sleep(50);
                } catch (InterruptedException e) {
                    Thread.currentThread().interrupt();
                    break;
                }
            }
        });

        waitForStart();

        while (opModeIsActive()) {
            try {
                Actions.runBlocking(
                        new SequentialAction(
                                //i have to add code here to shoot the balls from the starting position

                                //go to the flower
                                traj1_toFlower,

                                //go to the other side
                                traj2_toOtherSide

                                //i have to add code here to shoot balls from the opposite side
                            )
                );
            } catch (Exception e) {

            }
            break;
        }
    }

    public void initHardware() {
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
    }
}
