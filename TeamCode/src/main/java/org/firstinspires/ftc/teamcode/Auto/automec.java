package org.firstinspires.ftc.teamcode.Auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.teamcode.teleOp.velocity;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.PedroActions;
import org.firstinspires.ftc.teamcode.FlyWheelBangBangController;
import org.firstinspires.ftc.teamcode.hardware;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutoPath", group = "Autonomous")
public class automec extends LinearOpMode {

    public hardware robot = new hardware();
    public PedroActions library = new  PedroActions();

    private Follower follower;
    private Command turretTracking;

    private FlyWheelBangBangController bangBang;

    private long lastTelemetryNs = 0;

    private final PoseFactory poseFactory = PoseFactory.degrees();



    private final Pose start = poseFactory.of(52.3399, 5.4, 180);
    private final Pose garden = poseFactory.of(7, 5.4, 180);
    private final Pose shooting1Start = poseFactory.of(6.3, 5.4, 180);
    private final Pose shooting1 = poseFactory.of(36, 133.5, 90);
    private final Pose shooting1Control1 = poseFactory.of(29.1633, 35.1536, 0);
    private final Pose shooting1Control2 = poseFactory.of(20.5605, 91.1453, 0);
    private final Pose flower1 = poseFactory.of(47, 129.5, 90);
    private final Pose flower1Control1 = poseFactory.of(41.1503, 97.0207, 0);
    private final Pose shooting2 = poseFactory.of(36, 133.5, 90);
    private final Pose shooting2Control1 = poseFactory.of(40.9065, 97.3505, 0);
    private final Pose flower2Start = poseFactory.of(36, 133.5, 90);
    private final Pose flower2 = poseFactory.of(15.5, 47, 180);
    private final Pose flower2Control1 = poseFactory.of(38.4771, 108.6687, 0);
    private final Pose flower2Control2 = poseFactory.of(22.052, 104.042, 0);
    private final Pose flower2Control3 = poseFactory.of(31.9631, 57.9198, 0);
    private final Pose point6 = poseFactory.of(12.9, 46.5, 180);
    private final Pose shooting3Start = poseFactory.of(12.9, 46.5, 180);
    private final Pose shooting3 = poseFactory.of(36, 133.5, 0);
    private final Pose shooting3Control1 = poseFactory.of(31.3251, 60.9199, 0);
    private final Pose parking = poseFactory.of(9.44, 117.5996, 0);
    private final Pose parkingControl1 = poseFactory.of(31.2504, 116.775, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                library.servostopper(.6), //open
                library.flowerservo(.15),
                waitMs(3000),
                library.intake(1),
                waitMs(1000),
                library.servostopper(.3), //close
                follow(follower, garden().with(
                        Constants.foresightConfig.maxPathSpeed.at(0.5)
                )),
                waitMs(1000),
                follow(follower, shooting1()),
                library.intake(0),
                waitMs(1000),
                library.servostopper(.6), //open
                library.intake(1),
                waitMs(750),
                library.servostopper(.3), //close
                library.flowerservo(.43), //flower down
                follow(follower, flower1()),
                waitMs(1500),
                library.flowerservo(.15),
                follow(follower, shooting2()),
                library.intake(0),
                library.servostopper(.6), //open
                waitMs(1000),
                library.intake(1),
                waitMs(1000),
                library.servostopper(.3),
                library.flowerservo(.43),
                follow(follower, flower2()),
                waitMs(1000),
                follow(follower, path6()),
                waitMs(1250),
                library.flowerservo(.15),
                follow(follower, shooting3()),
                library.intake(0),
                waitMs(1000),
                library.servostopper(.6), // close
                library.intake(1),
                waitMs(1000),
                library.intake(0),
                library.servostopper(.3),
                follow(follower, parking())

        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();

        robot.init(hardwareMap);
        library.initialize(robot);

        FlyWheelBangBangController.targetTPS = 1400;

        bangBang = new FlyWheelBangBangController(robot.flyWheel);



        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        // Track (58, 54) below Y=67 and (58, 94) above Y=77.
        // Keep the selected hive between those thresholds and update aim continuously.
        turretTracking = library.trackTurretHives(follower, 58, 54, 90);

        waitForStart();

        if (isStopRequested()) {
            return;
        }

        try {
            // Runs continuously alongside the autonomous routine.
            schedule(turretTracking);
            schedule(autoRoutine());

            while (opModeIsActive()) {
                follower.update();
                bangBang.update(true);

                OpModeStorage.autonomousEndPose = follower.pose();

                Scheduler.execute();

                telemetry.addData("x", follower.pose().x());
                telemetry.addData("y", follower.pose().y());
                telemetry.addData("heading", follower.pose().heading());
                telemetry.addData("velocity", velocity);
                telemetry.addData(
                        "Turret encoder",
                        robot.turret.getCurrentPosition()
                );
                telemetry.addData(
                        "Turret target",
                        robot.turret.getTargetPosition()
                );

                if (follower.currentPath() != null) {
                    telemetry.addData(
                            "Current path distance remaining",
                            follower.distanceToEndpoint()
                    );
                    telemetry.addData(
                            "Path number",
                            follower.pathIndex()
                    );
                }

                telemetry.update();
            }
        } finally {
            Scheduler.cancel(turretTracking);
            Scheduler.reset();

            bangBang.stop();

            robot.turret.setPower(0);
            robot.flyWheel.setPower(0);
            robot.intakeMotor.setPower(0);
            robot.setDrivePower(0, 0, 0, 0);
        }
    }

    public Path garden() {
        return Paths.line(start, garden).constant(garden);
    }

    public Path shooting1() {
        return Paths.curve(shooting1Start, shooting1Control1, shooting1Control2, shooting1).linear(shooting1Start, shooting1);
    }

    public Path flower1() {
        return Paths.curve(shooting1, flower1Control1, flower1).constant(flower1);
    }

    public Path shooting2() {
        return Paths.curve(flower1, shooting2Control1, shooting2).constant(shooting2);
    }

    public Path flower2() {
        return Paths.curve(flower2Start, flower2Control1, flower2Control2, flower2Control3, flower2).linear(flower2Start, flower2);
    }

    public Path path6() {
        return Paths.line(flower2, point6).constant(point6);
    }

    public Path shooting3() {
        return Paths.curve(shooting3Start, shooting3Control1, shooting3).linear(shooting3Start, shooting3);
    }

    public Path parking() {
        return Paths.curve(shooting3, parkingControl1, parking).constant(parking);
    }
}