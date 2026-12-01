package org.firstinspires.ftc.teamcode.opmode.teleOp;

import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.opmode.FieldPoints;
import org.firstinspires.ftc.teamcode.opmode.GoalAim;
import org.firstinspires.ftc.teamcode.opmode.GoalScanner;
import org.firstinspires.ftc.teamcode.panels.PanelsBridge;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@TeleOp(name = "Goal Camera Check", group = "Testing")
public class GoalCameraCheck extends OpMode {

    private Localizer localizer;
    private String localizerFault = "";
    private GoalScanner scanner;
    private GoalScanner.Alliance alliance = FieldPoints.DEFAULT_ALLIANCE;

    @Override
    public void init() {
        try {
            localizer = Constants.createLocalizer(hardwareMap);
            localizer.setPose(GoalAim.startPose(alliance));
        } catch (RuntimeException e) {
            localizer = null;
            localizerFault = e.getMessage();
        }
        scanner = new GoalScanner(hardwareMap, true);
    }

    @Override
    public void init_loop() {
        GoalScanner.Alliance picked = alliance;
        if (gamepad1.x) {
            picked = GoalScanner.Alliance.BLUE;
        }
        if (gamepad1.b && !gamepad1.start) {
            picked = GoalScanner.Alliance.RED;
        }
        if (picked != alliance || gamepad1.backWasPressed()) {
            alliance = picked;
            if (localizer != null) {
                localizer.setPose(GoalAim.startPose(alliance));
            }
        }
        show(true);
    }

    @Override
    public void loop() {
        if (gamepad1.backWasPressed() && localizer != null) {
            localizer.setPose(GoalAim.startPose(alliance));
        }
        show(false);
    }

    @Override
    public void stop() {
        scanner.close();
    }

    private void show(boolean init) {
        Pose pose = null;
        if (localizer != null) {
            localizer.update();
            pose = localizer.pose();
        }
        scanner.update(pose);
        PanelsBridge.drawRobot(pose);

        telemetry.addData("ALLIANCE", "%s   %s", alliance, init ? "(X = BLUE, B = RED)" : "");
        telemetry.addLine("Put the robot on the START pose, press BACK to re-zero, then push it around by hand.");
        telemetry.addData("Camera", scanner.isAvailable() ? scanner.cameraState() : "NOT AVAILABLE  " + scanner.fault());
        telemetry.addData("Mount", "fwd %.1f  left %.1f  tilt up %.1f  yaw left %.1f  (GoalScanner)",
                GoalScanner.CAMERA_FORWARD_INCHES, GoalScanner.CAMERA_LEFT_INCHES,
                GoalScanner.CAMERA_TILT_UP_DEGREES, GoalScanner.CAMERA_YAW_LEFT_DEGREES);
        if (pose == null) {
            telemetry.addData("Localizer", "NOT AVAILABLE  %s", localizerFault);
            telemetry.update();
            return;
        }
        telemetry.addData("Pose", GoalAim.formatPose(pose));
        report(pose, alliance.firstCluster);
        report(pose, alliance.secondCluster);
        telemetry.addLine();
        telemetry.addLine("bearing off is the same everywhere -> change CAMERA_YAW_LEFT_DEGREES by that amount");
        telemetry.addLine("bearing off grows when you get closer -> CAMERA_LEFT_INCHES is wrong");
        telemetry.addLine("distance off by a fixed % -> CAMERA_TILT_UP_DEGREES or the lens calibration is wrong");
        telemetry.addLine("Goal map point wrong? fix GOAL_SCORING / GOAL_AUDIENCE in " + (GoalAim.isBlue(alliance) ? "FieldPointsBlue" : "FieldPoints"));
        telemetry.update();
    }

    private void report(Pose pose, String cluster) {
        Pose goal = GoalAim.solveNamed(alliance, pose, cluster).goal;
        double mapForward = (goal.x() - pose.x()) * Math.cos(pose.heading()) + (goal.y() - pose.y()) * Math.sin(pose.heading());
        double mapLeft = -(goal.x() - pose.x()) * Math.sin(pose.heading()) + (goal.y() - pose.y()) * Math.cos(pose.heading());
        double mapBearing = Math.toDegrees(Math.atan2(mapLeft, mapForward));
        double mapDistance = Math.hypot(mapForward, mapLeft);
        GoalScanner.Sighting latest = scanner.latest(cluster);
        GoalScanner.Estimate estimate = scanner.estimate(cluster);
        if (latest == null || !latest.isFresh()) {
            telemetry.addData(cluster, "not seen   map says dist %.1f in  bearing %+.1f deg", mapDistance, mapBearing);
            return;
        }
        telemetry.addData(cluster, "camera dist %.1f in  bearing %+.1f deg  |  map dist %.1f  bearing %+.1f",
                latest.robotDistance, latest.robotBearing, mapDistance, mapBearing);
        telemetry.addData("  off by", "bearing %+.1f deg   distance %+.1f in (%+.0f%%)   %d%% of tags",
                latest.robotBearing - mapBearing, latest.robotDistance - mapDistance,
                100.0 * (latest.robotDistance - mapDistance) / Math.max(1.0, mapDistance), latest.percentClusterFound);
        if (estimate != null) {
            telemetry.addData("  filtered", "goal at (%.1f, %.1f)  map (%.1f, %.1f)  off %.1f in  spread %.1f in  %d frames",
                    estimate.x, estimate.y, goal.x(), goal.y(),
                    Math.hypot(estimate.x - goal.x(), estimate.y - goal.y()), estimate.spread, estimate.samples);
        }
    }
}
