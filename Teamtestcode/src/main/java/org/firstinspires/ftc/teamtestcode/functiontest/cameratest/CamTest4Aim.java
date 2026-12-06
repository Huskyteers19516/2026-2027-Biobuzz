package org.firstinspires.ftc.teamtestcode.functiontest.cameratest;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamtestcode.other.robot.opmode.GoalAim;
import org.firstinspires.ftc.teamtestcode.other.robot.opmode.GoalScanner;
import org.firstinspires.ftc.teamtestcode.other.robot.pedroPathing.Constants;

import java.util.Locale;

@TeleOp(name = "Cam Test 4: Aim (no shooting)", group = "Camera Test")
public class CamTest4Aim extends CameraTestBase {

    private CameraTestLog log;
    private boolean wasAiming = false;
    private boolean visionMode = false;
    private double pressedAt = -1.0;
    private double alignedSince = -1.0;
    private boolean recorded = false;
    private int visionCount = 0;
    private int odoCount = 0;
    private double visionAbsSum = 0.0;
    private double odoAbsSum = 0.0;
    private double visionTimeSum = 0.0;
    private double odoTimeSum = 0.0;
    private String last = "none yet";

    @Override
    protected String testName() {
        return "CAM TEST 4: AIM (NO SHOOTING)";
    }

    @Override
    protected String[] instructions() {
        return new String[]{
                "Drive to a shooting spot facing roughly at the goal, turn ~15 deg away.",
                "HOLD gp1 RB = camera aim, HOLD gp1 LB = odometry-only aim. Release, turn away, repeat 10x each.",
                "PASS = camera aim ends within 1.5 deg (camera residual) in under 1.0 s."};
    }

    @Override
    protected void testInit() {
        log = new CameraTestLog("cam4-aim",
                "time,mode,vision_used,cluster,align_s,camera_residual_deg,odometry_residual_deg,vision_vs_odo_deg,cam_dist,map_dist,frames,spread_in");
    }

    @Override
    protected void testLoop() {
        if (pose == null) {
            telemetry.addLine("!! needs the Pinpoint localizer");
            driveFromSticks(0.5, 0.0);
            return;
        }
        boolean rb = gamepad1.right_bumper;
        boolean lb = gamepad1.left_bumper && !rb;
        boolean aiming = rb || lb;
        if (aiming && !wasAiming) {
            visionMode = rb;
            pressedAt = getRuntime();
            alignedSince = -1.0;
            recorded = false;
        }
        wasAiming = aiming;

        GoalAim.Solution odo = GoalAim.solveUp(alliance, pose, scanner);
        GoalAim.Solution aim = aiming && visionMode ? GoalAim.withVision(odo, pose, scanner) : odo;
        double yaw = 0.0;
        boolean aligned = false;
        if (aiming) {
            double err = aim.headingError(pose);
            yaw = aimYaw(err);
            if (Math.abs(Math.toDegrees(err)) <= Constants.AIM_TOLERANCE_DEGREES) {
                if (alignedSince < 0) {
                    alignedSince = getRuntime();
                }
                aligned = getRuntime() - alignedSince >= Constants.AIM_SETTLE_SECONDS;
            } else {
                alignedSince = -1.0;
            }
        }
        if (aiming) {
            drive(0.0, 0.0, yaw);
        } else {
            driveFromSticks(0.5, 0.0);
        }

        GoalScanner.Sighting s = scanner.latest(odo.goalName);
        double camResidual = s != null && s.isFresh() ? s.robotBearing + Constants.SHOOTER_HEADING_OFFSET_DEGREES : Double.NaN;
        double odoResidual = mapBearingDegrees(odo.goal) + Constants.SHOOTER_HEADING_OFFSET_DEGREES;
        GoalAim.Solution vis = GoalAim.withVision(odo, pose, scanner);
        double visionVsOdo = vis.fromVision ? Math.toDegrees(GoalAim.normalizeRadians(vis.heading - odo.heading)) : Double.NaN;

        if (aligned && !recorded) {
            recorded = true;
            double t = alignedSince - pressedAt;
            if (visionMode) {
                visionCount++;
                visionTimeSum += t;
                if (!Double.isNaN(camResidual)) visionAbsSum += Math.abs(camResidual);
            } else {
                odoCount++;
                odoTimeSum += t;
                if (!Double.isNaN(camResidual)) odoAbsSum += Math.abs(camResidual);
            }
            last = String.format(Locale.US, "%s  %.2f s  camera says %s off", visionMode ? (aim.fromVision ? "CAMERA" : "CAMERA->fell back to odo") : "ODOMETRY",
                    t, Double.isNaN(camResidual) ? "?" : String.format(Locale.US, "%+.1f deg", camResidual));
            log.row(getRuntime(), visionMode ? "camera" : "odometry", aim.fromVision, odo.goalName, t, camResidual, odoResidual,
                    visionVsOdo, s == null ? Double.NaN : s.robotDistance, odo.distance,
                    aim.vision == null ? Double.NaN : (double) aim.vision.samples, aim.vision == null ? Double.NaN : aim.vision.spread);
        }

        telemetry.addLine();
        telemetry.addData("Mode", aiming ? (visionMode ? (aim.fromVision ? "CAMERA AIM" : "CAMERA AIM - no lock, using odometry") : "ODOMETRY AIM") : "driving (hold RB / LB)");
        telemetry.addData("State", aiming ? (aligned ? "ALIGNED" : String.format(Locale.US, "turning  error %+.1f deg", Math.toDegrees(aim.headingError(pose)))) : "-");
        telemetry.addData("Camera residual", Double.isNaN(camResidual) ? "goal not in view" : String.format(Locale.US, "%+.1f deg  (0 = shooter points at the goal)", camResidual));
        telemetry.addData("Odometry residual", "%+.1f deg", odoResidual);
        telemetry.addData("Camera vs odometry", Double.isNaN(visionVsOdo) ? "no camera lock" : String.format(Locale.US, "%+.1f deg  (= odometry drift)", visionVsOdo));
        telemetry.addData("Last", last);
        telemetry.addData("CAMERA aim", "%d tries  avg |residual| %s  avg time %s", visionCount,
                avg(visionAbsSum, visionCount, " deg"), avg(visionTimeSum, visionCount, " s"));
        telemetry.addData("ODOMETRY aim", "%d tries  avg |residual| %s  avg time %s", odoCount,
                avg(odoAbsSum, odoCount, " deg"), avg(odoTimeSum, odoCount, " s"));
        telemetry.addData("Log", log.status());
    }

    private static String avg(double sum, int n, String unit) {
        return n == 0 ? "-" : String.format(Locale.US, "%.2f%s", sum / n, unit);
    }
}
