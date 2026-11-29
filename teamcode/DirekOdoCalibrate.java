package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.util.List;

/**
 * DirekOdoCalibrate — finds the goBILDA Pinpoint pod offsets for you and checks the odometry.
 *
 * Gamepad 1 (after START):
 *   Sticks     = drive slowly to an open spot (needs a clear ~30" circle to spin)
 *   A          = POD OFFSET TEST: robot spins by itself, measures where each pod is, then
 *                spins again to check the answer (X/Y should stay still while turning)
 *   Y          = HEADING TEST: put the robot flat against a wall, press Y, it spins 10 turns,
 *                then push it flat against the same wall again and press Y to see the heading error
 *   X          = PUSH TEST: zero the position, push the robot exactly 96" (4 tiles) along a wall,
 *                compare DIST with the tape measure
 *   B          = stop any test
 */
@TeleOp(name = "DirekOdoCalibrate (Pod Offsets + Push Test)", group = "Direk")
public class DirekOdoCalibrate extends LinearOpMode {

    // ================= HARDWARE (same as the Direk config) =================
    private static final String FR_NAME = "motor1", BR_NAME = "motor2", FL_NAME = "motor3", BL_NAME = "motor4";
    private static final DcMotor.Direction FR_DIR = DcMotor.Direction.FORWARD;
    private static final DcMotor.Direction BR_DIR = DcMotor.Direction.FORWARD;
    private static final DcMotor.Direction FL_DIR = DcMotor.Direction.REVERSE;
    private static final DcMotor.Direction BL_DIR = DcMotor.Direction.REVERSE;
    private static final String PINPOINT_NAME = "odo";
    private static final GoBildaPinpointDriver.EncoderDirection X_POD_DIR = GoBildaPinpointDriver.EncoderDirection.FORWARD;
    private static final GoBildaPinpointDriver.EncoderDirection Y_POD_DIR = GoBildaPinpointDriver.EncoderDirection.REVERSED;
    private static final double TICKS_PER_MM = 19.894367; // goBILDA 4-bar pod (same as goBILDA_4_BAR_POD)

    // ================= TEST SETTINGS =================
    private static final double SPIN_POWER      = 0.30;  // slow, so the pods don't skid
    private static final double MEASURE_TURNS   = 3.0;   // turns used to measure the offsets
    private static final double CHECK_TURNS     = 1.0;   // turns used to check each answer
    private static final double HEADING_TURNS   = 10.0;  // turns for the heading test
    private static final double SPIN_TIMEOUT_S  = 40.0;
    private static final double GOOD_WANDER_IN  = 0.6;   // X/Y wobble while spinning that counts as "good"
    private static final double MANUAL_SCALE    = 0.45;

    private DcMotorEx fr, br, fl, bl;
    private GoBildaPinpointDriver odo;
    private String status = "Press A to find the pod offsets";

    // results
    private double resultXmm = Double.NaN, resultYmm = Double.NaN;
    private double wanderBefore = Double.NaN, wanderAfter = Double.NaN;
    private double headingErrDeg = Double.NaN, headingTurnsDeg = Double.NaN, suggestedYawScalar = Double.NaN;

    // heading test state
    private boolean headingWaitingForWall = false;
    private double headingTurned = 0.0, headingLast = 0.0;

    // push test state
    private boolean pushActive = false;

    private static class SpinResult {
        boolean ok; String fail = "";
        double turnedRad, dXmm, dYmm, maxWanderIn;
    }

    @Override
    public void runOpMode() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);
        telemetry.setMsTransmissionInterval(100);

        fr = getMotor(FR_NAME, FR_DIR); br = getMotor(BR_NAME, BR_DIR);
        fl = getMotor(FL_NAME, FL_DIR); bl = getMotor(BL_NAME, BL_DIR);

        odo = hardwareMap.tryGet(GoBildaPinpointDriver.class, PINPOINT_NAME);
        if (odo == null) {
            List<GoBildaPinpointDriver> all = hardwareMap.getAll(GoBildaPinpointDriver.class);
            if (!all.isEmpty()) odo = all.get(0);
        }
        if (odo != null) {
            odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            odo.setEncoderDirections(X_POD_DIR, Y_POD_DIR);
            applyOffsetsAndReset(0.0, 0.0);
        }

        while (!isStarted() && !isStopRequested()) {
            telemetry.addLine("<b><big><font color='#55FF55'>DirekOdoCalibrate READY</font></big></b>");
            telemetry.addLine(odo == null ? "<font color='#FF5252'>NO PINPOINT FOUND — check the 'odo' config</font>"
                    : "Pinpoint OK: " + odo.getDeviceStatus().name());
            telemetry.addLine((fr == null || br == null || fl == null || bl == null)
                    ? "<font color='#FF5252'>A wheel motor is missing (motor1-motor4)</font>" : "Wheels OK");
            telemetry.addLine("Put the robot on the field with a clear ~30\" circle around it, then press START.");
            telemetry.update();
            sleep(100);
        }
        waitForStart();
        gamepad1.aWasPressed(); gamepad1.xWasPressed(); gamepad1.yWasPressed(); gamepad1.bWasPressed();

        while (opModeIsActive()) {
            if (odo == null) {
                telemetry.addLine("<font color='#FF5252'>NO PINPOINT — nothing to calibrate</font>");
                telemetry.update();
                continue;
            }
            odo.update();

            boolean aTap = gamepad1.aWasPressed();
            boolean yTap = gamepad1.yWasPressed();
            boolean xTap = gamepad1.xWasPressed();
            boolean bTap = gamepad1.bWasPressed();

            if (bTap) { pushActive = false; headingWaitingForWall = false; status = "Stopped"; }

            if (aTap) {
                pushActive = false; headingWaitingForWall = false;
                runPodOffsetTest();
            } else if (yTap) {
                pushActive = false;
                if (!headingWaitingForWall) startHeadingTest(); else finishHeadingTest();
            } else if (xTap) {
                headingWaitingForWall = false;
                pushActive = true;
                odo.setPosition(new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0));
                odo.update();
                status = "PUSH TEST: push the robot exactly 96\" (4 tiles) straight along a wall";
            }

            // keep counting heading while the driver lines the robot back up on the wall
            if (headingWaitingForWall) {
                double h = odo.getHeading(AngleUnit.RADIANS);
                headingTurned += AngleUnit.normalizeRadians(h - headingLast);
                headingLast = h;
            }

            // slow manual drive between tests (motors float in the push test so it can be pushed by hand)
            if (pushActive) {
                setZeroPower(DcMotor.ZeroPowerBehavior.FLOAT);
                setDrive(0, 0, 0, 0);
            } else {
                setZeroPower(DcMotor.ZeroPowerBehavior.BRAKE);
                double f = -dead(gamepad1.left_stick_y), s = dead(gamepad1.left_stick_x), t = -dead(gamepad1.right_stick_x);
                f *= MANUAL_SCALE; s *= MANUAL_SCALE; t *= MANUAL_SCALE;
                setDrive(f + s + t, f - s - t, f - s + t, f + s - t);
            }

            showScreen();
        }
        setDrive(0, 0, 0, 0);
    }

    // ---------------------------------------------------------------- A: pod offsets
    private void runPodOffsetTest() {
        setDrive(0, 0, 0, 0);
        sleep(400);

        // 1) spin with offsets = 0 and see how far each pod rolls per radian of turn
        applyOffsetsAndReset(0.0, 0.0);
        status = "Step 1/2: measuring (spinning " + (int) MEASURE_TURNS + " turns)...";
        SpinResult m = spin(MEASURE_TURNS, "MEASURING");
        if (!m.ok) { status = "<font color='#FF5252'>" + m.fail + "</font>"; return; }
        wanderBefore = m.maxWanderIn;

        // Physics: a forward pod LEFT of center rolls BACKWARD when the robot turns left (CCW),
        // and a strafe pod IN FRONT of center rolls LEFT. Pinpoint wants: X offset + = left, Y offset + = forward.
        double baseX = -m.dXmm / m.turnedRad;
        double baseY =  m.dYmm / m.turnedRad;

        // 2) the raw encoder sign may or may not include the pod direction setting, so check each
        //    sign choice with a real spin and keep the one where X/Y stays still
        double[][] signs = { { 1, 1 }, { 1, -1 }, { -1, 1 }, { -1, -1 } };
        double bestX = baseX, bestY = baseY, bestWander = Double.MAX_VALUE;
        for (int i = 0; i < signs.length && opModeIsActive(); i++) {
            double cx = baseX * signs[i][0], cy = baseY * signs[i][1];
            if (i > 0 && Math.abs(baseX) < 2.0 && Math.abs(baseY) < 2.0) break; // pods basically centered
            applyOffsetsAndReset(cx, cy);
            status = String.format("Step 2/2: checking answer %d (X %.1f mm, Y %.1f mm)...", i + 1, cx, cy);
            SpinResult c = spin(CHECK_TURNS, "CHECKING " + (i + 1));
            if (!c.ok) { status = "<font color='#FF5252'>" + c.fail + "</font>"; return; }
            if (c.maxWanderIn < bestWander) { bestWander = c.maxWanderIn; bestX = cx; bestY = cy; }
            if (c.maxWanderIn <= GOOD_WANDER_IN) break;
        }
        resultXmm = Math.round(bestX * 10.0) / 10.0;
        resultYmm = Math.round(bestY * 10.0) / 10.0;
        wanderAfter = bestWander;
        applyOffsetsAndReset(resultXmm, resultYmm); // keep the best answer active for the other tests
        gamepad1.rumbleBlips(2);
        status = (wanderAfter <= GOOD_WANDER_IN)
                ? "<font color='#69F0AE'>DONE — pod offsets found</font>"
                : "<font color='#FFD54F'>DONE, but X/Y still wobbles. Check pod springs / wheels and run A again</font>";
    }

    // ---------------------------------------------------------------- Y: heading test
    private void startHeadingTest() {
        setDrive(0, 0, 0, 0);
        sleep(300);
        status = "HEADING TEST: spinning " + (int) HEADING_TURNS + " turns...";
        odo.update();
        SpinResult r = spin(HEADING_TURNS, "HEADING TEST");
        if (!r.ok) { status = "<font color='#FF5252'>" + r.fail + "</font>"; return; }
        headingTurned = r.turnedRad;
        headingLast = odo.getHeading(AngleUnit.RADIANS);
        headingWaitingForWall = true;
        status = "Now push the robot FLAT against the same wall again, then press Y";
    }

    private void finishHeadingTest() {
        headingWaitingForWall = false;
        double reportedDeg = Math.toDegrees(headingTurned);
        double trueDeg = Math.round(reportedDeg / 360.0) * 360.0; // flat on the same wall = whole turns
        headingTurnsDeg = trueDeg;
        headingErrDeg = reportedDeg - trueDeg;
        double cur = odo.getYawScalar();
        if (cur <= 0.0) cur = 1.0;
        suggestedYawScalar = (Math.abs(reportedDeg) > 1.0) ? cur * (trueDeg / reportedDeg) : Double.NaN;
        status = (Math.abs(headingErrDeg) <= 1.0)
                ? "<font color='#69F0AE'>HEADING OK (under 1° over 10 turns)</font>"
                : "<font color='#FFD54F'>Heading drifts — note the numbers below</font>";
    }

    // ---------------------------------------------------------------- spin helper
    private SpinResult spin(double turns, String label) {
        SpinResult r = new SpinResult();
        double target = turns * 2.0 * Math.PI, turned = 0.0;
        odo.update();
        double lastH = odo.getHeading(AngleUnit.RADIANS);
        int x0 = odo.getEncoderX(), y0 = odo.getEncoderY();
        Pose2D p0 = odo.getPosition();
        double px0 = p0.getX(DistanceUnit.INCH), py0 = p0.getY(DistanceUnit.INCH);
        ElapsedTime t = new ElapsedTime(), screen = new ElapsedTime();
        setZeroPower(DcMotor.ZeroPowerBehavior.BRAKE);

        while (opModeIsActive() && Math.abs(turned) < target) {
            if (gamepad1.b) { setDrive(0, 0, 0, 0); r.fail = "Stopped with B"; return r; }
            if (t.seconds() > SPIN_TIMEOUT_S) { setDrive(0, 0, 0, 0); r.fail = "Took too long — is the robot stuck?"; return r; }
            odo.update();
            double h = odo.getHeading(AngleUnit.RADIANS);
            turned += AngleUnit.normalizeRadians(h - lastH);
            lastH = h;
            if (t.seconds() > 2.5 && Math.abs(turned) < 0.3) {
                setDrive(0, 0, 0, 0); r.fail = "Robot is not turning (or the Pinpoint heading is frozen)"; return r;
            }
            Pose2D p = odo.getPosition();
            r.maxWanderIn = Math.max(r.maxWanderIn, Math.hypot(p.getX(DistanceUnit.INCH) - px0, p.getY(DistanceUnit.INCH) - py0));

            double remaining = target - Math.abs(turned);
            double pw = SPIN_POWER * Math.min(1.0, t.seconds() / 0.6);                 // gentle start
            if (remaining < 0.6) pw = Math.max(0.12, Math.min(pw, SPIN_POWER * remaining / 0.6)); // gentle stop
            setDrive(pw, -pw, pw, -pw); // left side forward, right side back = spin in place

            if (screen.milliseconds() > 150) {
                screen.reset();
                telemetry.addLine("<b>" + label + "</b>  " + String.format("%.2f / %.0f turns", Math.abs(turned) / (2 * Math.PI), turns));
                telemetry.addLine(String.format("X/Y wobble so far: %.2f\"", r.maxWanderIn));
                telemetry.addLine("Press B to stop");
                telemetry.update();
            }
        }
        setDrive(0, 0, 0, 0);
        sleep(500); // let it settle before the final reading
        odo.update();
        double h = odo.getHeading(AngleUnit.RADIANS);
        turned += AngleUnit.normalizeRadians(h - lastH);
        r.turnedRad = turned;
        r.dXmm = (odo.getEncoderX() - x0) / TICKS_PER_MM;
        r.dYmm = (odo.getEncoderY() - y0) / TICKS_PER_MM;
        r.ok = opModeIsActive();
        if (!r.ok) r.fail = "OpMode stopped";
        return r;
    }

    // ---------------------------------------------------------------- screen
    private void showScreen() {
        Pose2D p = odo.getPosition();
        double x = p.getX(DistanceUnit.INCH), y = p.getY(DistanceUnit.INCH), h = p.getHeading(AngleUnit.DEGREES);
        telemetry.addLine("<b><font color='#55FF55'>DirekOdoCalibrate</font></b>  " + status);
        telemetry.addLine(String.format("Pose X %.2f\"  Y %.2f\"  H %.1f°  | Pinpoint %s", x, y, h, odo.getDeviceStatus().name()));

        if (pushActive) {
            double dist = Math.hypot(x, y);
            telemetry.addLine(String.format("<big><b>DIST %.2f\"</b></big>  (X %.2f, Y %.2f, H %.1f°)", dist, x, y, h));
            telemetry.addLine("Pushed exactly 96\"? DIST should read 95.5–96.5\". "
                    + (dist > 10 ? String.format("Scale needed if tape = 96: x%.4f", 96.0 / dist) : ""));
        }

        if (!Double.isNaN(resultXmm)) {
            telemetry.addLine("<b>POD OFFSET RESULT</b> — type into Direk Path Studio > 3D Robot Config > ODO:");
            telemetry.addLine(String.format("<big><b><font color='#00E5FF'>X POD OFFSET = %.1f mm   Y POD OFFSET = %.1f mm</font></b></big>", resultXmm, resultYmm));
            telemetry.addLine(String.format("X/Y wobble while spinning: before %.2f\" -> after %.2f\"", wanderBefore, wanderAfter));
        }
        if (headingWaitingForWall) {
            telemetry.addLine(String.format("Heading counted so far: %.1f°  (push flat on the wall, then press Y)", Math.toDegrees(headingTurned)));
        } else if (!Double.isNaN(headingErrDeg)) {
            telemetry.addLine(String.format("<b>HEADING RESULT</b>: error %.2f° after %.0f° of turning", headingErrDeg, headingTurnsDeg));
            if (!Double.isNaN(suggestedYawScalar)) telemetry.addLine(String.format("Suggested yaw scalar: %.5f (now %.5f)", suggestedYawScalar, odo.getYawScalar()));
        }
        telemetry.addLine("<small>A = pod offsets | Y = heading test | X = push test | B = stop | sticks = drive</small>");
        telemetry.update();
    }

    // ---------------------------------------------------------------- helpers
    private void applyOffsetsAndReset(double xMm, double yMm) {
        odo.setOffsets(xMm, yMm, DistanceUnit.MM);
        odo.resetPosAndIMU(); // robot must be still for ~0.25 s
        ElapsedTime cal = new ElapsedTime();
        sleep(50);
        while (opModeInInit() || opModeIsActive()) {
            odo.update();
            if (odo.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.CALIBRATING && cal.milliseconds() > 300) break;
            if (cal.milliseconds() > 1500) break;
            sleep(20);
        }
        odo.setPosition(new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0));
        odo.update();
    }

    private DcMotorEx getMotor(String name, DcMotor.Direction dir) {
        DcMotorEx m = hardwareMap.tryGet(DcMotorEx.class, name);
        if (m != null) {
            m.setDirection(dir);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setPower(0);
        }
        return m;
    }

    private void setDrive(double flP, double frP, double blP, double brP) {
        double mx = Math.max(1.0, Math.max(Math.max(Math.abs(flP), Math.abs(frP)), Math.max(Math.abs(blP), Math.abs(brP))));
        if (fl != null) fl.setPower(flP / mx);
        if (fr != null) fr.setPower(frP / mx);
        if (bl != null) bl.setPower(blP / mx);
        if (br != null) br.setPower(brP / mx);
    }

    private DcMotor.ZeroPowerBehavior lastZeroPower = null;

    private void setZeroPower(DcMotor.ZeroPowerBehavior b) {
        if (b == lastZeroPower) return; // only talk to the hub when it actually changes
        lastZeroPower = b;
        if (fl != null) fl.setZeroPowerBehavior(b);
        if (fr != null) fr.setZeroPowerBehavior(b);
        if (bl != null) bl.setZeroPowerBehavior(b);
        if (br != null) br.setZeroPowerBehavior(b);
    }

    private static double dead(double v) { return Math.abs(v) > 0.08 ? v : 0.0; }
}
