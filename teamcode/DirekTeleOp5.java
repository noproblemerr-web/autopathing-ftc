package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.hardware.configuration.LynxConstants;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import java.util.List;
import java.util.Set;

// Exported / Synced with AutoPathingFTC -> 144"x144" BIOBUZZ Arena & 3D Robot Config
// Solo Gamepad 1:
//   Sticks=Mecanum | LB=Slow | Tap L2=Auto-Go to Shooting Point | Tap R3=Auto-Go back to Start Spot
//   Tap L3 (flat against a wall)=Wall Fix: snap position + heading to that wall | Tap Back=Reset Start Pose
//   Tap Y=Intake Suck | Hold B=Intake Spit | A=Shoot 61% | X=Shoot 36% | R2=Hold Shoot
//   D-Pad U/D=Speed +-1% | D-Pad L/R=KP +-0.25 | Tap RB=PID Toggle
//   Rumble: 1 blip = shooter up to speed | 2 blips = wall fix done | long buzz = locked on a spot
@TeleOp(name = "DirekTeleOp5 (Drive+Shoot+Intake)", group = "Direk")
public class DirekTeleOp5 extends LinearOpMode {

    // ================= HARDWARE HUBS & PORTS =================
    private static final boolean FR_USE_CONTROL_HUB = true;
    private static final int     FR_PORT = 0;
    private static final String  FR_NAME = "motor1";
    private static final DcMotor.Direction FR_DIR = DcMotor.Direction.FORWARD;

    private static final boolean BR_USE_CONTROL_HUB = true;
    private static final int     BR_PORT = 1;
    private static final String  BR_NAME = "motor2";
    private static final DcMotor.Direction BR_DIR = DcMotor.Direction.FORWARD;

    private static final boolean FL_USE_CONTROL_HUB = true;
    private static final int     FL_PORT = 2;
    private static final String  FL_NAME = "motor3";
    private static final DcMotor.Direction FL_DIR = DcMotor.Direction.REVERSE;

    private static final boolean BL_USE_CONTROL_HUB = true;
    private static final int     BL_PORT = 3;
    private static final String  BL_NAME = "motor4";
    private static final DcMotor.Direction BL_DIR = DcMotor.Direction.REVERSE;

    // Shooter Flywheel (false = Expansion Hub, true = Control Hub)
    private static final boolean SHOOT_USE_CONTROL_HUB = false;
    private static final int     SHOOT_PORT = 3;
    private static final String  SHOOT_NAME = "shootMotor";
    private static final boolean SHOOT_REVERSED = true;
    private static final double  SHOOT_PRESET_A = 0.61;
    private static final double  SHOOT_PRESET_X = 0.36;

    // Front Ball Intake / Sucker (false = Expansion Hub, true = Control Hub)
    private static final boolean INTAKE_USE_CONTROL_HUB = false;
    private static final int     INTAKE_PORT = 2;
    private static final String  INTAKE_NAME = "intakeMotor";
    private static final boolean INTAKE_REVERSED = true;
    private static final double  INTAKE_SUCK_POWER = 1.00;
    private static final double  INTAKE_SPIT_POWER = -0.90;

    // ================= ARENA MAP SYNC (144.0" BIOBUZZ, 18"x18" ROBOT) =================
    private static final String PINPOINT_NAME = "odo";
    private static final GoBildaPinpointDriver.EncoderDirection X_POD_DIR = GoBildaPinpointDriver.EncoderDirection.FORWARD;
    private static final GoBildaPinpointDriver.EncoderDirection Y_POD_DIR = GoBildaPinpointDriver.EncoderDirection.REVERSED;
    // Pinpoint pod offsets (mm) from the robot's turning center. 0 = pod sits exactly on the center.
    //   X_POD_OFFSET_MM: how far LEFT (+) or RIGHT (-) the X (forward) pod is
    //   Y_POD_OFFSET_MM: how far FORWARD (+) or BACK (-) the Y (strafe) pod is
    private static final double X_POD_OFFSET_MM = 0.0;
    private static final double Y_POD_OFFSET_MM = 0.0;

    private static final double ARENA_SIZE_IN         = 144.0;
    private static final double ARENA_START_X_IN      = -40.0;
    private static final double ARENA_START_Y_IN      = 62.5;
    private static final double ARENA_START_HEADING   = -90.0;

    // Multi-Shoot Points { X_in, Y_in, Heading_deg } — L2 auto-picks the closest spot!
    private static final double[][] SHOOT_SPOTS = new double[][] {
        { -62.0, 7.0, 0.0 }, // S1
        { 62.0, 7.0, 180.0 } // S2
    };

    // HIVE keep-out box (arena inches). L2 / R3 auto-drive goes around it instead of through it.
    private static final boolean USE_HIVE_BYPASS = true;
    private static final double  HIVE_HALF_X_IN  = 19.5;
    private static final double  HIVE_HALF_Y_IN  = 24.7;
    private static final double  HIVE_MARGIN_IN  = 9.0;   // half of the robot's longest side
    private static final double  BYPASS_LANE_IN  = 38.0;  // lane the robot drives along while going around

    // Wall Fix (L3): push the robot flat against a field wall, tap L3, and the odometry snaps to that wall
    private static final double ROBOT_LENGTH_IN    = 18.0;  // front-to-back
    private static final double ROBOT_WIDTH_IN     = 18.0;  // side-to-side
    private static final double WALL_FIX_MAX_IN    = 8.0;   // refuse if odometry thinks the robot is further than this from the wall
    private static final double WALL_FIX_MAX_DEG   = 12.0;  // refuse if the robot isn't roughly square to the wall

    // ================= MANUAL STICK TUNINGS (VERIFIED ON ROBOT) =================
    private static final double FORWARD_SIGN       = 1.0;
    private static final double STRAFE_SIGN        = 1.0;
    private static final double TURN_SIGN          = -1.0;
    private static final double STICK_DEADBAND     = 0.08;
    private static final double STICK_EXPO         = 1.5;  // 1.0 = straight line (old feel), higher = finer slow control
    private static final double DRIVE_NORMAL_SCALE = 0.85;
    private static final double DRIVE_SLOW_SCALE   = 0.40;
    private static final double DRIVE_TURN_SCALE   = 0.70;

    // ================= PINPOINT AUTO-GO TO SHOOTING POINT / START SPOT =================
    private static final double AUTO_FWD_SIGN      = 1.0;
    private static final double AUTO_STRAFE_SIGN   = 1.0;
    private static final double AUTO_TURN_SIGN     = -1.0;
    private static final double KP_FORWARD         = 0.085, KI_FORWARD = 0.015, KD_FORWARD = 0.015, MIN_FWD_PWR = 0.07;
    private static final double KP_STRAFE          = 0.130, KI_STRAFE  = 0.025, KD_STRAFE  = 0.018, MIN_STR_PWR = 0.12;
    private static final double KP_HEADING         = 0.70,  KI_HEADING = 0.06,  KD_HEADING = 0.08,  MIN_TRN_PWR = 0.07;
    private static final double AUTO_MAX_SPEED     = 0.90;
    private static final double AUTO_MAX_TURN      = 0.59;
    private static final double STOP_TOL_IN        = 1.00;
    private static final double HEADING_TOL_DEG    = 3.0;
    private static final double HOLD_RECOVER_IN    = 1.60;
    private static final double HOLD_RECOVER_DEG   = 4.5;
    private static final double INTEGRAL_ZONE_IN   = 3.5;
    private static final double MAX_I_POWER        = 0.08;

    // ================= SHOOTER RECOVERY SETTINGS =================
    private static final double DEFAULT_TARGET_SPEED = 0.61;
    private static final double SPEED_STEP           = 0.01;
    private static final double FALLBACK_MAX_TPS     = 2800.0;
    private static final double DEFAULT_KP_RECOVERY  = 2.80;
    private static final double DEFAULT_KD_RECOVERY  = 0.08;
    private static final double KP_STEP              = 0.25;
    private static final double TRIM_LEARN_RATE      = 0.35;
    private static final double MAX_TRIM             = 0.12;
    private static final double IMPACT_DETECT_RATIO  = 0.90;
    private static final double RECOVERED_RATIO      = 0.95;
    // Battery compensation: the same % gives the same flywheel speed on a full or a tired battery
    private static final boolean USE_VOLTAGE_COMP    = true;
    private static final double  NOMINAL_VOLTAGE     = 12.5;

    // ================= DRIVER HUB =================
    private static final double TELEMETRY_MS = 100.0; // redraw the Driver Hub screen every 100 ms (10x per second)

    private static final String CONTROL_HUB_TAG = "module " + LynxConstants.CH_EMBEDDED_MODULE_ADDRESS;

    private static class MotorMatch {
        final DcMotorEx motor; final String name; final String shortHub; final int port;
        MotorMatch(DcMotorEx m, String n, String h, int p) { motor = m; name = n; shortHub = h; port = p; }
    }

    @Override
    public void runOpMode() {
        // One bulk read per hub each loop instead of a separate hub read for every motor value
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);
        telemetry.setCaptionValueSeparator(" ");
        telemetry.setMsTransmissionInterval(50);

        java.util.ArrayList<DcMotorEx> claimed = new java.util.ArrayList<>();
        MotorMatch frMatch     = resolveHubMotor(FR_PORT, FR_NAME, FR_USE_CONTROL_HUB, claimed);
        if (frMatch != null) claimed.add(frMatch.motor);
        MotorMatch brMatch     = resolveHubMotor(BR_PORT, BR_NAME, BR_USE_CONTROL_HUB, claimed);
        if (brMatch != null) claimed.add(brMatch.motor);
        MotorMatch flMatch     = resolveHubMotor(FL_PORT, FL_NAME, FL_USE_CONTROL_HUB, claimed);
        if (flMatch != null) claimed.add(flMatch.motor);
        MotorMatch blMatch     = resolveHubMotor(BL_PORT, BL_NAME, BL_USE_CONTROL_HUB, claimed);
        if (blMatch != null) claimed.add(blMatch.motor);
        MotorMatch shootMatch  = resolveHubMotor(SHOOT_PORT, SHOOT_NAME, SHOOT_USE_CONTROL_HUB, claimed);
        if (shootMatch != null) claimed.add(shootMatch.motor);
        MotorMatch intakeMatch = resolveHubMotor(INTAKE_PORT, INTAKE_NAME, INTAKE_USE_CONTROL_HUB, claimed);

        configureDrive(frMatch, FR_DIR); configureDrive(brMatch, BR_DIR);
        configureDrive(flMatch, FL_DIR); configureDrive(blMatch, BL_DIR);

        DcMotorEx shootMotor = (shootMatch != null) ? shootMatch.motor : null;
        double maxShootTPS = FALLBACK_MAX_TPS;
        if (shootMotor != null) {
            shootMotor.setDirection(SHOOT_REVERSED ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
            shootMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            shootMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            shootMotor.setPower(0.0);
            maxShootTPS = resolveMaxTicksPerSec(shootMotor);
        }

        DcMotorEx intakeMotor = (intakeMatch != null) ? intakeMatch.motor : null;
        if (intakeMotor != null) {
            intakeMotor.setDirection(INTAKE_REVERSED ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
            intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            intakeMotor.setPower(0.0);
        }

        List<VoltageSensor> batterySensors = hardwareMap.getAll(VoltageSensor.class);
        double batteryV = readBatteryVoltage(batterySensors);
        ElapsedTime voltTimer = new ElapsedTime();

        GoBildaPinpointDriver odo = hardwareMap.tryGet(GoBildaPinpointDriver.class, PINPOINT_NAME);
        if (odo == null) {
            List<GoBildaPinpointDriver> allOdo = hardwareMap.getAll(GoBildaPinpointDriver.class);
            if (!allOdo.isEmpty()) odo = allOdo.get(0);
        }
        boolean useAutoPose = PoseStorage.hasFreshAutoPose();
        double initX = useAutoPose ? PoseStorage.arenaXIn : ARENA_START_X_IN;
        double initY = useAutoPose ? PoseStorage.arenaYIn : ARENA_START_Y_IN;
        double initH = useAutoPose ? PoseStorage.arenaHeadingDeg : ARENA_START_HEADING;
        boolean needStartPoseSet = false;
        if (odo != null) {
            odo.setOffsets(X_POD_OFFSET_MM, Y_POD_OFFSET_MM, DistanceUnit.MM);
            odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            odo.setEncoderDirections(X_POD_DIR, Y_POD_DIR);
            if (!useAutoPose) {
                odo.resetPosAndIMU();
                needStartPoseSet = true;
                ElapsedTime calTimer = new ElapsedTime();
                while (!isStopRequested() && calTimer.milliseconds() < 900) {
                    odo.update();
                    if (odo.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.CALIBRATING) break;
                    sleep(25);
                }
            }
            odo.setPosition(new Pose2D(DistanceUnit.INCH, initX, initY, AngleUnit.DEGREES, initH));
            odo.update();
        }

        boolean intakeLatched = false, shootLatched = false, recoveryOn = true;
        double targetRatio = DEFAULT_TARGET_SPEED, kp = DEFAULT_KP_RECOVERY;
        boolean pL2 = false;

        // Auto-drive state: goingHome = false -> nearest Shoot Spot (L2), true -> Start Spot (R3)
        boolean autoGoShoot = false, autoArrived = false, holdingSpot = false, goingHome = false;
        int activeShootIdx = findNearestShootIdx(initX, initY);
        String autoNote = "MANUAL";
        double[][] bypassPts = new double[2][2];
        int bypassCount = 0, bypassStep = 0;
        boolean usingBypass = false;
        double autoClosestDist = 9999.0;
        double intFwd = 0.0, intStr = 0.0, intTrn = 0.0;

        double steadyTrim = 0.0, prevRatio = 0.0, filtAccel = 0.0;
        boolean reachedCruise = false, inImpact = false;
        int impacts = 0; double lastLow = 100.0, lastPeak = 0.0, lastMs = 0.0;
        ElapsedTime loopTimer = new ElapsedTime(), recTimer = new ElapsedTime(), telemTimer = new ElapsedTime();
        double loopMsAvg = 20.0;
        String lastWallFix = "none yet";
        ElapsedTime wallFixTimer = new ElapsedTime();

        while (!isStarted() && !isStopRequested()) {
            if (voltTimer.milliseconds() >= 250.0) { voltTimer.reset(); batteryV = readBatteryVoltage(batterySensors); }
            double ax = initX, ay = initY, ah = initH;
            String odoTag = "<font color='#FF5252'>[NO ODO: Check Driver Hub I2C Config]</font>";
            if (odo != null) {
                odo.update();
                if (needStartPoseSet && odo.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.CALIBRATING) {
                    odo.setPosition(new Pose2D(DistanceUnit.INCH, initX, initY, AngleUnit.DEGREES, initH));
                    odo.update();
                    needStartPoseSet = false;
                }
                boolean odoValid = (odo.getLoopTime() > 0);
                if (odoValid) {
                    Pose2D p = odo.getPosition();
                    ax = p.getX(DistanceUnit.INCH); ay = p.getY(DistanceUnit.INCH); ah = p.getHeading(AngleUnit.DEGREES);
                }
                String stName = odo.getDeviceStatus().name();
                String stCol = odoValid && stName.equals("READY") ? "#69F0AE" : "#FF5252";
                odoTag = String.format("<font color='%s'>[ODO:%s lt=%d]</font> Pods(%d,%d)",
                        stCol, stName, odo.getLoopTime(), odo.getEncoderX(), odo.getEncoderY());
            }
            int initNearestIdx = findNearestShootIdx(ax, ay);
            telemetry.addLine("<b><big><font color='#55FF55'>DirekTeleOp5 READY</font></big></b> "
                    + odoTag
                    + (useAutoPose ? " <font color='#40C4FF'>(From Auto)</font>" : " <font color='#FFD54F'>(Start Spot)</font>"));
            telemetry.addLine(buildAsciiArena(ax, ay, ah, initNearestIdx));
            telemetry.addLine(String.format("FR:%s BR:%s FL:%s BL:%s | SH:%s | IN:%s | %.1fV",
                    fmtM(frMatch), fmtM(brMatch), fmtM(flMatch), fmtM(blMatch), fmtM(shootMatch), fmtM(intakeMatch), batteryV));
            telemetry.addLine("<small><font color='#CFD8DC'>Detected: " + listDetectedMotors() + "</font></small>");
            telemetry.update();
            sleep(50);
        }
        waitForStart();
        clearButtonPresses(); // forget buttons pressed during INIT so nothing toggles the moment START is pressed
        PoseStorage.clear();
        if (odo != null && needStartPoseSet) {
            odo.setPosition(new Pose2D(DistanceUnit.INCH, initX, initY, AngleUnit.DEGREES, initH));
            odo.update();
        }
        loopTimer.reset();

        double arenaX = initX, arenaY = initY, arenaHeadingRad = Math.toRadians(initH);
        double velX = 0.0, velY = 0.0, velHeading = 0.0;

        while (opModeIsActive()) {
            double rawDt = loopTimer.seconds(); loopTimer.reset();
            loopMsAvg = 0.9 * loopMsAvg + 0.1 * (rawDt * 1000.0);
            double dt = rawDt;
            if (dt <= 0.0005 || dt > 0.10) dt = 0.02;

            if (voltTimer.milliseconds() >= 250.0) { voltTimer.reset(); batteryV = readBatteryVoltage(batterySensors); }
            double voltComp = (USE_VOLTAGE_COMP && batteryV > 6.0) ? Range.clip(NOMINAL_VOLTAGE / batteryV, 0.80, 1.30) : 1.0;

            if (odo != null) {
                odo.update();
                if (odo.getLoopTime() > 0) {
                    Pose2D p = odo.getPosition();
                    arenaX = p.getX(DistanceUnit.INCH);
                    arenaY = p.getY(DistanceUnit.INCH);
                    arenaHeadingRad = p.getHeading(AngleUnit.RADIANS);
                    velX = odo.getVelX(DistanceUnit.INCH);
                    velY = odo.getVelY(DistanceUnit.INCH);
                    velHeading = odo.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
                }
            }

            if (gamepad1.backWasPressed() && odo != null) {
                odo.setPosition(new Pose2D(DistanceUnit.INCH, ARENA_START_X_IN, ARENA_START_Y_IN, AngleUnit.DEGREES, ARENA_START_HEADING));
                odo.update();
                arenaX = ARENA_START_X_IN; arenaY = ARENA_START_Y_IN; arenaHeadingRad = Math.toRadians(ARENA_START_HEADING);
                autoGoShoot = false; usingBypass = false; autoArrived = false; holdingSpot = false; goingHome = false; autoNote = "RE-ZEROED";
            }

            if (gamepad1.leftStickButtonWasPressed() && odo != null) {
                double[] fix = wallFixPose(arenaX, arenaY, arenaHeadingRad);
                if (fix == null) {
                    autoNote = "NOT AT WALL";
                } else {
                    odo.setPosition(new Pose2D(DistanceUnit.INCH, fix[0], fix[1], AngleUnit.DEGREES, fix[2]));
                    odo.update();
                    lastWallFix = String.format("%s (moved %.1f\", %.1f°)", wallName((int) fix[3]),
                            Math.hypot(fix[0] - arenaX, fix[1] - arenaY),
                            Math.toDegrees(AngleUnit.normalizeRadians(Math.toRadians(fix[2]) - arenaHeadingRad)));
                    arenaX = fix[0]; arenaY = fix[1]; arenaHeadingRad = Math.toRadians(fix[2]);
                    autoGoShoot = false; usingBypass = false; autoArrived = false; holdingSpot = false; goingHome = false;
                    autoNote = "WALL FIX " + wallName((int) fix[3]);
                    wallFixTimer.reset();
                    gamepad1.rumbleBlips(2);
                }
            }

            boolean slow = gamepad1.left_bumper;
            double fwd = -shapeStick(gamepad1.left_stick_y);
            double rgt =  shapeStick(gamepad1.left_stick_x);
            double trn =  shapeStick(gamepad1.right_stick_x);
            boolean driverMovedSticks = (fwd != 0.0 || rgt != 0.0 || trn != 0.0);

            boolean currL2 = gamepad1.left_trigger > 0.35;
            boolean shootTap = currL2 && !pL2;
            pL2 = currL2;
            boolean homeTap = gamepad1.rightStickButtonWasPressed();
            if (shootTap || homeTap) {
                boolean wantHome = homeTap && !shootTap;
                if (odo == null) {
                    autoNote = "NO ODO!";
                } else if (autoGoShoot && goingHome == wantHome) {
                    // Same button again = unlock and hand control back to the sticks
                    autoGoShoot = false;
                    usingBypass = false;
                    holdingSpot = false;
                    autoArrived = false;
                    goingHome = false;
                    autoNote = "UNLOCKED";
                } else {
                    goingHome = wantHome;
                    if (!goingHome) activeShootIdx = findNearestShootIdx(arenaX, arenaY);
                    double gX = goingHome ? ARENA_START_X_IN : SHOOT_SPOTS[activeShootIdx][0];
                    double gY = goingHome ? ARENA_START_Y_IN : SHOOT_SPOTS[activeShootIdx][1];
                    String tag = goingHome ? "HOME" : ("S" + (activeShootIdx + 1));
                    autoGoShoot = true;
                    autoArrived = false;
                    holdingSpot = false;
                    intFwd = 0.0; intStr = 0.0; intTrn = 0.0;
                    bypassCount = (USE_HIVE_BYPASS && segmentHitsHive(arenaX, arenaY, gX, gY))
                            ? planHiveBypass(arenaX, arenaY, gX, gY, bypassPts) : 0;
                    bypassStep = 0;
                    if (bypassCount > 0) {
                        usingBypass = true;
                        autoClosestDist = Math.hypot(bypassPts[0][0] - arenaX, bypassPts[0][1] - arenaY);
                        autoNote = "BYPASS " + tag;
                    } else {
                        usingBypass = false;
                        autoClosestDist = Math.hypot(gX - arenaX, gY - arenaY);
                        autoNote = "GO TO " + tag;
                    }
                }
            }

            if (driverMovedSticks && autoGoShoot) {
                autoGoShoot = false;
                holdingSpot = false;
                autoArrived = false;
                usingBypass = false;
                goingHome = false;
                autoNote = "MANUAL";
            }

            double flP = 0.0, frP = 0.0, blP = 0.0, brP = 0.0;
            if (autoGoShoot && odo != null) {
                double goalX = goingHome ? ARENA_START_X_IN : SHOOT_SPOTS[activeShootIdx][0];
                double goalY = goingHome ? ARENA_START_Y_IN : SHOOT_SPOTS[activeShootIdx][1];
                double goalH = goingHome ? ARENA_START_HEADING : SHOOT_SPOTS[activeShootIdx][2];
                String goalTag = goingHome ? "HOME" : ("S" + (activeShootIdx + 1));
                double tx = usingBypass ? bypassPts[bypassStep][0] : goalX;
                double ty = usingBypass ? bypassPts[bypassStep][1] : goalY;
                double thDeg = usingBypass ? Math.toDegrees(arenaHeadingRad) : goalH;

                double ex = tx - arenaX;
                double ey = ty - arenaY;
                double dist = Math.hypot(ex, ey);
                double errH = AngleUnit.normalizeRadians(Math.toRadians(thDeg) - arenaHeadingRad);
                double errHDeg = Math.abs(Math.toDegrees(errH));

                if (holdingSpot) {
                    if (dist <= HOLD_RECOVER_IN && errHDeg <= HOLD_RECOVER_DEG) {
                        autoArrived = true;
                        autoNote = "LOCK " + goalTag;
                    } else {
                        holdingSpot = false;
                        autoArrived = false;
                        intFwd = 0.0; intStr = 0.0; intTrn = 0.0;
                        autoClosestDist = dist + 2.0;
                        autoNote = "FIX " + goalTag;
                    }
                }

                if (!holdingSpot) {
                    if (dist > autoClosestDist + 6.0) {
                        autoGoShoot = false;
                        usingBypass = false;
                        holdingSpot = false;
                        goingHome = false;
                        autoNote = "POD SIGN CHECK!";
                    } else {
                        if (dist < autoClosestDist) autoClosestDist = dist;

                        if (usingBypass && dist < 4.0) {
                            bypassStep++;
                            intFwd = 0.0; intStr = 0.0; intTrn = 0.0;
                            if (bypassStep >= bypassCount) {
                                usingBypass = false;
                                autoClosestDist = Math.hypot(goalX - arenaX, goalY - arenaY);
                                autoNote = "FINAL " + goalTag;
                            } else {
                                autoClosestDist = Math.hypot(bypassPts[bypassStep][0] - arenaX, bypassPts[bypassStep][1] - arenaY);
                            }
                        } else if (!usingBypass && dist <= STOP_TOL_IN && errHDeg <= HEADING_TOL_DEG) {
                            holdingSpot = true;
                            autoArrived = true;
                            autoNote = "LOCK " + goalTag;
                            gamepad1.rumble(350);
                        } else {
                            double cosH = Math.cos(-arenaHeadingRad), sinH = Math.sin(-arenaHeadingRad);
                            double rfErr = ex * cosH - ey * sinH;
                            double rlErr = ex * sinH + ey * cosH;
                            double rvFwd = velX * cosH - velY * sinH;
                            double rvLeft = velX * sinH + velY * cosH;

                            boolean atF = Math.abs(rfErr) < STOP_TOL_IN;
                            boolean atS = Math.abs(rlErr) < STOP_TOL_IN;
                            boolean atH = errHDeg < HEADING_TOL_DEG;

                            intFwd = (Math.abs(rfErr) < INTEGRAL_ZONE_IN && !atF)
                                    ? Range.clip(intFwd + rfErr * dt, -MAX_I_POWER / KI_FORWARD, MAX_I_POWER / KI_FORWARD) : 0.0;
                            intStr = (Math.abs(rlErr) < INTEGRAL_ZONE_IN && !atS)
                                    ? Range.clip(intStr + (-rlErr) * dt, -MAX_I_POWER / KI_STRAFE, MAX_I_POWER / KI_STRAFE) : 0.0;
                            intTrn = (errHDeg < 15.0 && !atH)
                                    ? Range.clip(intTrn + errH * dt, -MAX_I_POWER / KI_HEADING, MAX_I_POWER / KI_HEADING) : 0.0;

                            double tScale = (errHDeg > 25.0) ? 0.45 : 1.0;
                            double softFwdMin = (Math.abs(rfErr) < 3.0) ? (MIN_FWD_PWR * (Math.abs(rfErr) / 3.0)) : MIN_FWD_PWR;
                            double softStrMin = (Math.abs(rlErr) < 3.0) ? (MIN_STR_PWR * (Math.abs(rlErr) / 3.0)) : MIN_STR_PWR;
                            double softTrnMin = (errHDeg < 10.0) ? (MIN_TRN_PWR * (errHDeg / 10.0)) : MIN_TRN_PWR;

                            double fCmd = atF ? 0.0 : applyMinPower(AUTO_FWD_SIGN * ((KP_FORWARD * rfErr + KI_FORWARD * intFwd - KD_FORWARD * rvFwd) * tScale), softFwdMin, AUTO_MAX_SPEED);
                            double sCmd = atS ? 0.0 : applyMinPower(AUTO_STRAFE_SIGN * ((KP_STRAFE * (-rlErr) + KI_STRAFE * intStr - KD_STRAFE * (-rvLeft)) * tScale), softStrMin, AUTO_MAX_SPEED);
                            double tCmd = atH ? 0.0 : applyMinPower(AUTO_TURN_SIGN * (KP_HEADING * errH + KI_HEADING * intTrn - KD_HEADING * velHeading), softTrnMin, AUTO_MAX_TURN);

                            flP = fCmd + sCmd + tCmd; frP = fCmd - sCmd - tCmd;
                            blP = fCmd - sCmd + tCmd; brP = fCmd + sCmd - tCmd;
                            double mx = Math.max(Math.max(Math.abs(flP), Math.abs(frP)), Math.max(Math.abs(blP), Math.abs(brP)));
                            if (mx > AUTO_MAX_SPEED) {
                                flP = (flP / mx) * AUTO_MAX_SPEED; frP = (frP / mx) * AUTO_MAX_SPEED;
                                blP = (blP / mx) * AUTO_MAX_SPEED; brP = (brP / mx) * AUTO_MAX_SPEED;
                            }
                        }
                    }
                }
            } else {
                if (driverMovedSticks) {
                    autoArrived = false;
                    autoNote = "MANUAL";
                }
                double sc = slow ? DRIVE_SLOW_SCALE : DRIVE_NORMAL_SCALE;
                double fc = FORWARD_SIGN * fwd * sc, sr = STRAFE_SIGN * rgt * sc;
                double tc = TURN_SIGN * trn * (slow ? DRIVE_SLOW_SCALE : DRIVE_TURN_SCALE);
                flP = fc + sr + tc; frP = fc - sr - tc; blP = fc - sr + tc; brP = fc + sr - tc;
                double mx = Math.max(Math.max(Math.abs(flP), Math.abs(frP)), Math.max(Math.abs(blP), Math.abs(brP)));
                if (mx > 1.0) { flP /= mx; frP /= mx; blP /= mx; brP /= mx; }
            }

            if (flMatch != null) flMatch.motor.setPower(flP);
            if (frMatch != null) frMatch.motor.setPower(frP);
            if (blMatch != null) blMatch.motor.setPower(blP);
            if (brMatch != null) brMatch.motor.setPower(brP);

            // ---------- Intake ----------
            if (gamepad1.yWasPressed()) intakeLatched = !intakeLatched;
            boolean spit = gamepad1.b;
            if (intakeMotor != null) intakeMotor.setPower(spit ? INTAKE_SPIT_POWER : (intakeLatched ? INTAKE_SUCK_POWER : 0.0));

            // ---------- Shooter buttons ----------
            if (gamepad1.aWasPressed()) {
                if (!shootLatched || Math.abs(targetRatio - SHOOT_PRESET_A) > 0.005) {
                    targetRatio = SHOOT_PRESET_A; shootLatched = true;
                } else {
                    shootLatched = false;
                }
                reachedCruise = false; inImpact = false; steadyTrim = 0.0;
            }
            if (gamepad1.xWasPressed()) {
                if (!shootLatched || Math.abs(targetRatio - SHOOT_PRESET_X) > 0.005) {
                    targetRatio = SHOOT_PRESET_X; shootLatched = true;
                } else {
                    shootLatched = false;
                }
                reachedCruise = false; inImpact = false; steadyTrim = 0.0;
            }
            if (gamepad1.rightBumperWasPressed()) {
                recoveryOn = !recoveryOn; reachedCruise = false; inImpact = false; steadyTrim = 0.0;
            }
            if (gamepad1.dpadUpWasPressed()) {
                targetRatio = Range.clip(Math.round((targetRatio + SPEED_STEP) * 100.0) / 100.0, 0.10, 1.00); steadyTrim = 0.0;
            }
            if (gamepad1.dpadDownWasPressed()) {
                targetRatio = Range.clip(Math.round((targetRatio - SPEED_STEP) * 100.0) / 100.0, 0.10, 1.00); steadyTrim = 0.0;
            }
            if (gamepad1.dpadLeftWasPressed())  kp = Range.clip(Math.round((kp - KP_STEP) * 100.0) / 100.0, 0.25, 6.00);
            if (gamepad1.dpadRightWasPressed()) kp = Range.clip(Math.round((kp + KP_STEP) * 100.0) / 100.0, 0.25, 6.00);

            // ---------- Shooter speed control (Base + Boost - Damp) ----------
            boolean shootActive = (shootMotor != null) && (shootLatched || gamepad1.right_trigger > 0.10);
            double liveRatio = (shootMotor != null ? shootMotor.getVelocity() : 0.0) / maxShootTPS;
            filtAccel = 0.70 * filtAccel + 0.30 * ((liveRatio - prevRatio) / dt);
            prevRatio = liveRatio;
            double drop = targetRatio - liveRatio, baseT = 0, boostT = 0, dampT = 0, outP = 0;
            boolean wasCruise = reachedCruise;

            if (shootMotor != null) {
                if (!shootActive) { shootMotor.setPower(0); reachedCruise = false; inImpact = false; steadyTrim = 0; filtAccel = 0; }
                else if (recoveryOn) {
                    if (!inImpact && Math.abs(drop) < 0.08 && Math.abs(filtAccel) < 0.45)
                        steadyTrim = Range.clip(steadyTrim + drop * TRIM_LEARN_RATE * dt, -MAX_TRIM, MAX_TRIM);
                    baseT = (targetRatio + steadyTrim) * voltComp; boostT = kp * drop;
                    dampT = (filtAccel > 0.0 || liveRatio > targetRatio * 0.85) ? (DEFAULT_KD_RECOVERY * filtAccel) : 0.0;
                    outP = Range.clip(baseT + boostT - dampT, 0.0, 1.0);
                    shootMotor.setPower(outP);
                    if (!reachedCruise && liveRatio >= targetRatio * RECOVERED_RATIO) reachedCruise = true;
                    if (reachedCruise && !inImpact && liveRatio < targetRatio * IMPACT_DETECT_RATIO) {
                        inImpact = true; impacts++; lastLow = liveRatio * 100.0; lastPeak = outP; recTimer.reset();
                    } else if (inImpact) {
                        lastLow = Math.min(lastLow, liveRatio * 100.0); lastPeak = Math.max(lastPeak, outP);
                        if (liveRatio >= targetRatio * RECOVERED_RATIO) { lastMs = recTimer.milliseconds(); inImpact = false; }
                    }
                } else { outP = Range.clip(targetRatio * voltComp, 0.0, 1.0); shootMotor.setPower(outP); }
            }
            if (shootActive && !wasCruise && reachedCruise) gamepad1.rumbleBlips(1);

            // ---------- Driver Hub screen (redrawn every TELEMETRY_MS, not every loop) ----------
            if (telemTimer.milliseconds() >= TELEMETRY_MS) {
                telemTimer.reset();
                boolean showHome = autoGoShoot && goingHome;
                int dispIdx = (autoGoShoot && !goingHome) ? activeShootIdx : findNearestShootIdx(arenaX, arenaY);
                double dispX = showHome ? ARENA_START_X_IN : SHOOT_SPOTS[dispIdx][0];
                double dispY = showHome ? ARENA_START_Y_IN : SHOOT_SPOTS[dispIdx][1];
                double dispH = showHome ? ARENA_START_HEADING : SHOOT_SPOTS[dispIdx][2];
                String dispTag = showHome ? "HOME" : String.format("S%d/%d", dispIdx + 1, SHOOT_SPOTS.length);
                double distToGoal = Math.hypot(dispX - arenaX, dispY - arenaY);
                double headDeg = Math.toDegrees(arenaHeadingRad);
                double aimErrDeg = Math.toDegrees(AngleUnit.normalizeRadians(Math.toRadians(dispH) - arenaHeadingRad));
                String stateCol = autoArrived ? "#69F0AE" : (autoGoShoot ? "#FFD54F" : "#CFD8DC");
                String odoDbg = (odo != null)
                        ? String.format("%s Pods(%d,%d)", odo.getDeviceStatus().name(), odo.getEncoderX(), odo.getEncoderY())
                        : "NO_ODO (Check Pinpoint I2C Config!)";
                telemetry.addLine(buildAsciiArena(arenaX, arenaY, headDeg, dispIdx));
                telemetry.addLine(String.format("<b><font color='%s'>[%s]</font></b> Pose(%.1f\", %.1f\", %.0f°) | %s(%.0f\", %.0f\", %.0f°)",
                        stateCol, autoNote, arenaX, arenaY, headDeg, dispTag, dispX, dispY, dispH));
                telemetry.addLine(buildAimAndDistBar(distToGoal, aimErrDeg));
                telemetry.addLine("<small>Odo: " + odoDbg + "</small>");
                telemetry.addLine(String.format("<b>DRIVE:%s | INTAKE:%s | SHOOT:%.0f%%/%.0f%% (%s) KP %.2f</b>",
                        slow ? "SLOW" : "NORM", spit ? "SPIT" : (intakeLatched ? "SUCK" : "OFF"),
                        liveRatio * 100.0, targetRatio * 100.0, shootActive ? (recoveryOn ? "PID" : "OPEN") : "OFF", kp));
                telemetry.addLine(String.format("<small>Battery %.1fV (power x%.2f) | Loop %.0f ms (%.0f Hz)</small>",
                        batteryV, voltComp, loopMsAvg, 1000.0 / Math.max(1.0, loopMsAvg)));
                telemetry.addLine("<small>Wall fix (L3): " + lastWallFix
                        + (lastWallFix.equals("none yet") ? "" : String.format(" %.0fs ago", wallFixTimer.seconds())) + "</small>");
                if (frMatch == null || brMatch == null || flMatch == null || blMatch == null) {
                    telemetry.addLine("<font color='#FF5252'>MISSING WHEEL! Seen: " + listDetectedMotors() + "</font>");
                }
                if (impacts > 0) telemetry.addLine(String.format("Impact #%d: Low %.1f%% -> Peak %.0f%% in %.0f ms", impacts, lastLow, lastPeak * 100.0, lastMs));
                telemetry.update();
            }
        }
    }

    // Forget any button presses that happened during INIT (the SDK remembers presses until they are read)
    private void clearButtonPresses() {
        gamepad1.aWasPressed(); gamepad1.bWasPressed(); gamepad1.xWasPressed(); gamepad1.yWasPressed();
        gamepad1.backWasPressed(); gamepad1.rightBumperWasPressed(); gamepad1.rightStickButtonWasPressed(); gamepad1.leftStickButtonWasPressed();
        gamepad1.dpadUpWasPressed(); gamepad1.dpadDownWasPressed(); gamepad1.dpadLeftWasPressed(); gamepad1.dpadRightWasPressed();
    }

    // Deadband that starts from 0 (no jump at the edge), then a gentle curve for finer slow control
    private static double shapeStick(double v) {
        double a = Math.abs(v);
        if (a <= STICK_DEADBAND) return 0.0;
        double s = Math.min(1.0, (a - STICK_DEADBAND) / (1.0 - STICK_DEADBAND));
        return Math.signum(v) * Math.pow(s, STICK_EXPO);
    }

    // Wall Fix: the robot is pushed flat against a wall, so its heading is an exact multiple of 90°
    // and its center is exactly half a robot away from that wall. Returns {x, y, headingDeg, wall} or null.
    // wall: 0 = +X (North / Score), 1 = -X (South / Audience), 2 = +Y (West / Red), 3 = -Y (East / Blue)
    private double[] wallFixPose(double x, double y, double headingRad) {
        double hDeg = Math.toDegrees(headingRad);
        double snapDeg = Math.round(hDeg / 90.0) * 90.0;
        if (Math.abs(Math.toDegrees(AngleUnit.normalizeRadians(Math.toRadians(hDeg - snapDeg)))) > WALL_FIX_MAX_DEG) return null;
        boolean facingAlongX = (Math.abs(Math.round(snapDeg / 90.0)) % 2 == 0); // 0° or 180°: robot length lies along X
        double halfX = (facingAlongX ? ROBOT_LENGTH_IN : ROBOT_WIDTH_IN) / 2.0;
        double halfY = (facingAlongX ? ROBOT_WIDTH_IN : ROBOT_LENGTH_IN) / 2.0;
        double half = ARENA_SIZE_IN / 2.0;
        double[] touch = { half - halfX, -half + halfX, half - halfY, -half + halfY };
        double[] err = { Math.abs(x - touch[0]), Math.abs(x - touch[1]), Math.abs(y - touch[2]), Math.abs(y - touch[3]) };
        int wall = 0;
        for (int i = 1; i < 4; i++) if (err[i] < err[wall]) wall = i;
        if (err[wall] > WALL_FIX_MAX_IN) return null;
        double nx = (wall <= 1) ? touch[wall] : x;
        double ny = (wall >= 2) ? touch[wall] : y;
        double outDeg = Math.toDegrees(AngleUnit.normalizeRadians(Math.toRadians(snapDeg)));
        return new double[] { nx, ny, outDeg, wall };
    }

    private String wallName(int wall) {
        switch (wall) {
            case 0:  return "N WALL";
            case 1:  return "S WALL";
            case 2:  return "W WALL";
            default: return "E WALL";
        }
    }

    // Lowest real reading from the hubs (they all measure the same battery)
    private double readBatteryVoltage(List<VoltageSensor> sensors) {
        double best = 0.0;
        for (VoltageSensor s : sensors) {
            double v = s.getVoltage();
            if (v > 1.0 && (best == 0.0 || v < best)) best = v;
        }
        return best;
    }

    // True if driving in a straight line from (x0,y0) to (x1,y1) would hit the HIVE (box grown by the robot margin)
    private boolean segmentHitsHive(double x0, double y0, double x1, double y1) {
        double hx = HIVE_HALF_X_IN + HIVE_MARGIN_IN, hy = HIVE_HALF_Y_IN + HIVE_MARGIN_IN;
        double dx = x1 - x0, dy = y1 - y0, t0 = 0.0, t1 = 1.0;
        double[] p = { -dx, dx, -dy, dy };
        double[] q = { x0 + hx, hx - x0, y0 + hy, hy - y0 };
        for (int i = 0; i < 4; i++) {
            if (Math.abs(p[i]) < 1e-9) {
                if (q[i] < 0.0) return false;
            } else {
                double t = q[i] / p[i];
                if (p[i] < 0.0) { if (t > t1) return false; if (t > t0) t0 = t; }
                else            { if (t < t0) return false; if (t < t1) t1 = t; }
            }
        }
        return true;
    }

    // Corner points of a lane around the HIVE (1 or 2 points). Returns how many points were written.
    private int planHiveBypass(double x0, double y0, double x1, double y1, double[][] out) {
        double cx = HIVE_HALF_X_IN + HIVE_MARGIN_IN + 2.0, cy = HIVE_HALF_Y_IN + HIVE_MARGIN_IN + 2.0;
        int n = 0;
        if (Math.abs(x1 - x0) >= Math.abs(y1 - y0)) {
            // Mostly a North/South trip: go round the side (+Y or -Y lane)
            double laneY = (y0 + y1 >= 0.0) ? BYPASS_LANE_IN : -BYPASS_LANE_IN;
            double sx0 = (x0 >= 0.0) ? 1.0 : -1.0, sx1 = (x1 >= 0.0) ? 1.0 : -1.0;
            out[n][0] = sx0 * cx; out[n][1] = laneY; n++;
            if (sx1 != sx0) { out[n][0] = sx1 * cx; out[n][1] = laneY; n++; }
        } else {
            // Mostly an East/West trip: go round the end (+X or -X lane)
            double laneX = (x0 + x1 >= 0.0) ? BYPASS_LANE_IN : -BYPASS_LANE_IN;
            double sy0 = (y0 >= 0.0) ? 1.0 : -1.0, sy1 = (y1 >= 0.0) ? 1.0 : -1.0;
            out[n][0] = laneX; out[n][1] = sy0 * cy; n++;
            if (sy1 != sy0) { out[n][0] = laneX; out[n][1] = sy1 * cy; n++; }
        }
        return n;
    }

    private int findNearestShootIdx(double x, double y) {
        int best = 0;
        double bestDist = Double.MAX_VALUE;
        for (int i = 0; i < SHOOT_SPOTS.length; i++) {
            double d = Math.hypot(SHOOT_SPOTS[i][0] - x, SHOOT_SPOTS[i][1] - y);
            if (d < bestDist) {
                bestDist = d;
                best = i;
            }
        }
        return best;
    }

    private String buildAsciiArena(double rX, double rY, double rHeadingDeg, int activeIdx) {
        final int COLS = 24, ROWS = 12;
        double half = ARENA_SIZE_IN * 0.5;
        int rCol = Range.clip((int) Math.floor((half - rY) / (ARENA_SIZE_IN / COLS)), 0, COLS - 1);
        int rRow = Range.clip((int) Math.floor((half - rX) / (ARENA_SIZE_IN / ROWS)), 0, ROWS - 1);
        int hCol = Range.clip((int) Math.floor((half - ARENA_START_Y_IN) / (ARENA_SIZE_IN / COLS)), 0, COLS - 1);
        int hRow = Range.clip((int) Math.floor((half - ARENA_START_X_IN) / (ARENA_SIZE_IN / ROWS)), 0, ROWS - 1);
        int[] sCols = new int[SHOOT_SPOTS.length];
        int[] sRows = new int[SHOOT_SPOTS.length];
        for (int i = 0; i < SHOOT_SPOTS.length; i++) {
            sCols[i] = Range.clip((int) Math.floor((half - SHOOT_SPOTS[i][1]) / (ARENA_SIZE_IN / COLS)), 0, COLS - 1);
            sRows[i] = Range.clip((int) Math.floor((half - SHOOT_SPOTS[i][0]) / (ARENA_SIZE_IN / ROWS)), 0, ROWS - 1);
        }

        char robChar = headingArrowChar(rHeadingDeg);
        StringBuilder sb = new StringBuilder(1800);
        sb.append("<tt><font color='#78909C'>+----N:SCORE(+72)----+R+</font><br>");
        for (int r = 0; r < ROWS; r++) {
            sb.append("<font color='#78909C'>|</font>");
            String curColor = null;
            for (int c = 0; c < COLS; c++) {
                char ch;
                String col;
                int shootMatch = -1;
                for (int i = 0; i < SHOOT_SPOTS.length; i++) {
                    if (r == sRows[i] && c == sCols[i]) {
                        shootMatch = i;
                        if (i == activeIdx) break;
                    }
                }
                if (r == rRow && c == rCol) {
                    ch = robChar; col = "#55FF55";
                } else if (shootMatch >= 0) {
                    ch = (shootMatch < 9) ? (char) ('1' + shootMatch) : '*';
                    col = (shootMatch == activeIdx) ? "#00E5FF" : "#0097A7";
                } else if (r == hRow && c == hCol) {
                    ch = 'H'; col = "#FFD54F";
                } else if (r == rRow && c == rCol - 1) {
                    ch = '['; col = "#69F0AE";
                } else if (r == rRow && c == rCol + 1) {
                    ch = ']'; col = "#69F0AE";
                } else if (r == sRows[activeIdx] && Math.abs(c - sCols[activeIdx]) == 1) {
                    ch = (c < sCols[activeIdx]) ? '(' : ')'; col = "#00B8D4";
                } else if (r >= 4 && r <= 7 && c >= 8 && c <= 15) {
                    if (c == 8 || c == 15) { ch = '|'; col = "#FF5252"; }
                    else if (r == 5 || r == 6) { ch = '='; col = "#FFD54F"; }
                    else if (c < 12) { ch = 'r'; col = "#EF5350"; }
                    else { ch = 'b'; col = "#42A5F5"; }
                } else if (r >= 2 && r <= 3 && c <= 1) {
                    ch = 'R'; col = "#FF5252";
                } else if (r >= 8 && r <= 9 && c >= 22) {
                    ch = 'B'; col = "#40C4FF";
                } else if ((c % 4 == 0) && (r % 2 == 0)) {
                    ch = '+'; col = "#455A64";
                } else {
                    ch = '.'; col = "#37474F";
                }
                if (!col.equals(curColor)) {
                    if (curColor != null) sb.append("</font>");
                    sb.append("<font color='").append(col).append("'>");
                    curColor = col;
                }
                sb.append(ch);
            }
            if (curColor != null) sb.append("</font><font color='#78909C'>|</font>");
            if (r < ROWS - 1) sb.append("<br>");
        }
        sb.append("<br><font color='#78909C'>+----S:AUD(-72)------+B+</font></tt>");
        return sb.toString();
    }

    private String buildAimAndDistBar(double distIn, double aimErrDeg) {
        int filled = Range.clip((int) Math.round(Math.max(0.0, 1.0 - distIn / 72.0) * 10.0), 0, 10);
        StringBuilder distBar = new StringBuilder("<tt>[DIST:");
        distBar.append(distIn <= STOP_TOL_IN ? "<font color='#69F0AE'>" : "<font color='#40C4FF'>");
        for (int i = 0; i < 10; i++) distBar.append(i < filled ? '#' : '-');
        distBar.append(String.format("</font> %4.1f\"] ", distIn));

        int offset = Range.clip((int) Math.round(-aimErrDeg / 18.0), -4, 4);
        StringBuilder aimBar = new StringBuilder("[AIM:");
        aimBar.append(Math.abs(aimErrDeg) <= HEADING_TOL_DEG ? "<font color='#69F0AE'>" : "<font color='#FFD54F'>");
        for (int i = -4; i <= 4; i++) {
            if (i == offset) aimBar.append('O');
            else if (i == 0) aimBar.append('|');
            else aimBar.append('-');
        }
        aimBar.append(String.format("</font> %+4.0f°%s]</tt>", aimErrDeg,
                (distIn <= STOP_TOL_IN && Math.abs(aimErrDeg) <= HEADING_TOL_DEG) ? " READY" : ""));
        return distBar.append(aimBar).toString();
    }

    private char headingArrowChar(double deg) {
        double a = ((deg % 360.0) + 360.0) % 360.0;
        if (a < 45.0 || a >= 315.0) return '^';
        if (a < 135.0) return '<';
        if (a < 225.0) return 'v';
        return '>';
    }

    private double applyMinPower(double command, double minPower, double maxPower) {
        if (Math.abs(command) < 1e-6) return 0.0;
        return Range.clip(Math.signum(command) * Math.max(Math.abs(command), minPower), -maxPower, maxPower);
    }

    private void configureDrive(MotorMatch m, DcMotor.Direction d) {
        if (m == null) return;
        m.motor.setDirection(d); m.motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        m.motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); m.motor.setPower(0.0);
    }

    private String fmtM(MotorMatch m) { return m == null ? "<font color='#FF5252'>NONE</font>" : (m.shortHub + "P" + m.port + "(" + m.name + ")"); }

    private String listDetectedMotors() {
        List<DcMotorEx> all = hardwareMap.getAll(DcMotorEx.class);
        if (all.isEmpty()) return "NO MOTORS";
        StringBuilder sb = new StringBuilder();
        for (DcMotorEx m : all) {
            boolean isCtrl = m.getController() != null && m.getController().getConnectionInfo() != null && m.getController().getConnectionInfo().contains(CONTROL_HUB_TAG);
            Set<String> names = hardwareMap.getNamesOf(m);
            String n = (names != null && !names.isEmpty()) ? names.iterator().next() : ("port" + m.getPortNumber());
            if (sb.length() > 0) sb.append(", ");
            sb.append(isCtrl ? "C" : "E").append("P").append(m.getPortNumber()).append(":").append(n);
        }
        return sb.toString();
    }

    private double resolveMaxTicksPerSec(DcMotorEx m) {
        if (m.getMotorType() != null && m.getMotorType().getAchieveableMaxTicksPerSecond() > 100) return m.getMotorType().getAchieveableMaxTicksPerSecond();
        return FALLBACK_MAX_TPS;
    }

    private MotorMatch resolveHubMotor(int targetPort, String pref, boolean useCtrl, List<DcMotorEx> exclude) {
        List<DcMotorEx> all = hardwareMap.getAll(DcMotorEx.class);
        MotorMatch portOnly = null;
        String clean = (pref == null) ? "" : pref.trim();
        for (DcMotorEx m : all) {
            if (exclude != null && exclude.contains(m)) continue;
            boolean isCtrl = m.getController() != null && m.getController().getConnectionInfo() != null && m.getController().getConnectionInfo().contains(CONTROL_HUB_TAG);
            String tag = isCtrl ? "Ctrl" : "Exp";
            int p = m.getPortNumber(); Set<String> names = hardwareMap.getNamesOf(m);
            String n = (names != null && !names.isEmpty()) ? names.iterator().next() : ("port" + p);
            if (isCtrl == useCtrl && p == targetPort) {
                if (!clean.isEmpty() && clean.equalsIgnoreCase(n)) return new MotorMatch(m, n, tag, p);
                if (portOnly == null) portOnly = new MotorMatch(m, n, tag, p);
            }
        }
        if (!clean.isEmpty()) {
            for (DcMotorEx m : all) {
                if (exclude != null && exclude.contains(m)) continue;
                Set<String> names = hardwareMap.getNamesOf(m);
                if (names == null) continue;
                for (String n : names) {
                    if (n.equalsIgnoreCase(clean)) {
                        boolean isCtrl = m.getController() != null && m.getController().getConnectionInfo() != null && m.getController().getConnectionInfo().contains(CONTROL_HUB_TAG);
                        return new MotorMatch(m, n, isCtrl ? "Ctrl" : "Exp", m.getPortNumber());
                    }
                }
            }
        }
        return portOnly;
    }
}
