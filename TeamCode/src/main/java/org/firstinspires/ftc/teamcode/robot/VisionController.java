package org.firstinspires.ftc.teamcode.robot;

import android.graphics.Color;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import java.util.List;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

@Config
public class VisionController {

    private final WebcamName camera;
    private final Limelight3A limeLight;
    private ShotPlanner shooter;

    public void setSetupShooter(ShotPlanner shooter) {
        this.shooter = shooter;
        resetRaisedCellFilter();
    }
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;
    private BallDetector ballDetector;

    public static int REQUIRED_STABLE_FRAMES = 4;
    public static int LOST_FRAMES_TO_CLEAR = 10;

    public static float POLLEN_H_LO = 80,  POLLEN_H_HI = 110;
    public static float NECTAR_R_H_LO = 15,  NECTAR_R_H_HI = 35;
    public static float NECTAR_B_H_LO = 215, NECTAR_B_H_HI = 240;
    public static float POLLEN_S_MIN = 0.50f, POLLEN_V_MIN = 0.50f;
    public static float NECTAR_R_S_MIN = 0.45f, NECTAR_R_V_MIN = 0.50f;
    public static float NECTAR_B_S_MIN = 0.60f, NECTAR_B_V_MIN = 0.50f;

    private ShotPlanner.Target raisedTarget = null;
    private ShotPlanner.Target candidate = null;
    private int candidateFrames = 0;
    private int lostFrames = 0;
    private int lastSeenTagId = -1;
    private int lastTagCount = 0;

    public VisionController(RobotHardware robot, ShotPlanner shooter) {
        this(robot.camera, robot.limeLight, shooter);
    }

    private VisionController(WebcamName camera, Limelight3A limeLight, ShotPlanner shooter) {
        this.camera = camera;
        this.limeLight = limeLight;
        this.shooter = shooter;
    }

    // Position tests must not construct RobotHardware, reset encoders or command mechanisms.
    public static VisionController dashboardOnly(HardwareMap map) {
        VisionController vision = new VisionController(map.tryGet(WebcamName.class, "Webcam 1"),
                map.tryGet(Limelight3A.class, "limeLight"), null);
        vision.initPreviewCamera();
        return vision;
    }

    public void initPreviewCamera() {
        if (camera == null) return;
        try {
            initAprilTag();
            setBallDetectionEnabled(false);
        } catch (RuntimeException e) {
            android.util.Log.w("VisionController", "C270 preview unavailable", e);
        }
    }

    // ---- C270 / VisionPortal ---------------------------------------------

    public static boolean ENABLE_C270_APRILTAG = false;

    public static volatile boolean DASHBOARD_STREAM = true;
    // 0 = C270 through the VisionPortal, 1 = Limelight. The dashboard holds
    // one stream at a time, so this selects rather than adds.
    public static volatile int DASHBOARD_CAM = 1;

    private boolean streamOn = false;
    private DashboardLimelight dashboardLimelight;
    private HiveSnapshot preview;

    // The Driver Station requests individual frames only during INIT.
    public void beginHivePreview() {
        startHiveAprilTagPipeline();
        preview = new HiveSnapshot();
        org.firstinspires.ftc.robotcore.external.stream.CameraStreamServer
                .getInstance().setSource(preview);
    }

    public void endHivePreview() {
        if (preview == null) return;
        preview.close();
        org.firstinspires.ftc.robotcore.external.stream.CameraStreamServer
                .getInstance().setSource(null);
        preview = null;
    }

    public String hiveCameraStatus() {
        if (!isLimelightConnected()) return "Offline";
        LLResult r = limeLight.getLatestResult();
        if (r == null) return "Waiting for camera";
        if (r.getPipelineIndex() != HIVE_PIPELINE) return "Wrong pipeline " + r.getPipelineIndex();
        long age = r.getStaleness();
        if (age < 0 || age > 150) return "Stale " + age + " ms";
        List<LLResultTypes.FiducialResult> tags = r.getFiducialResults();
        if (!r.isValid() || tags == null || tags.isEmpty()) return "No tags | " + age + " ms";
        StringBuilder ids = new StringBuilder("Tags ");
        for (LLResultTypes.FiducialResult tag : tags) ids.append(tag.getFiducialId()).append(' ');
        return ids.append("| ").append(age).append(" ms").toString();
    }
    private int streamCam = -1;

    public void serviceDashboardStream() {
        FtcDashboard dash = FtcDashboard.getInstance();
        int cam = DASHBOARD_CAM == 1 ? 1 : 0;
        boolean have = cam == 1 ? limeLight != null : visionPortal != null
                && visionPortal.getCameraState() == VisionPortal.CameraState.STREAMING;
        boolean want = DASHBOARD_STREAM && have && dash != null && dash.isEnabled();
        if (streamOn && (!want || streamCam != cam)) stopDashboardStream();
        if (streamOn) return;
        if (!want) return;

        if (cam == 1) {
            dashboardLimelight = new DashboardLimelight();
            dash.startCameraStream(dashboardLimelight, 0);
        } else {
            dash.startCameraStream(visionPortal, 10);
        }
        streamCam = cam;
        streamOn = true;
    }

    public void stopDashboardStream() {
        if (!streamOn) return;
        streamOn = false;
        streamCam = -1;
        FtcDashboard dash = FtcDashboard.getInstance();
        if (dash != null) dash.stopCameraStream();
        if (dashboardLimelight != null) dashboardLimelight.close();
        dashboardLimelight = null;
    }

    public boolean isDashboardStreaming() { return streamOn; }
    public int dashboardCam() { return streamCam; }

    public String dashboardStatus() {
        if (!DASHBOARD_STREAM) return "Off";
        if (streamOn) return streamCam == 1 ? dashboardLimelight.status() : "C270";
        if (DASHBOARD_CAM == 1 && limeLight == null) return "Limelight unavailable";
        if (DASHBOARD_CAM != 1) {
            if (visionPortal == null) return "C270 unavailable";
            if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING)
                return "C270 " + visionPortal.getCameraState();
        }
        return "Enable FTC Dashboard";
    }

    public void initAprilTag() {
        if (visionPortal != null) return;
        ballDetector = new BallDetector();
        VisionPortal.Builder b = new VisionPortal.Builder()
                .setCamera(camera)
                .setCameraResolution(new android.util.Size(640, 480));

        if (ENABLE_C270_APRILTAG) {
            aprilTag = new AprilTagProcessor.Builder()
                    .setDrawAxes(false)
                    .setDrawCubeProjection(false)
                    .setDrawTagOutline(false)
                    .setCameraPose(RobotHardware.cameraPosition, RobotHardware.cameraOrientation)
                    .build();
            b.addProcessor(aprilTag);
        }
        b.addProcessor(ballDetector);
        visionPortal = b.build();
    }

    public BallDetector getBallDetector() { return ballDetector; }

    public void setPose(double xIn, double yIn, double yawDeg) {
        if (ballDetector != null) ballDetector.setPose(xIn, yIn, yawDeg);
    }

    public BallDetector.Detection nearestWantedBall(int allianceNectarColorId) {
        return ballDetector == null ? null : ballDetector.nearestWanted(allianceNectarColorId);
    }

    public AprilTagProcessor getAprilTag() { return aprilTag; }
    public VisionPortal getVisionPortal() { return visionPortal; }

    // The processor is never disabled: that would stop processFrame, and
    // with it the upside-down correction the stream depends on.
    public void setBallDetectionEnabled(boolean on) {
        if (visionPortal == null || ballDetector == null || on == ballDetectionOn) return;
        ballDetector.setAccepting(on);
        ballDetectionOn = on;
    }

    public boolean isBallDetectionEnabled() { return ballDetectionOn; }

    private boolean ballDetectionOn = true;

    // ---- Limelight pipelines ---------------------------------------------

    private int currentPipeline = -1;

    public int getCurrentPipeline() { return currentPipeline; }

    public void forcePipeline(int index) {
        limeLight.setPollRateHz(POLL_RATE_HZ);
        limeLight.pipelineSwitch(index);
        limeLight.start();
        currentPipeline = index;
        resetRaisedCellFilter();
    }

    public boolean isLimelightConnected() { return limeLight != null && limeLight.isConnected(); }

    public double limelightAgeSec() { return limeLight.getTimeSinceLastUpdate(); }

    public static int POLL_RATE_HZ = 100;

    public static int HIVE_PIPELINE = 1;

    public void startHiveAprilTagPipeline() {
        if (currentPipeline == HIVE_PIPELINE) return;
        limeLight.setPollRateHz(POLL_RATE_HZ);
        limeLight.pipelineSwitch(HIVE_PIPELINE);
        limeLight.start();
        currentPipeline = HIVE_PIPELINE;
        resetRaisedCellFilter();
    }

    public void startFlowerCountPipeline() {
    }

    // ---- raised-cell detection -------------------------------------------

    public ShotPlanner.Target updateRaisedTarget() {
        LLResult result = limeLight.getLatestResult();
        if (result == null) {
            noteLost();
            return raisedTarget;
        }

        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();

        lastRawIds = "";
        lastRawCount = 0;
        if (tags != null) {
            lastRawCount = tags.size();
            StringBuilder sb = new StringBuilder();
            for (LLResultTypes.FiducialResult f : tags) {
                sb.append(f.getFiducialId()).append(' ');
            }
            lastRawIds = sb.toString().trim();
        }

        if (tags == null || tags.isEmpty()) {
            noteLost();
            return raisedTarget;
        }

        int scoringVotes = 0, audVotes = 0, seen = 0, firstId = -1;
        for (LLResultTypes.FiducialResult f : tags) {
            ShotPlanner.Target t = shooter.targetForTagId(f.getFiducialId());
            if (t == null) continue;
            seen++;
            if (firstId < 0) firstId = f.getFiducialId();
            if (t == ShotPlanner.Target.SCORING_SIDE) scoringVotes++; else audVotes++;
        }
        lastTagCount = seen;

        if (seen == 0) { noteLost(); return raisedTarget; }
        lastSeenTagId = firstId;
        lostFrames = 0;

        ShotPlanner.Target vote = scoringVotes >= audVotes
                ? ShotPlanner.Target.SCORING_SIDE : ShotPlanner.Target.AUDIENCE_SIDE;

        if (vote == candidate) {
            if (candidateFrames < REQUIRED_STABLE_FRAMES) candidateFrames++;
        } else {
            candidate = vote;
            candidateFrames = 1;
        }
        if (candidateFrames >= REQUIRED_STABLE_FRAMES) raisedTarget = candidate;
        return raisedTarget;
    }

    private void noteLost() {
        lastTagCount = 0;
        lostFrames++;
        if (candidateFrames > 0) candidateFrames--;
        if (lostFrames >= LOST_FRAMES_TO_CLEAR) {
            candidate = null;
            candidateFrames = 0;
            raisedTarget = null;
        }
    }

    public int getCandidateFrames() { return candidateFrames; }
    public int getLostFrames() { return lostFrames; }

    private String lastRawIds = "";
    private int lastRawCount = 0;
    public String getLastRawIds() { return lastRawIds; }
    public int getRawTagCount() { return lastRawCount; }

    public ShotPlanner.Target getRaisedTarget() { return raisedTarget; }
    public boolean isTargetKnown() { return raisedTarget != null; }
    public int getLastSeenTagId() { return lastSeenTagId; }
    public int getVisibleTagCount() { return lastTagCount; }

    private void resetRaisedCellFilter() {
        candidate = null;
        candidateFrames = 0;
        lostFrames = 0;
        raisedTarget = null;
        lastTagCount = 0;
    }

    // ---- flower pollen count ----------------------------------------------

    public int getFlowerPollenCount() {
        if (ballDetector == null) return -1;
        return ballDetector.pollenInView();
    }

    // ---- lifecycle --------------------------------------------------------

    public void stopLimelight() {
        if (limeLight != null && currentPipeline != -1) limeLight.stop();
        currentPipeline = -1;
    }

    public void stop() {
        stopDashboardStream();
        endHivePreview();
        if (visionPortal != null) {
            visionPortal.close();
            visionPortal = null;
        }
        stopLimelight();
    }

    // ---- colour sensors ---------------------------------------------------

    // The four conveyor bed sensors only. Distance, no colour: a ball on
    // the bed is already sorted, so the index does not care which it is.
    public static double DISTANCE_BED_MM = 40.0;

    private double bedL = 999, bedR = 999;

    public boolean ballCheck(RevColorSensorV3 sensorL, RevColorSensorV3 sensorR) {
        return ballCheck(sensorL, sensorR, DISTANCE_BED_MM);
    }

    public boolean ballCheck(RevColorSensorV3 sensorL, RevColorSensorV3 sensorR, double thresholdMm) {
        bedL = sensorL.getDistance(DistanceUnit.MM);
        bedR = sensorR.getDistance(DistanceUnit.MM);
        return (bedL >= 0 && bedL < thresholdMm) || (bedR >= 0 && bedR < thresholdMm);
    }

    // Last pair ballCheck read. No extra bus traffic.
    public double bedLastL() { return bedL; }
    public double bedLastR() { return bedR; }

    public double intakeDistL() { return distL; }
    public double intakeDistR() { return distR; }
    public double rawIntakeL() { return rawL; }
    public double rawIntakeR() { return rawR; }
    public int intakeColL()     { return colL; }
    public int intakeColR()     { return colR; }
    public int intakeLvlL()     { return lvlL; }
    public int intakeLvlR()     { return lvlR; }

    // I2C, so not bulk cached: one distance and one RGB per sensor.

    // Left ramp only. Right-side thresholds are in IntakeController.
    public static double DISTANCE_INTAKE_MM = IntakeController.DEFAULT_TRIGGER_MM;
    public static int MIN_LEVEL = 0;

    private double distL = 999, distR = 999;
    private double rawL, rawR;
    private double rightColorMm = IntakeController.RIGHT_TRIGGER_MM;

    public String entranceSummary(boolean leftArmed, boolean rightArmed) {
        return String.format(java.util.Locale.US, "L %.0f %s | R %.0f %s mm",
                rawL, leftArmed ? colorName(colL) : "STARTUP",
                rawR, rightArmed ? colorName(colR) : "STARTUP");
    }
    private int colL = 0, colR = 0, lvlL = 0, lvlR = 0;
    private double minSeenL = 999, minSeenR = 999;
    private final AdaptiveIntakeColor adaptiveIntakeColor=new AdaptiveIntakeColor();
    private boolean combinedIntakeSample, sampledIntakeL, sampledIntakeR;
    private final int[] rgbL=new int[3], rgbR=new int[3];
    private final float[] hsvL = new float[3], hsvR = new float[3];

    public int ballColor(RevColorSensorV3 sensorL, RevColorSensorV3 sensorR,
                         IntakeController intake, Runnable stopRoller) {
        combinedIntakeSample=intake.practiceColorSampling();
        rawL = distL = sensorL.getDistance(DistanceUnit.MM);
        rawR = distR = sensorR.getDistance(DistanceUnit.MM);
        intake.distances(distL, distR, DISTANCE_INTAKE_MM, Math.max(DISTANCE_INTAKE_MM + 1, IntakeController.CLEAR_MM));
        if (intake.stopForVote()) stopRoller.run();
        // Ignore stale startup readings for routing and inventory as well.
        if (!intake.leftArmed() || !IntakeController.valid(distL)) distL = Double.POSITIVE_INFINITY;
        if (!intake.rightArmed() || !IntakeController.valid(distR)) distR = Double.POSITIVE_INFINITY;
        rightColorMm = intake.rightTrigger(DISTANCE_INTAKE_MM);
        colL = readColorAt(sensorL, distL, hsvL, true, intake.leftColorLimit(DISTANCE_INTAKE_MM));
        if(combinedIntakeSample)
            colL=adaptiveIntakeColor.sample(System.nanoTime()/1000000L,intake.active(),distL,
                    hsvL[0],hsvL[1],hsvL[2],lvlL,colL);
        // Capture the right ramp while a ball is crossing, even outside
        // its tight routing gate. Keep that extra evidence diagnostic only.
        double rightSampleMm=combinedIntakeSample && intake.active()?Math.max(rightColorMm,40):rightColorMm;
        colR = readColorAt(sensorR, distR, hsvR, false, rightSampleMm);
        if(distR>=rightColorMm) colR=0;
        if (distL < minSeenL) minSeenL = distL;
        if (distR < minSeenR) minSeenR = distR;
        int color = combineColors(colL, colR, distL, distR);
        return color;
    }

    public void resetIntakeMin() { minSeenL = 999; minSeenR = 999; adaptiveIntakeColor.reset(); }
    void resetIntakeColorEvidence() {adaptiveIntakeColor.reset();}

    public String intakeRaw() {
        return String.format(java.util.Locale.US, "L %s | R %s  near %.0f/%.0f  gates %.0f/%.0fmm lvl %.0f",
                one(rawL, hsvL, colL, lvlL, DISTANCE_INTAKE_MM), one(rawR, hsvR, colR, lvlR, rightColorMm),
                minSeenL, minSeenR, DISTANCE_INTAKE_MM, rightColorMm, (double) MIN_LEVEL);
    }

    public String intakeColorFrame() {
        return String.format(java.util.Locale.US,
                "combined=%s scaledRGB65535 Ldist=%.2f Lrgb=%d/%d/%d Llevel=%d Lhsv=%.2f/%.4f/%.4f Lclass=%d Lsampled=%s Rdist=%.2f Rrgb=%d/%d/%d Rlevel=%d Rhsv=%.2f/%.4f/%.4f Rclass=%d Rsampled=%s",
                combinedIntakeSample,rawL,rgbL[0],rgbL[1],rgbL[2],lvlL,hsvL[0],hsvL[1],hsvL[2],colL,sampledIntakeL,
                rawR,rgbR[0],rgbR[1],rgbR[2],lvlR,hsvR[0],hsvR[1],hsvR[2],colR,sampledIntakeR);
    }

    private String one(double d, float[] hsv, int c, int lvl, double threshold) {
        if (d >= threshold) {
            return String.format(java.util.Locale.US, "%.0fmm FAR", d);
        }
        return String.format(java.util.Locale.US, "%.0fmm L%d h%.0f s%.2f %s",
                d, lvl, hsv[0], hsv[1], colorName(c));
    }

    private int combineColors(int left, int right, double distL, double distR) {
        if (left == 0) return right;
        if (right == 0) return left;
        if (left == right) return left;
        return distL <= distR ? left : right;
    }

    private int readColorAt(RevColorSensorV3 sensor, double distMm, float[] hsv, boolean isLeft, double threshold) {
        hsv[0] = -1; hsv[1] = 0; hsv[2] = 0;
        if (isLeft) lvlL = 0; else lvlR = 0;
        int[] raw=isLeft?rgbL:rgbR;
        java.util.Arrays.fill(raw,0);
        if(isLeft) sampledIntakeL=false; else sampledIntakeR=false;
        if (!Double.isFinite(distMm) || distMm >= threshold) return 0;
        if(isLeft) sampledIntakeL=true; else sampledIntakeR=true;
        int r,g,b;
        if(combinedIntakeSample) {
            com.qualcomm.robotcore.hardware.NormalizedRGBA frame=sensor.getNormalizedColors();
            r=Math.round(frame.red*65535);g=Math.round(frame.green*65535);b=Math.round(frame.blue*65535);
        } else { r=sensor.red();g=sensor.green();b=sensor.blue(); }
        int[] rgb=isLeft?rgbL:rgbR;rgb[0]=r;rgb[1]=g;rgb[2]=b;
        int level = r + g + b;
        if (isLeft) lvlL = level; else lvlR = level;
        int max = Math.max(r, Math.max(g, b));
        if (max == 0) return 0;
        Color.RGBToHSV(r * 255 / max, g * 255 / max, b * 255 / max, hsv);
        int c = classify(hsv[0], hsv[1], hsv[2]);
        return (c != 0 && level >= MIN_LEVEL) ? c : 0;
    }

    // Same gates and the same normalisation readColorAt uses, callable
    // without a VisionController. 0 none, 1 pollen, 2 red, 3 blue.
    public static int colourOf(RevColorSensorV3 sensor) {
        if (sensor == null) return 0;
        if (sensor.getDistance(DistanceUnit.MM) >= DISTANCE_INTAKE_MM) return 0;
        int r = sensor.red(), g = sensor.green(), b = sensor.blue();
        int max = Math.max(r, Math.max(g, b));
        if (max == 0) return 0;
        float[] hsv = new float[3];
        Color.RGBToHSV(r * 255 / max, g * 255 / max, b * 255 / max, hsv);
        int c = classify(hsv[0], hsv[1], hsv[2]);
        return (c != 0 && r + g + b >= MIN_LEVEL) ? c : 0;
    }

    public static int classify(float h, float s, float v) {
        if (h >= POLLEN_H_LO && h <= POLLEN_H_HI
                && s >= POLLEN_S_MIN && v >= POLLEN_V_MIN) return 1;
        if (h >= NECTAR_R_H_LO && h <= NECTAR_R_H_HI
                && s >= NECTAR_R_S_MIN && v >= NECTAR_R_V_MIN) return 2;
        if (h >= NECTAR_B_H_LO && h <= NECTAR_B_H_HI
                && s >= NECTAR_B_S_MIN && v >= NECTAR_B_V_MIN) return 3;
        return 0;
    }

    public static String colorName(int c) {
        switch (c) {
            case 1:  return "POLLEN";
            case 2:  return "NECTAR_RED";
            case 3:  return "NECTAR_BLUE";
            default: return "none";
        }
    }
}
