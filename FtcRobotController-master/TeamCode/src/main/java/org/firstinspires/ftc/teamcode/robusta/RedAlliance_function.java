//package org.firstinspires.ftc.teamcode.robusta;
//
//import com.pedropathing.geometry.BezierCurve;
//import com.qualcomm.robotcore.eventloop.opmode.OpMode;
//import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
//import com.qualcomm.robotcore.util.ElapsedTime;
//
//import org.firstinspires.ftc.teamcode.robusta.subsystem.AutoTurret;
//import org.firstinspires.ftc.teamcode.robusta.subsystem.AutoShooter;
//import org.firstinspires.ftc.teamcode.robusta.subsystem.BallKicker;
//import org.firstinspires.ftc.teamcode.robusta.subsystem.Gate;
//import org.firstinspires.ftc.teamcode.robusta.subsystem.Transit;
//import org.firstinspires.ftc.teamcode.robusta.subsystem.newconstant;
//
//import com.pedropathing.geometry.BezierLine;
//import com.pedropathing.follower.Follower;
//import com.pedropathing.paths.PathChain;
//import com.pedropathing.geometry.Pose;
//
//@Autonomous(name = "Pedro Auto", group = "Autonomous")
//public class RedAlliance_function extends OpMode {
//
//    // =========================================================================
//    //  TUNABLE CONSTANTS
//    // =========================================================================
//    public static double AUTO_DURATION_MS   = 30000;
//    public static double WAIT_SHOOT_MS      = 2000;  // how long to keep firing
//    public static double WAIT_INTAKE_MS     = 2500;  // how long to keep intaking
//    public static double SETTLE_TIME_MS     = 200;   // time to stop momentum before reversing
//
//    // Shooter / intake power
//    public static double INTAKE_POWER       = -1.0;  // negative = intake direction for Transit
//    public static double OUTTAKE_POWER      = 1.0;
//
//    // Kicker cycling times (used in continuous / last-ball fire mode)
//    public static double KICK_DURATION_MS   = 250;   // how long the kicker stays extended
//    public static double RESET_DURATION_MS  = 250;   // how long the kicker stays retracted before next kick
//
//    // [STEP MODE] If true, the state machine ONLY advances when you press 'X'
//    public static boolean STEP_MODE         = true;
//
//    // Starting Pose explicitly matches the first path's start pose and heading
//    public static Pose STARTING_POSE = new Pose(115.6, 132.1, Math.toRadians(38));
//
//    // =========================================================================
//    //  SUBSYSTEMS
//    // =========================================================================
//    public  Follower    follower;
//    private AutoShooter  turret;
//    private AutoShooter shooter;
//    private BallKicker  kicker;
//    private Gate        gate;
//    private Transit     transit;
//    private Paths       paths;
//
//    // =========================================================================
//    //  STATE
//    // =========================================================================
//    private int     pathState        = 0;
//    public  int     finalTurretTicks = 0;
//    public  double  finalTurretAngle = 0;
//    private boolean autoFinished     = false;
//
//    // Gamepad edge detection
//    private boolean lastX            = false;
//
//    // Continuous fire mode — used when we want kicker + intake cycling together
//    // (e.g. final ball, or any time a single preloaded ball must be forced through)
//    private boolean continuousFire   = false;
//    private boolean kickerExtended   = false;
//
//    private final ElapsedTime stateTimer  = new ElapsedTime();
//    private final ElapsedTime autoTimer   = new ElapsedTime();
//    private final ElapsedTime kickerTimer = new ElapsedTime();
//
//    // =========================================================================
//    //  INIT & START
//    // =========================================================================
//    @Override
//    public void init() {
//        follower = newconstant.createFollower(hardwareMap);
//        follower.setStartingPose(STARTING_POSE);
//
//        turret  = new AutoTurret(hardwareMap);
//        shooter = new AutoShooter(hardwareMap);
//        kicker  = new BallKicker(hardwareMap);
//        gate    = new Gate(hardwareMap);
//        transit = new Transit(hardwareMap);
//        paths   = new Paths(follower);
//
//        shooter.init();
//        kicker.init();
//        gate.init();
//
//        telemetry.addLine("Initialized and Ready");
//        telemetry.addData("Step Mode", STEP_MODE ? "ENABLED (Press Gamepad 1 X to advance)" : "DISABLED (Full Auto)");
//        telemetry.update();
//    }
//
//    @Override
//    public void start() {
//        autoTimer.reset();
//        AutoTurret.COORD_OFFSET_DEG = -28;
//        turret.init(follower);
//        setPathState(0);
//    }
//
//    // =========================================================================
//    //  LOOP
//    // =========================================================================
//    @Override
//    public void loop() {
//        follower.update();
//        turret.update(follower);
//        shooter.update(follower);   // updates hood angle + radial velocity compensation
//
//        // ── Gamepad edge detection ─────────────────────────────────────────
//        boolean currentX    = gamepad1.x;
//        boolean xJustPressed = currentX && !lastX;
//        lastX = currentX;
//
//        // ── Safety: capture turret before time runs out ────────────────────
//        if (!STEP_MODE && !autoFinished && autoTimer.milliseconds() >= AUTO_DURATION_MS - 150) {
//            captureFinalTurretPosition();
//        }
//
//        // ── Continuous fire cycling (last-ball / single-ball mode) ─────────
//        // When continuousFire is true, the kicker oscillates automatically
//        // and the transit feeds balls while the flywheel spins. This ensures
//        // that even if only one ball remains, it will be launched reliably.
//        if (continuousFire) {
//            if (!kickerExtended && kickerTimer.milliseconds() >= RESET_DURATION_MS) {
//                kicker.kick();
//                kickerExtended = true;
//                kickerTimer.reset();
//            } else if (kickerExtended && kickerTimer.milliseconds() >= KICK_DURATION_MS) {
//                kicker.reset();
//                kickerExtended = false;
//                kickerTimer.reset();
//            }
//            // Keep transit running as an intake to push balls toward shooter
//            transit.setPower(INTAKE_POWER);
//        }
//
//        // ── Main state machine ────────────────────────────────────────────
//        if (!autoFinished) {
//            autonomousPathUpdate(xJustPressed);
//        }
//
//        // ── Telemetry ──────────────────────────────────────────────────────
//        telemetry.addData("--- STATE ---", "Case: %d | Time: %.2fs", pathState, stateTimer.seconds());
//
//        if (STEP_MODE) {
//            telemetry.addData("Mode", "STEP MODE — PRESS GAMEPAD 1 'X' TO ADVANCE");
//        } else {
//            telemetry.addData("Auto Remaining", "%.1fs", (AUTO_DURATION_MS - autoTimer.milliseconds()) / 1000.0);
//        }
//
//        telemetry.addData("Position", "X: %.2f, Y: %.2f, H: %.2f",
//                follower.getPose().getX(),
//                follower.getPose().getY(),
//                Math.toDegrees(follower.getPose().getHeading()));
//
//        telemetry.addData("--- SHOOTER ---", "");
//        telemetry.addData("Target RPM",   "%.0f",  shooter.getTargetRPM());
//        telemetry.addData("Current RPM",  "%.0f",  shooter.getCurrentRPM());
//        telemetry.addData("Continuous Fire", continuousFire ? "ON" : "OFF");
//
//        telemetry.addData("--- TURRET ---", "");
//        telemetry.addData("Turret Angle", "%.2f deg", turret.getCurrentAngle());
//        telemetry.addData("Turret Ticks", turret.getRawTicks());
//        telemetry.addData("On Target",    turret.isOnTarget() ? "YES" : "NO");
//
//        if (autoFinished) {
//            telemetry.addData("--- FINAL TURRET (HANDOFF) ---", "SAVED");
//        }
//
//        telemetry.update();
//    }
//
//    // =========================================================================
//    //  SHOOTING HELPERS
//    // =========================================================================
//
//    /**
//     * Standard fire: spin up flywheel, open gate, and begin continuous kicker/intake
//     * cycling so balls are fed through reliably whether there is one or many.
//     */
//    private void fire() {
//        shooter.setSpinning(true);
//        gate.clear();
//        startContinuousFire();
//    }
//    private void spin(){
//        shooter.setSpinning(true);
//    }
//
//    /**
//     * Stop firing: halt kicker cycling, block gate, stop flywheel.
//     * The transit is also stopped here; call startIntake() separately if needed
//     * immediately after.
//     */
//    private void stopFire() {
//        stopContinuousFire();
//        gate.block();
//        shooter.setSpinning(false);
//    }
//
//    /** Begin continuous kicker + intake cycling (kicker oscillates automatically in loop()). */
//    private void startContinuousFire() {
//        if (!continuousFire) {
//            continuousFire  = true;
//            kickerExtended  = false;
//            kickerTimer.reset();
//        }
//    }
//
//    /** Stop continuous kicker cycling and retract the kicker. */
//    private void stopContinuousFire() {
//        continuousFire = false;
//        kicker.reset();
//        transit.setPower(0);
//    }
//
//    // =========================================================================
//    //  INTAKE HELPERS
//    // =========================================================================
//
//    /**
//     * Runs transit as intake AND keeps the shooter spinning simultaneously.
//     * The shooter stays hot during intake so it is ready to fire the moment
//     * we return to the shoot position — no spin-up delay.
//     */
//    private void startIntake() {
//        shooter.setSpinning(true);   // keep flywheel spinning during intake
//        gate.block();                // gate stays closed so balls don't feed through yet
//        transit.setPower(INTAKE_POWER);
//    }
//
//    private void stopIntake() {
//        transit.setPower(0);
//        // Shooter intentionally left spinning — stopFire() shuts it down when needed
//    }
//
//    // =========================================================================
//    //  HELPERS
//    // =========================================================================
//    private void setPathState(int state) {
//        pathState = state;
//        stateTimer.reset();
//    }
//
//    private void captureFinalTurretPosition() {
//        if (!autoFinished) {
//            autoFinished     = true;
//            finalTurretTicks = turret.getRawTicks();
//            finalTurretAngle = turret.getCurrentAngle();
//        }
//    }
//
//    private boolean shouldAdvance(boolean autoCondition, boolean xJustPressed) {
//        return STEP_MODE ? xJustPressed : autoCondition;
//    }
//
//    // =========================================================================
//    //  PATH STATE MACHINE (Synchronized & Step-Capable)
//    // =========================================================================
//    public void autonomousPathUpdate(boolean xJustPressed) {
//        switch (pathState) {
//
//            // ── CYCLE 1 ───────────────────────────────────────────────────────
//            case 0:
//                // Instantly spin up and fire from starting position.
//                // Continuous fire mode feeds & kicks simultaneously.
//                if (shouldAdvance(true, xJustPressed)) {
//                    spin();
//                    follower.setMaxPower(0.4);
//                    follower.followPath(paths.strsht);
//                    if (stateTimer.milliseconds()>=WAIT_SHOOT_MS){
//                        startContinuousFire();
//                        stateTimer.reset();
//                    }else if (stateTimer.milliseconds()>=WAIT_SHOOT_MS+2000&&!follower.isBusy()){
//                        setPathState(1);
//                        stopContinuousFire();
//                        follower.setMaxPower(1);
//                    }
//                }
//                break;
//
//
//
//            case 1:
//                // Arrived at shoot position 1 (90, 100) — drive toward intake zone.
//                if (shouldAdvance(!follower.isBusy(), xJustPressed)) {
//                    follower.followPath(paths.int1, true);
//                    setPathState(2);
//                }
//                break;
//
//            case 2:
//                if (shouldAdvance(!follower.isBusy(), xJustPressed)) {
//                    follower.followPath(paths.int1d, true);
//                    startIntake();
//                    setPathState(3);
//                }
//                break;
////
////            case 4:
////                // Path done, wait for momentum to die before intaking.
////                if (shouldAdvance(!follower.isBusy(), xJustPressed)) {
////                    setPathState(5);
////                }
////                break;
//
//            case 3:
//                // Settle timer, then start intake + shooter simultaneously and head to shoot2.
//                if (shouldAdvance(!follower.isBusy(), xJustPressed)) {
//                    spin();    // intake + shooter both running
//                    stopIntake();
//                    follower.followPath(paths.sht1, true);
//                    setPathState(4);
//                    stateTimer.reset();
//                }
//                break;
//
//            // ── CYCLE 2 ───────────────────────────────────────────────────────
//            case 4:
//                // Arrived at shoot2 — stop intake and fire.
//                if (shouldAdvance(!follower.isBusy(), xJustPressed)) {
//                    startContinuousFire();           // shooter was already spinning; gate opens + kicker cycles
//                    if (stateTimer.milliseconds()>=2200){
//                        setPathState(5);
//                        stopContinuousFire();
//                    }
//                }
//                break;
//
//            case 5:
//                if (shouldAdvance(!follower.isBusy(), xJustPressed)) {
//                    follower.followPath(paths.int2, true);
//                    setPathState(6);
//                }
//                break;
//
//            case 6:
//                // Arrived at intake 2 — start intake (shooter hot) immediately.
//                if (shouldAdvance(!follower.isBusy(), xJustPressed)) {
//                    startIntake();
//                    follower.followPath(paths.int2d);
//                    setPathState(7);
//                }
//                break;
//            case 7: if (shouldAdvance(!follower.isBusy(),true)){
//                if (stateTimer.milliseconds()>=2500){
//                    setPathState(8);
//                    stopIntake();
//                }
//                break;
//            }
//            case 8:
//                // Full WAIT_INTAKE_MS also acts as settle time.
//                if (shouldAdvance(!follower.isBusy(), xJustPressed)) {
//                    follower.followPath(paths.int2dD, true);
//                    setPathState(9);
//                }
//                break;
//
//            // ── CYCLE 3 ───────────────────────────────────────────────────────
//            case 9:
//                if (shouldAdvance(!follower.isBusy(), xJustPressed)) {
//                    spin();
//                    follower.followPath(paths.sht2,true);
//                    setPathState(10);
//                    stateTimer.reset();
//
//                }
//                break;
//            case 10:
//                if (shouldAdvance(!follower.isBusy(),xJustPressed)){
//                    startContinuousFire();
//                    if (stateTimer.milliseconds()>=2000){
//                        stopContinuousFire();
//                        setPathState(11);
//                    }
//                }
//                break;
//            case 11:
//                if (shouldAdvance(!follower.isBusy(), xJustPressed)) {
//                    follower.followPath(paths.int3, true);
//                    setPathState(12);
//                }
//                break;
//
//            case 12:
//                if (shouldAdvance(!follower.isBusy(), xJustPressed)) {
//                    startIntake();
//                    follower.followPath(paths.int3d);
//                    startIntake();
//                    stateTimer.reset();
//                    setPathState(13);
//                }
//                break;
//            case 13: if (shouldAdvance(!follower.isBusy(),true)){
//                if (stateTimer.milliseconds()>=2500){
//                    setPathState(14);
//                    stopIntake();
//                }
//                break;
//            }
//
//            case 14:
//                // Settle then intake (shooter hot) while driving toward shoot4.
//                if (shouldAdvance(!follower.isBusy(), xJustPressed)) {
//                    stopIntake();
//                    follower.followPath(paths.int3dD, true);
//                    setPathState(15);
//                    stateTimer.reset();
//                }
//                break;
//
//            case 15:
//                if (shouldAdvance(!follower.isBusy(),xJustPressed)){
//                    spin();
//                    follower.followPath(paths.sht3);
//                    setPathState(16);
//                    stateTimer.reset();
//                }
//                break;
//
//            // ── CYCLE 4 & FINAL SHOOT ─────────────────────────────────────────
//            case 16:
//                if (shouldAdvance(!follower.isBusy(), xJustPressed)) {
//                    startContinuousFire();
//                    if (stateTimer.milliseconds()>=2000){
//                        setPathState(17);
//                        stopContinuousFire();}
//                }
//                break;
//
//            case 17:
//                if (shouldAdvance(!follower.isBusy(), xJustPressed)) {
//                    follower.followPath(paths.int4, true);
//                    setPathState(18);
//                }
//                break;
//
//            case 18:
//                if (shouldAdvance(!follower.isBusy(), xJustPressed)) {
//                    follower.followPath(paths.int4d, true);
//                    startIntake();
//                    setPathState(19);
//                }
//                break;
//
//            case 19:
//                if (shouldAdvance(!follower.isBusy(), xJustPressed)) {
//                    follower.followPath(paths.sht4, true);
//                    setPathState(20);
//                    spin();
//                }
//                break;
//
//            case 20:
//                // Final shoot — continuous fire ensures any remaining balls are launched.
//                if (shouldAdvance(!follower.isBusy(), xJustPressed)) {
//                    startContinuousFire();
//                    if (stateTimer.milliseconds()>=2000){
//                        setPathState(21);
//                        stopContinuousFire();}
//                }
//
//                break;
//
//            // ── PARKING ───────────────────────────────────────────────────────
//            case 21:
//                if (shouldAdvance(!follower.isBusy(), xJustPressed)) {
//                    stopContinuousFire();
//                    follower.followPath(paths.park, true);
//                    setPathState(22);
//                }
//                break;
//
//            case 22:
//                if (shouldAdvance(!follower.isBusy(), xJustPressed)) {
//                    captureFinalTurretPosition();
//                }
//                break;
//        }
//    }
//
//    // =========================================================================
//    //  PATHS
//    // =========================================================================
//    public static class Paths {
//        public PathChain strsht;
//        public PathChain int1;
//        public PathChain int1d;
//        public PathChain sht1;
//        public PathChain int2;
//        public PathChain int2d;
//        public PathChain int2dD;
//        public PathChain sht2;
//        public PathChain int3;
//        public PathChain int3d;
//        public PathChain int3dD;
//        public PathChain sht3;
//        public PathChain int4;
//        public PathChain int4d;
//        public PathChain sht4;
//        public PathChain park;
//
//        public Paths(Follower follower) {
//            strsht = follower.pathBuilder()
//                    .addPath(
//                            new BezierLine(
//                                    new Pose(115.600, 132.100),
//                                    new Pose(90.100, 100.200)
//                            )
//                    )
//                    .setLinearHeadingInterpolation(Math.toRadians(38), Math.toRadians(38))
//                    .build();
//
//            int1 = follower.pathBuilder()
//                    .addPath(
//                            new BezierLine(
//                                    new Pose(90.100, 100.200),
//                                    new Pose(100.200, 59.500)
//                            )
//                    )
//                    .setLinearHeadingInterpolation(Math.toRadians(38), Math.toRadians(0))
//                    .build();
//
//            int1d = follower.pathBuilder()
//                    .addPath(
//                            new BezierLine(
//                                    new Pose(100.200, 59.500),
//                                    new Pose(120.200, 59.500)
//                            )
//                    )
//                    .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(0))
//                    .build();
//
//            sht1 = follower.pathBuilder()
//                    .addPath(
//                            new BezierLine(
//                                    new Pose(120.200, 59.500),
//                                    new Pose(83.600, 82.500)
//                            )
//                    )
//                    .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(0))
//                    .build();
//
//            int2 = follower.pathBuilder()
//                    .addPath(
//                            new BezierLine(
//                                    new Pose(83.600, 82.500),
//                                    new Pose(117.200, 60.800)
//                            )
//                    )
//                    .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(20))
//                    .build();
//
//            int2d = follower.pathBuilder()
//                    .addPath(
//                            new BezierLine(
//                                    new Pose(117.200, 60.800),
//                                    new Pose(128.250, 78.900)
//                            )
//                    )
//                    .setLinearHeadingInterpolation(Math.toRadians(20), Math.toRadians(38))
//                    .build();
//
//            int2dD = follower.pathBuilder()
//                    .addPath(
//                            new BezierLine(
//                                    new Pose(128.250, 78.900),
//                                    new Pose(117.200, 56.800)
//                            )
//                    )
//                    .setLinearHeadingInterpolation(Math.toRadians(38), Math.toRadians(38))
//                    .build();
//
//            sht2 = follower.pathBuilder()
//                    .addPath(
//                            new BezierLine(
//                                    new Pose(117.200, 56.800),
//                                    new Pose(83.200, 82.600)
//                            )
//                    )
//                    .setLinearHeadingInterpolation(Math.toRadians(38), Math.toRadians(0))
//                    .build();
//
//            int3 = follower.pathBuilder()
//                    .addPath(
//                            new BezierLine(
//                                    new Pose(83.200, 82.600),
//                                    new Pose(117.200, 56.800)
//                            )
//                    )
//                    .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(20))
//                    .build();
//
//            int3d = follower.pathBuilder()
//                    .addPath(
//                            new BezierLine(
//                                    new Pose(117.200, 56.800),
//                                    new Pose(128.250, 78.900)
//                            )
//                    )
//                    .setLinearHeadingInterpolation(Math.toRadians(20), Math.toRadians(38))
//                    .build();
//
//            int3dD = follower.pathBuilder()
//                    .addPath(
//                            new BezierLine(
//                                    new Pose(128.250, 78.900),
//                                    new Pose(117.250, 56.800)
//                            )
//                    )
//                    .setLinearHeadingInterpolation(Math.toRadians(38), Math.toRadians(38))
//                    .build();
//
//            sht3 = follower.pathBuilder()
//                    .addPath(
//                            new BezierLine(
//                                    new Pose(117.250, 56.800),
//                                    new Pose(82.800, 83.500)
//                            )
//                    )
//                    .setLinearHeadingInterpolation(Math.toRadians(38), Math.toRadians(0))
//                    .build();
//
//            int4 = follower.pathBuilder()
//                    .addPath(
//                            new BezierLine(
//                                    new Pose(82.800, 83.500),
//                                    new Pose(102.200, 83.500)
//                            )
//                    )
//                    .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(0))
//                    .build();
//
//            int4d = follower.pathBuilder()
//                    .addPath(
//                            new BezierLine(
//                                    new Pose(102.200, 83.500),
//                                    new Pose(122.000, 83.500)
//                            )
//                    )
//                    .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(0))
//                    .build();
//
//            sht4 = follower.pathBuilder()
//                    .addPath(
//                            new BezierLine(
//                                    new Pose(122.000, 83.500),
//                                    new Pose(102.500, 102.100)
//                            )
//                    )
//                    .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(0))
//                    .build();
//
//            park = follower.pathBuilder()
//                    .addPath(
//                            new BezierLine(
//                                    new Pose(102.500, 102.100),
//                                    new Pose(94.050, 111.300)
//                            )
//                    )
//                    .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(0))
//                    .build();
//        }
//    }
//}