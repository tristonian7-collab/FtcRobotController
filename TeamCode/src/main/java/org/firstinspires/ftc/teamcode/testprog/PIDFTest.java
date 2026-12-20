package org.firstinspires.ftc.teamcode.testprog;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.MecanumStraferChassis;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.hardware.RobotVision;
import org.firstinspires.ftc.teamcode.hardware.ShotSpots;
import org.firstinspires.ftc.teamcode.telemetry.CommandView;
import org.firstinspires.ftc.teamcode.telemetry.LaptopDashboard;
import org.firstinspires.ftc.teamcode.telemetry.RobotTelemetry;

import java.util.Locale;

/**
 * Shooter PIDF tuning TeleOp: a copy of {@link MecanumStraferChassis} (same drive, Square
 * positioning, intake, gate, feeder, ramp and flower controls) except the SHOOTERS are driven
 * live from the laptop via {@link PIDFTuning}:
 * <ul>
 *   <li>RUN_NECTAR / RUN_POLLEN switch each shooter on/off; *_TARGET_RPM set its speed.</li>
 *   <li>*_P / *_I / *_D / *_F are pushed to the motor's velocity PIDF whenever they change.</li>
 *   <li>Flower open switches the nectar target to
 *       {@link RobotHardware#DEFAULT_FLOWER_OPEN_NECTAR_SHOOTER_RPM} (pollen unchanged), as in the
 *       driver TeleOp.</li>
 * </ul>
 * Laptop: join the Control Hub Wi-Fi, open http://192.168.43.1:8001, add the Configurables
 * widget (edit values) and the Graph widget (NectarTarget/NectarActual, PollenTarget/PollenActual
 * are streamed by {@link LaptopDashboard}). Requires {@link LaptopDashboard#ENABLED} = true.
 * <p>
 * The D-pad Up/Down flower-open nectar setting from the driver TeleOp is not used here (targets come from
 * {@link PIDFTuning}). Gains changed here are NOT saved: copy the final values into
 * {@link RobotHardware#POLLEN_SHOOTER_PIDF} / {@link RobotHardware#NECTAR_SHOOTER_PIDF}, which
 * every other OpMode applies at init (and which seed this OpMode's starting gains).
 */
@TeleOp(name = "PIDFTest", group = "Test")
public class PIDFTest extends LinearOpMode {

    /** True once PIDFTuning's gains hold the motors' real values (once per app start). */
    private static boolean pidfSeeded = false;

    private final RobotHardware robot = new RobotHardware();
    private final RobotVision vision = new RobotVision();

    // Speed multiplier (1.0 = 100% full speed capacity)
    private double maxDrivePower = 1.0;
    // Turn-only multiplier for the right stick (auto turns at ~0.3)
    private double maxTurnPower = 0.8;

    // Last gains written to each motor (null = not written yet), so the hub is only written on change.
    private PIDFCoefficients lastNectarPidf = null;
    private PIDFCoefficients lastPollenPidf = null;

    @Override
    public void runOpMode() {
        robot.init(hardwareMap);
        vision.init(hardwareMap, /* enableLiveView = */ true);

        RobotTelemetry ui = new RobotTelemetry(telemetry, gamepad1, robot, vision);
        CommandView log = ui.commands();

        seedPidfFromMotors(log);

        robot.closeNectarGate();
        robot.releasePollenFeeder();
        robot.initRamp();

        if (!vision.isCameraAvailable()) {
            log.add("Vision init failed");
        }
        if (!LaptopDashboard.ENABLED) {
            log.add("LaptopDashboard.ENABLED is false: no live tuning");
        }

        // Alliance: Home (guide/PS) toggles RED <-> BLUE, INIT only. The status light shows it.
        boolean lastHome = false;

        while (!isStarted() && !isStopRequested()) {
            boolean home = gamepad1.guide;
            if (home && !lastHome) {
                vision.toggleAlliance();
                log.add("Alliance -> " + vision.getAlliance());
            }
            lastHome = home;
            robot.closeNectarGate();
            robot.releasePollenFeeder();
            robot.stowRamp();

            vision.update();
            ui.setHeader("PIDFTest INIT | Team: %s (Home to switch)%s", vision.getAlliance(),
                    tuningSummary());
            ui.update();
        }

        waitForStart();
        vision.start(); // locks the alliance; light switches to the RUN rules
        log.add("Alliance locked: " + vision.getAlliance());

        // Edge-detection state for command logging (log transitions only, not every loop).
        boolean lastIntakeOn = false;
        boolean lastNectarOpening = false;
        boolean lastPollenPressing = false;
        boolean lastCircle = false;
        boolean rampDeployed = false;
        boolean lastCross = false;
        boolean flowerOpen = false;
        boolean lastRunNectar = false;
        boolean lastRunPollen = false;

        // --- Square (hold): drive to the closest logged shooting spot (see ShotSpots) ---
        // Same values as MecanumStraferChassis.
        double alignDriveSign = -1.0;
        double alignTurnSign = 1.0;
        double alignStrafeSign = 1.0;
        double alignDriveKp = 0.012;
        double alignTurnKp = 0.015;
        double alignStrafeKp = 0.012;
        double alignMinPower = 0.08;
        double alignMaxPower = 0.35;
        double alignToleranceScale = 0.6;
        boolean lastPositioning = false;
        ShotSpots.Spot alignSpot = null; // picked once per Square hold

        int alignContinueMinTags = 3;
        double alignHoldSeconds = 0.25;
        RobotVision.SeenCode lastGoodTarget = null;
        long lastGoodNanos = 0;

        while (opModeIsActive()) {
            vision.update();

            // 1. Joystick inputs (invert left_stick_y: up reads negative)
            double forward = -gamepad1.left_stick_y * maxDrivePower;
            double strafe  =  gamepad1.left_stick_x * maxDrivePower;
            double turn    =  gamepad1.right_stick_x * maxTurnPower;

            // 1b. Square held: position on the full alliance group (overrides the sticks).
            boolean squareHeld = gamepad1.square;
            RobotVision.SeenCode target = null;
            if (squareHeld) {
                RobotVision.SeenCode seen = lastPositioning
                        ? vision.getAllianceGroup(alignContinueMinTags)
                        : vision.getFullAllianceGroup();
                long now = System.nanoTime();
                if (seen != null && seen.hasPose) {
                    lastGoodTarget = seen;
                    lastGoodNanos = now;
                    target = seen;
                } else if (lastPositioning && lastGoodTarget != null
                        && (now - lastGoodNanos) / 1e9 < alignHoldSeconds) {
                    target = lastGoodTarget; // brief dropout: coast on the last good target
                }
            } else {
                alignSpot = null; // next hold picks a fresh spot
                lastGoodTarget = null;
            }
            boolean positioning = target != null;
            if (positioning) {
                if (alignSpot == null) {
                    alignSpot = ShotSpots.closest(target);
                    log.add(String.format(Locale.US,
                            "Positioning -> %s (los %.1f brg %+.1f yaw %+.1f)",
                            alignSpot.tile, alignSpot.losCm, alignSpot.brgDeg, alignSpot.yawDeg));
                }
                double losError = target.lineOfSightCm - alignSpot.losCm; // + = too far
                double brgError = target.bearingDeg - alignSpot.brgDeg;
                double yawError = target.yawDeg - alignSpot.yawDeg;
                forward = alignDriveSign * pControl(losError, alignDriveKp,
                        alignMinPower, alignMaxPower, ShotSpots.LOS_TOLERANCE_CM * alignToleranceScale);
                turn = alignTurnSign * pControl(brgError, alignTurnKp,
                        alignMinPower, alignMaxPower, ShotSpots.BRG_TOLERANCE_DEG * alignToleranceScale);
                strafe = alignStrafeSign * pControl(yawError, alignStrafeKp,
                        alignMinPower, alignMaxPower, ShotSpots.YAW_TOLERANCE_DEG * alignToleranceScale);
            }
            if (positioning != lastPositioning) {
                log.add(positioning ? "Positioning ON"
                        : squareHeld ? "Positioning PAUSED (no full " + vision.getAlliance() + " group)"
                        : "Positioning OFF");
                lastPositioning = positioning;
            }
            vision.setPositioning(positioning);
            robot.driveMecanum(forward, strafe, turn);

            String status = vision.isInShootingPosition()
                    ? " | IN POSITION " + vision.getShootingSpot().tile
                    : positioning ? " | POSITIONING -> " + alignSpot.tile
                    : squareHeld ? " | NO FULL GROUP"
                    : "";
            ui.setHeader("PIDFTest RUNNING | Team: %s%s%s", vision.getAlliance(), status,
                    tuningSummary());

            // 2. Intake: R1 held
            boolean intakeOn = gamepad1.right_bumper;
            if (intakeOn) {
                robot.startIntake();
            } else {
                robot.stopIntake();
            }
            if (intakeOn != lastIntakeOn) {
                log.add(intakeOn ? "Intake ON" : "Intake OFF");
                lastIntakeOn = intakeOn;
            }

            // Triggers below this are treated as released.
            double triggerDeadband = 0.05;

            // 3. Nectar gate: R2 analog, CLOSED at rest -> OPEN at full press
            boolean nectarOpening = gamepad1.right_trigger > triggerDeadband;
            if (nectarOpening) {
                robot.setNectarGateOpenFraction(gamepad1.right_trigger);
            } else {
                robot.closeNectarGate();
            }
            if (nectarOpening != lastNectarOpening) {
                log.add(nectarOpening ? "Nectar gate OPENING" : "Nectar gate CLOSED");
                lastNectarOpening = nectarOpening;
            }

            // 4. Pollen feeder: L2 analog, RESTING at rest -> PRESSED at full press
            boolean pollenPressing = gamepad1.left_trigger > triggerDeadband;
            if (pollenPressing) {
                robot.setPollenFeederPressFraction(gamepad1.left_trigger);
            } else {
                robot.releasePollenFeeder();
            }
            if (pollenPressing != lastPollenPressing) {
                log.add(pollenPressing ? "Pollen feeder PRESSING" : "Pollen feeder RELEASED");
                lastPollenPressing = pollenPressing;
            }

            // 5. Ramp: Circle toggles STOWED / DEPLOYED
            boolean circle = gamepad1.circle;
            if (circle && !lastCircle) {
                rampDeployed = !rampDeployed;
                log.add(rampDeployed ? "Ramp DEPLOYED" : "Ramp STOWED");
            }
            lastCircle = circle;
            if (rampDeployed) {
                robot.deployRamp();
            } else {
                robot.stowRamp();
            }

            // 6. Flower servo: X (cross) toggles 0 <-> 110 degrees
            boolean cross = gamepad1.cross;
            if (cross && !lastCross) {
                flowerOpen = !flowerOpen;
                log.add(flowerOpen ? "Flower servo 110 deg" : "Flower servo 0 deg");
            }
            lastCross = cross;
            if (flowerOpen) {
                robot.openFlower();
            } else {
                robot.closeFlower();
            }

            // 7. Shooters: gains + targets come live from PIDFTuning (Panels Configurables).
            applyPidfIfChanged(log);
            boolean runNectar = PIDFTuning.RUN_NECTAR;
            boolean runPollen = PIDFTuning.RUN_POLLEN;
            double nectarTarget = flowerOpen
                    ? RobotHardware.DEFAULT_FLOWER_OPEN_NECTAR_SHOOTER_RPM
                    : Math.max(0.0, PIDFTuning.NECTAR_TARGET_RPM);
            robot.setTargetNectarShooterRPM(runNectar ? nectarTarget : 0.0);
            robot.setTargetPollenShooterRPM(runPollen
                    ? Math.max(0.0, PIDFTuning.POLLEN_TARGET_RPM) : 0.0);
            if (runNectar != lastRunNectar) {
                log.add(runNectar ? "Nectar shooter ON (tuning)" : "Nectar shooter OFF (tuning)");
                lastRunNectar = runNectar;
            }
            if (runPollen != lastRunPollen) {
                log.add(runPollen ? "Pollen shooter ON (tuning)" : "Pollen shooter OFF (tuning)");
                lastRunPollen = runPollen;
            }

            ui.update();
        }

        robot.stopNectarShooter();
        robot.stopPollenShooter();
        vision.close();
    }

    /**
     * First run after app start: copy each motor's current velocity PIDF into PIDFTuning so the
     * dashboard starts from the real values and nothing changes until someone edits them.
     */
    private void seedPidfFromMotors(CommandView log) {
        if (pidfSeeded) {
            return;
        }
        PIDFCoefficients nectar = readPidf(robot.nectarShooter);
        if (nectar != null) {
            PIDFTuning.NECTAR_P = nectar.p;
            PIDFTuning.NECTAR_I = nectar.i;
            PIDFTuning.NECTAR_D = nectar.d;
            PIDFTuning.NECTAR_F = nectar.f;
        }
        PIDFCoefficients pollen = readPidf(robot.pollenShooter);
        if (pollen != null) {
            PIDFTuning.POLLEN_P = pollen.p;
            PIDFTuning.POLLEN_I = pollen.i;
            PIDFTuning.POLLEN_D = pollen.d;
            PIDFTuning.POLLEN_F = pollen.f;
        }
        pidfSeeded = true;
        log.add("PIDF loaded from motors (refresh Panels page)");
    }

    /** Writes the PIDFTuning gains to each shooter, only when they differ from the last write. */
    private void applyPidfIfChanged(CommandView log) {
        PIDFCoefficients nectar = new PIDFCoefficients(PIDFTuning.NECTAR_P, PIDFTuning.NECTAR_I,
                PIDFTuning.NECTAR_D, PIDFTuning.NECTAR_F);
        if (!samePidf(nectar, lastNectarPidf) && writePidf(robot.nectarShooter, nectar)) {
            if (lastNectarPidf != null) {
                log.add(String.format(Locale.US, "Nectar PIDF %.3f %.3f %.3f %.3f",
                        nectar.p, nectar.i, nectar.d, nectar.f));
            }
            lastNectarPidf = nectar;
        }
        PIDFCoefficients pollen = new PIDFCoefficients(PIDFTuning.POLLEN_P, PIDFTuning.POLLEN_I,
                PIDFTuning.POLLEN_D, PIDFTuning.POLLEN_F);
        if (!samePidf(pollen, lastPollenPidf) && writePidf(robot.pollenShooter, pollen)) {
            if (lastPollenPidf != null) {
                log.add(String.format(Locale.US, "Pollen PIDF %.3f %.3f %.3f %.3f",
                        pollen.p, pollen.i, pollen.d, pollen.f));
            }
            lastPollenPidf = pollen;
        }
    }

    private static PIDFCoefficients readPidf(DcMotor motor) {
        if (motor instanceof DcMotorEx) {
            return ((DcMotorEx) motor).getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        return null;
    }

    private static boolean writePidf(DcMotor motor, PIDFCoefficients pidf) {
        if (motor instanceof DcMotorEx) {
            ((DcMotorEx) motor).setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
            return true;
        }
        return false;
    }

    private static boolean samePidf(PIDFCoefficients a, PIDFCoefficients b) {
        return b != null && a.p == b.p && a.i == b.i && a.d == b.d && a.f == b.f;
    }

    /** Header text: which shooters the laptop has switched on. */
    private static String tuningSummary() {
        return String.format(Locale.US, " | Tune N:%s P:%s",
                PIDFTuning.RUN_NECTAR ? String.format(Locale.US, "%.1f", PIDFTuning.NECTAR_TARGET_RPM) : "off",
                PIDFTuning.RUN_POLLEN ? String.format(Locale.US, "%.1f", PIDFTuning.POLLEN_TARGET_RPM) : "off");
    }

    /** Proportional output clipped to [min, max] power; 0 once |error| is within tolerance. */
    private static double pControl(double error, double kp, double minPower, double maxPower,
                                   double tolerance) {
        if (Math.abs(error) <= tolerance) {
            return 0.0;
        }
        double power = Math.max(minPower, Math.min(maxPower, Math.abs(error) * kp));
        return Math.signum(error) * power;
    }
}
