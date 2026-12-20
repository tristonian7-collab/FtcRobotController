package org.firstinspires.ftc.teamcode.testprog;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/**
 * Live-tunable shooter values for {@link PIDFTest}. They show up in the Panels "Configurables"
 * widget (http://192.168.43.1:8001) and can be edited while the OpMode runs. Only PIDFTest reads
 * them; no other OpMode is affected.
 * <p>
 * Fields must stay {@code public static} and NOT final for Panels to edit them.
 * <p>
 * The P/I/D/F fields are filled from each motor's current coefficients the first time PIDFTest
 * runs after the app starts (i.e. {@link RobotHardware#POLLEN_SHOOTER_PIDF} /
 * {@link RobotHardware#NECTAR_SHOOTER_PIDF} if set, else the firmware defaults), so nothing
 * changes until you edit them. Refresh the browser page to see those values. Edits are lost when
 * the app restarts: copy final values into {@code RobotHardware.POLLEN_SHOOTER_PIDF} /
 * {@code NECTAR_SHOOTER_PIDF} as {@code new PIDFCoefficients(P, I, D, F)}.
 * <p>
 * Tuning order (per shooter): P = I = D = 0, tune F until Actual sits on Target unloaded; keep
 * I = D = 0; then P ~= 0.1 x F and raise/lower it while firing bursts.
 */
@Configurable
public class PIDFTuning {

    // --- Nectar shooter ---
    /** true = spin the nectar shooter at NECTAR_TARGET_RPM; false = stopped. */
    public static boolean RUN_NECTAR = false;
    public static double NECTAR_TARGET_RPM = RobotHardware.DEFAULT_NECTAR_SHOOTER_RPM;
    public static double NECTAR_P = 0.0;
    public static double NECTAR_I = 0.0;
    public static double NECTAR_D = 0.0;
    public static double NECTAR_F = 0.0;

    // --- Pollen shooter ---
    /** true = spin the pollen shooter at POLLEN_TARGET_RPM; false = stopped. */
    public static boolean RUN_POLLEN = false;
    public static double POLLEN_TARGET_RPM = RobotHardware.DEFAULT_POLLEN_SHOOTER_RPM;
    public static double POLLEN_P = 0.0;
    public static double POLLEN_I = 0.0;
    public static double POLLEN_D = 0.0;
    public static double POLLEN_F = 0.0;
}
