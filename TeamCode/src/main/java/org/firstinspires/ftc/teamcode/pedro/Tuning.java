package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

/**
 * AutoTune procedures (web page at http://192.168.43.1:10158 while the Robot Controller runs).
 * <p>
 * Order: 1) Tests > Odometry Test (checks drive vs odometry and the heading direction; the pods
 * themselves were already verified by hand), 2) Foresight Tuner (paste its code into
 * {@link Constants}), 3) Tests > Line, Curve, Hold. Pinpoint / Mecanum Tuner: only if a test
 * points at them (see the notes in {@link Constants}). The procedures in the procedures package are copied from the Pedro-Pathing Quickstart.
 */
public final class Tuning {

    private Tuning() {}

    @Tuner(name = "Mecanum Tuner")
    public static Procedure mecanum() {
        return new MecanumTuner();
    }

    @Tuner(name = "Pinpoint Tuner")
    public static Procedure pinpoint() {
        return new PinpointTuner(Constants::drivetrain);
    }

    @Tuner(name = "Foresight Tuner")
    public static Procedure foresight() {
        return new ForesightTuner(Constants::localizer, Constants::drivetrain);
    }

    /** Line / Curve / Hold tests need Foresight, so they only work once it is tuned. */
    @Tuner(name = "Tests")
    public static Procedure tests() {
        return new Tests(Constants::drivetrain, Constants::localizer,
                Constants.FORESIGHT_TUNED ? Constants::foresight : null);
    }
}
