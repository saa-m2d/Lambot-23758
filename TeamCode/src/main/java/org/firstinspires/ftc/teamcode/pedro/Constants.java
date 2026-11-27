package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.PedroTuning;
import org.firstinspires.ftc.teamcode.config.RobotMap;

/**
 * Configuración de PedroPathing 3.0 para Furby: chasis, localizador y algoritmo (Foresight).
 *
 * Chasis y Pinpoint salen de RobotMap (ya medidos con las pruebas). Foresight necesita los valores
 * del tuneo: corre el "Foresight Tuner" (ver Tuning.java), copia cada número que entrega en la
 * constante con el mismo nombre de abajo y pon FORESIGHT_TUNED = true. Mientras sea false, el
 * autónomo no usa Pedro y hace su versión sencilla (disparar y salir).
 */
public class Constants {
    public static final String PINPOINT_NAME = RobotMap.PINPOINT;

    /**
     * 2026-11-27: se cambió la X de las ruedas mecanum y Pedro se movía de lado al revés. Pedro no
     * tiene opción para invertir el lateral, así que se intercambian los motores de enfrente y de
     * atrás de cada lado: avanzar y girar quedan igual y el movimiento de lado se invierte.
     * Si se regresan las ruedas a la X original, poner false.
     */
    public static final boolean MECANUM_STRAFE_SWAPPED = true;

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        if (MECANUM_STRAFE_SWAPPED) {
            c.frontLeftName.set(RobotMap.BACK_LEFT);
            c.backLeftName.set(RobotMap.FRONT_LEFT);
            c.frontRightName.set(RobotMap.BACK_RIGHT);
            c.backRightName.set(RobotMap.FRONT_RIGHT);
            c.frontLeftDirection.set(RobotMap.BACK_LEFT_DIRECTION);
            c.backLeftDirection.set(RobotMap.FRONT_LEFT_DIRECTION);
            c.frontRightDirection.set(RobotMap.BACK_RIGHT_DIRECTION);
            c.backRightDirection.set(RobotMap.FRONT_RIGHT_DIRECTION);
        } else {
            c.frontLeftName.set(RobotMap.FRONT_LEFT);
            c.frontRightName.set(RobotMap.FRONT_RIGHT);
            c.backLeftName.set(RobotMap.BACK_LEFT);
            c.backRightName.set(RobotMap.BACK_RIGHT);
            c.frontLeftDirection.set(RobotMap.FRONT_LEFT_DIRECTION);
            c.frontRightDirection.set(RobotMap.FRONT_RIGHT_DIRECTION);
            c.backLeftDirection.set(RobotMap.BACK_LEFT_DIRECTION);
            c.backRightDirection.set(RobotMap.BACK_RIGHT_DIRECTION);
        }
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set(PINPOINT_NAME);
        c.xPodDirection.set(RobotMap.PINPOINT_X_POD_DIRECTION);
        c.yPodDirection.set(RobotMap.PINPOINT_Y_POD_DIRECTION);
        c.xPodOffset.set(RobotMap.PINPOINT_X_POD_OFFSET_MM);
        c.yPodOffset.set(RobotMap.PINPOINT_Y_POD_OFFSET_MM);
        c.offsetUnits.set(DistanceUnit.MM);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
    });

    // ---------- Resultados del Foresight Tuner ----------
    // Tuneado 2026-11-27, 2.ª corrida con batería buena (AutoTune "3. Foresight", ruedas de MECANUM_STRAFE_SWAPPED).
    // HEADING_KP se queda el de la 1.ª corrida (79.7): la 2.ª dio 1088, que implica una constante de tiempo
    // del giro mucho más larga que los 1.2 s que dura la prueba (ajuste malo). La salida va directo a potencia de giro.
    public static boolean FORESIGHT_TUNED = true;

    public static double FORWARD_TRANSLATIONAL_PRIMARY_KP = 0.35784465445653457;
    public static double FORWARD_TRANSLATIONAL_SECONDARY_KP = 0.13221403803642054;
    public static double STRAFE_TRANSLATIONAL_PRIMARY_KP = 0.5516441675013575;
    public static double STRAFE_TRANSLATIONAL_SECONDARY_KP = 0.20381777968812173;
    public static double COAST_KV = 0.012841156834314433;
    public static double BRAKE_KV = 0.010914983309167268;
    public static double HEADING_KP = 79.69578899743901;
    public static double HEADING_BRAKING_LINEAR = 0.05639907896785184;
    public static double HEADING_BRAKING_QUADRATIC = 0.04759100252817727;
    public static double FORWARD_BRAKING_LINEAR = 0.04506173911115489;
    public static double FORWARD_BRAKING_QUADRATIC = 0.002147275814308496;
    public static double STRAFE_BRAKING_LINEAR = 0.023422729330769942;
    public static double STRAFE_BRAKING_QUADRATIC = 0.0022772789680911326;
    public static double MAX_FORWARD_VELOCITY = 68.88786404284488;
    public static double MAX_STRAFE_VELOCITY = 60.56359608953271;
    public static double NATURAL_FORWARD_DECELERATION = 47.24466122716914;
    public static double NATURAL_STRAFE_DECELERATION = 75.28582826081988;

    /** Igual a lo que genera el Foresight Tuner, con los valores de arriba. */
    public static ForesightConfig foresightConfig() {
        return new ForesightConfig(c -> {
            Controller primaryForward = Controller.proportional(FORWARD_TRANSLATIONAL_PRIMARY_KP);
            Controller secondaryForward = Controller.proportional(FORWARD_TRANSLATIONAL_SECONDARY_KP);
            Controller primaryLateral = Controller.proportional(STRAFE_TRANSLATIONAL_PRIMARY_KP);
            Controller secondaryLateral = Controller.proportional(STRAFE_TRANSLATIONAL_SECONDARY_KP);

            c.forwardTranslational.set(Controller.piecewise(secondaryForward).put(2.5, primaryForward));
            c.strafeTranslational.set(Controller.piecewise(secondaryLateral).put(2.5, primaryLateral));

            c.coast.set(Controller.proportionalFeedforward(COAST_KV));
            c.brake.set(Controller.proportionalFeedforward(BRAKE_KV));

            c.headingFeedback.set(Controller.proportional(PedroTuning.HEADING_KP));   // HEADING_KP del tuner hacía temblar
            c.headingBrakeCoefficients.set(Vector2D.cartesian(HEADING_BRAKING_LINEAR, HEADING_BRAKING_QUADRATIC));

            c.linearBrakeCoefficients.set(Matrix.diag(FORWARD_BRAKING_LINEAR, STRAFE_BRAKING_LINEAR));
            c.quadraticBrakeCoefficients.set(Matrix.diag(FORWARD_BRAKING_QUADRATIC, STRAFE_BRAKING_QUADRATIC));

            c.maxAchievableForwardVelocity.set(MAX_FORWARD_VELOCITY);
            c.maxAchievableStrafeVelocity.set(MAX_STRAFE_VELOCITY);
            c.naturalForwardDeceleration.set(NATURAL_FORWARD_DECELERATION);
            c.naturalStrafeDeceleration.set(NATURAL_STRAFE_DECELERATION);

            c.maxPathSpeed.set(PedroTuning.MAX_PATH_SPEED);   // ajustable en Panels
        });
    }

    public static Localizer createLocalizer(HardwareMap hardwareMap) {
        return new PinpointLocalizer(hardwareMap, localizerConfig);
    }

    public static Drivetrain createDrivetrain(HardwareMap hardwareMap) {
        return new Mecanum(hardwareMap, drivetrainConfig);
    }

    /** El Follower de Pedro, o null si Foresight todavía no está tuneado. */
    public static Follower createFollower(HardwareMap hardwareMap, Localizer localizer) {
        if (!FORESIGHT_TUNED) return null;
        return new Follower(localizer, createDrivetrain(hardwareMap), new Foresight(foresightConfig()));
    }
}
