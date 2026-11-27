package org.firstinspires.ftc.teamcode.config;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Manejo del chasis. Todo se puede cambiar en vivo desde Panels (http://192.168.43.1:8001).
 * Lo que sirva, cópialo aquí: lo que se cambia en Panels se pierde al reiniciar el robot.
 */
@Configurable
public class DriveConstants {
    /** Debajo de esto, el stick cuenta como suelto. */
    public static double STICK_DEADBAND = 0.05;
    /** Curva del stick: 1 = lineal; más alto = más control a baja velocidad. */
    public static double STICK_EXPONENT = 1.0;   // antes 1.5 (2026-11-23: todo al máximo; lineal, medio stick = 50 %)
    /** Velocidad máxima de giro (fracción de la potencia). */
    public static double TURN_SCALE = 1.0;   // antes 0.85 (2026-11-23: giro al 100 %)
    /** Velocidad con el modo lento (gatillo izquierdo del piloto). */
    public static double SLOW_MODE_SCALE = 0.35;
    /**
     * Compensa que el mecanum se mueve menos de lado que hacia adelante. NEGATIVO = invierte el
     * movimiento de lado: 2026-11-27, se cambió la X de las ruedas mecanum y el chasis iba a la
     * derecha al pedir izquierda. (Solo TeleOp y pruebas; Pedro tiene su propio chasis.)
     */
    public static double STRAFE_CORRECTION = -1.1;
    /*
     * Cómo se coloca el robot al empezar (autónomo y TeleOp), IGUAL en las dos alianzas:
     *   - las CELLS son el "frente" de la cancha; el robot empieza girado 90° a la derecha de ellas;
     *   - el FRENTE del robot (la flower) mira LEJOS del piloto (hacia donde él ve "adelante");
     *   - la torreta en home (90° desde el frente: apunta al costado izquierdo del robot) mira a
     *     las CELLS (a la izquierda del piloto).
     */
    /** Frente del robot respecto al "adelante" del piloto (0 = lejos del piloto, 180 = hacia él). */
    public static double START_ROTATION_RED_DEG = 0;
    public static double START_ROTATION_BLUE_DEG = 0;
    /**
     * Ángulo de la torreta al empezar, desde el frente del robot. 90 = en home. Debe estar a menos
     * de ~60° de lo real, o el ángulo de la torreta sale mal.
     */
    public static double START_TURRET_DEG = 90;

    /** Rotación de inicio de la alianza (grados). */
    public static double startRotationDeg(org.firstinspires.ftc.teamcode.util.Alliance alliance) {
        return alliance == org.firstinspires.ftc.teamcode.util.Alliance.RED ? START_ROTATION_RED_DEG : START_ROTATION_BLUE_DEG;
    }
    /** true = el chasis frena al soltar los sticks; false = rueda libre. */
    public static boolean BRAKE_WHEN_STOPPED = true;
}
