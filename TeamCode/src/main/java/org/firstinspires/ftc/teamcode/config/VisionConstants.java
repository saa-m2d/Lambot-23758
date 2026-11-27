package org.firstinspires.ftc.teamcode.config;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Limelight 3A montada en la torreta y apuntado.
 *
 * Cómo se apunta: los tags de BIOBUZZ están en las CELLS, que se voltean, así que no tienen una
 * posición fija en el campo (el SDK 12.0 tampoco les da una). Por eso el robot no se ubica con
 * los tags para apuntar: cuando la cámara ve los tags de la CELL de arriba, calcula dónde está esa
 * CELL respecto al robot y la guarda en las coordenadas del Pinpoint. Si después deja de verla,
 * sigue apuntando con el Pinpoint.
 *
 * MegaTag 2 (corregir la posición del robot con los tags) está disponible pero apagado: solo es
 * confiable si el mapa de la Limelight coincide con la posición real de las CELLS.
 */
@Configurable
public class VisionConstants {
    public static int PIPELINE = 0;
    public static int POLL_RATE_HZ = 100;
    /** Un resultado más viejo que esto se ignora. */
    public static double STALE_MS = 100;

    // ---------- Montaje de la cámara (respecto al eje de la torreta) ----------
    /**
     * Inclinación de la lente sobre la horizontal, en grados. Medido con Test 4 (2026-11-19): 36°
     * (la cara de la cámara está a 54° del piso; la lente apunta perpendicular a ella).
     */
    public static double CAMERA_PITCH_DEG = 36;
    /** Distancia de la lente detrás del eje de la torreta, en pulgadas (9.5 cm). */
    public static double CAMERA_BEHIND_AXIS_IN = 3.74;

    // ---------- Montaje de la torreta (respecto al centro del robot) ----------
    /** Eje de la torreta delante del centro del robot, en pulgadas (negativo = atrás). MEDIR. */
    public static double TURRET_AXIS_FORWARD_IN = 0;
    /** Eje de la torreta a la izquierda del centro del robot, en pulgadas (negativo = derecha). MEDIR. */
    public static double TURRET_AXIS_LEFT_IN = 0;

    // ---------- Apuntado fusionado (decidido 2026-11-21) ----------
    /**
     * true: la torreta SIEMPRE apunta a la posición de la CELL guardada con el Pinpoint; la cámara
     * no mueve la torreta, solo corrige esa posición en cada foto (sin brincos al perder o ver el
     * tag). Si el Pinpoint no está listo o se congela, apunta directo con la cámara.
     * false: lógica anterior (la cámara manda cuando ve el tag; la memoria solo sin tag).
     */
    public static boolean FUSED_AIM = true;
    /**
     * Más lejos que esto (pulgadas del eje de la torreta a la CELL), la cámara no corrige la
     * memoria: se apunta solo con el Pinpoint (2026-11-26: a partir de ~64 in la Limelight se
     * pierde mucho). Si todavía no hay memoria de esa CELL, la primera foto sí se usa.
     */
    public static double CAMERA_MAX_TRUST_IN = 64;
    /**
     * Promedio de tags no confiable (2026-11-26): la posición de una CELL es el promedio de sus
     * tags, así que si en una foto se ven MENOS tags de los que normalmente se ven de esa CELL, el
     * promedio brinca. Con true, esas fotos no corrigen la memoria: se apunta con el Pinpoint y los
     * ajustes de lado y profundidad hasta que vuelvan a verse todos.
     */
    public static boolean REQUIRE_ALL_TAGS = true;
    /** Si en este tiempo no se vuelven a ver todos los tags de la CELL, se acepta el número actual. */
    public static double ALL_TAGS_FORGET_S = 3.0;
    /** Cuánto corrige cada foto el ÁNGULO hacia la CELL (preciso): 1 = todo, 0 = nada. */
    public static double BEARING_BLEND = 0.6;
    /** Cuánto corrige cada foto la DISTANCIA a la CELL (más ruidosa). */
    public static double RANGE_BLEND = 0.25;
    /** Una foto cuya DISTANCIA difiere más que esto de lo guardado se considera sospechosa... */
    public static double OUTLIER_IN = 12;
    /** ...y solo se acepta si se repite (coincidiendo entre sí) en este número de fotos seguidas. */
    public static int OUTLIER_CONFIRM_FRAMES = 3;
    /**
     * Fotos con el chasis o la torreta girando corrigen menos: a esta velocidad de giro (suma de
     * los dos, °/s) cada foto corrige la mitad; más rápido, aún menos. Nunca se tiran.
     */
    public static double MOTION_SOFT_DEG_S = 200;

    // ---------- Seguimiento del objetivo (lógica anterior, FUSED_AIM = false) ----------
    /** Cada vista nueva de la CELL se mezcla con lo guardado: 1 = solo la nueva, 0 = ignorarla. */
    public static double TARGET_BLEND = 0.7;   // alto = la cámara manda; el Pinpoint solo rellena
    /** Si una vista nueva difiere más que esto de lo guardado, se toma la nueva completa. */
    public static double TARGET_RESET_IN = 18;
    /** No se toman vistas si el chasis gira más rápido que esto (la imagen sale movida). */
    public static double MAX_TURN_RATE_FOR_TARGET_DEG_S = 200;
    /** No se toman vistas si la torreta gira más rápido que esto. */
    public static double MAX_TURRET_RATE_FOR_TARGET_DEG_S = 150;
    /** Si no se ve la CELL en este tiempo, se avisa al piloto que se apunta solo con odometría. */
    public static double TARGET_OLD_S = 4;
    /** Tiempo que debe verse otra CELL antes de cambiar de objetivo (evita saltar entre las dos). */
    public static double CELL_SWITCH_S = 0.3;
    /** Si la CELL actual no se ha visto en este tiempo y se ve la otra, se cambia de inmediato. */
    public static double CELL_LOST_S = 0.3;

    /** Ajuste del punto de apuntado a la izquierda de los tags (pulgadas, visto desde el robot). */
    public static double AIM_LATERAL_OFFSET_IN = 0;
    /**
     * Apuntar DENTRO de la CELL (2026-11-25): se apunta a un punto este tanto detrás de la cara de
     * los tags, hacia adentro de la CELL. De frente no cambia nada; desde un lado, la torreta se
     * corre hacia el centro (robot a la izquierda → apunta más a la derecha, y al revés), para no
     * pegar en el marco. 0 = apagado. Ajustar en Panels con Test 6.
     */
    public static double AIM_DEPTH_IN = 10;   // probado en el robot 2026-11-25
    /**
     * Signo del giro de los tags que da la Limelight. Verificar con "Vista de la CELL" en Test 6:
     * con el robot a la DERECHA de la CELL (viéndola) debe salir positivo; si sale negativo, -1.
     */
    public static double FACE_YAW_SIGN = -1;  // verificado en el robot 2026-11-25
    /**
     * Además de AIM_DEPTH_IN, la torreta apunta este tanto MÁS hacia el lado CONTRARIO de donde
     * está el robot (robot a la izquierda de la CELL → apunta a su lado derecho, y al revés), para
     * no ir al centro. 2026-11-25. 0 = apagado.
     */
    public static double AIM_SIDE_DEG = 5;
    /**
     * El ajuste de AIM_SIDE_DEG crece de 0 (de frente) a completo a partir de este ángulo de vista
     * (grados): así de frente no brinca de un lado al otro.
     */
    public static double AIM_SIDE_FULL_VIEW_DEG = 15;
    /** Cuánto corrige cada foto la dirección hacia donde mira la CELL (0 a 1). */
    public static double FACE_BLEND = 0.3;

    /** Se suma a la distancia medida antes de buscar las RPM en la tabla (pulgadas). */
    public static double AIM_DISTANCE_OFFSET_IN = 0;

    // ---------- MegaTag 2 (apagado por defecto) ----------
    public static boolean USE_MEGATAG = false;
    /** Fracción de la corrección de MegaTag 2 que se aplica en cada lectura buena. */
    public static double MEGATAG_BLEND = 0.2;
    /** Correcciones más grandes que esto se ignoran (probablemente una CELL volteada). */
    public static double MEGATAG_MAX_JUMP_IN = 12;
    /** Mitad del campo en pulgadas: posiciones fuera de esto se ignoran. */
    public static double FIELD_HALF_IN = 72;
}
