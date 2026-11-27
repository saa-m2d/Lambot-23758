package org.firstinspires.ftc.teamcode.config;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Autónomos FUERTE y DÉBIL (2026-11-27). Se ajustan en vivo desde Panels.
 *
 * Posiciones: {x, y, heading} en pulgadas y grados, MEDIDAS DESDE LA POSICIÓN DE INICIO del robot
 * (ahí es 0, 0, 0): x = hacia donde ve la flower al empezar, y = a la izquierda del robot al
 * empezar, heading antihorario +. Se miden con "Test 3: Pinpoint": robot en su posición de inicio,
 * PLAY, y llevarlo a mano a cada punto (Test 3 muestra X, Y en pulgadas y el heading).
 * Una posición en {0, 0, 0} = SIN CONFIGURAR: ese traslado se salta.
 */
@Configurable
public class AutoPlanConstants {

    // ---------- AUTO FUERTE (empieza viendo el tag) ----------
    // 1. SHOOT: disparar precargadas → 2. PICKUP: frente a la flower, prende intake y baja la flower
    // → 3. PICKUP_END: entra a la flower y come PICKUP_EAT_S → 4. SHOOT2: disparar → 5. PARK.
    // SHOOT2 en {0,0,0} = regresa a SHOOT para el segundo tiro.
    public static double[] RED_STRONG_SHOOT        = {0, 0, 0};
    public static double[] RED_STRONG_PICKUP       = {0, 0, 0};
    public static double[] RED_STRONG_PICKUP_END   = {0, 0, 0};
    public static double[] RED_STRONG_SHOOT2       = {0, 0, 0};
    public static double[] RED_STRONG_FLOWER_VIA   = {0, 0, 0};
    public static double[] RED_STRONG_PARK_VIA     = {0, 0, 0};
    public static double[] RED_STRONG_PARK         = {0, 0, 0};
    // Azul 2026-11-27: ruta del visualizador de Pedro (Downloads/path.pp.json, cancha 144x144, inicio
    // (86, 132)) pasada al marco del inicio: el robot empieza viendo hacia x- de la cancha, así que
    // aquí = (86 - x, 132 - y). Coincide con lo medido en Test 3 para disparo y estacionamiento. Pulgadas.
    public static double[] BLUE_STRONG_SHOOT     = {-9.6, 6.2, -10};   // heading -10: log 04:21, con 0° el CELL quedaba a 72.9° y la torreta solo llega a 78°
    public static double[] BLUE_STRONG_PICKUP    = {-17.36, 25.83, 179.6};   // Test 3: -44.1 cm, 65.6 cm
    public static double[] BLUE_STRONG_PICKUP_END= {-39.80, 25.31, 178.6};   // Test 3: -101.1 cm, 64.3 cm
    public static double[] BLUE_STRONG_SHOOT2    = {-14.3, 2.0, 180};   // log 04:16: con (-12.7, 7.8) quedó en (-11.1, 7.0); 6 in más lejos del CELL (pedido)
    public static double[] BLUE_STRONG_PARK      = {-46, 92, 90};   // visualizador: (132, 40)

    // Puntos de paso para no chocar con la estructura del centro (2026-11-27):
    // FLOWER_VIA: desde el disparo se va a la IZQUIERDA (sin girar) hasta la altura de la flower; ahí
    //   gira 180° y avanza a PICKUP. = {x del disparo, y de PICKUP, heading del disparo}.
    // PARK_VIA: desde el 2.º disparo se va a la IZQUIERDA (sin girar) hasta la línea del
    //   estacionamiento y luego avanza a PARK. = {x de PARK, y del 2.º disparo, heading del 2.º disparo}.
    // {0,0,0} = sin punto de paso (va directo).
    public static double[] BLUE_STRONG_FLOWER_VIA  = {0, 0, 0};
    /**
     * Curva del disparo a frente a la flower: punto de control {x, y} (desde el inicio, pulgadas).
     * La curva NO pasa por él, se dobla hacia él. Está hacia atrás y a la derecha de la línea recta
     * (lado contrario a la estructura del centro). {0, 0} = línea recta.
     */
    public static double[] BLUE_STRONG_FLOWER_CURVE = {-18, 9};   // log 04:10: con {-25, 11} llegaba avanzando en X+ y se pasaba 1.5 in (rozaba); así llega de lado en Y+
    public static double[] RED_STRONG_FLOWER_CURVE  = {0, 0};
    public static double[] BLUE_STRONG_PARK_VIA    = {-36, 12, 90};   // log 03:49: chocó en (-18, 27) y (-16, 36) yendo directo

    /** Segundos que se queda en la flower comiendo. */
    public static double PICKUP_EAT_S = 3;
    /**
     * Antes de ir frente a la flower, primero gira en el lugar del disparo y luego avanza (girando
     * mientras avanzaba chocaba con la estructura del centro).
     */
    public static boolean TURN_BEFORE_FLOWER = false;   // la ruta del visualizador gira mientras avanza
    /**
     * Al disparar: si el CELL queda más allá del límite de la torreta (solo gira 20° a la derecha de
     * home), en vez de dar la vuelta completa la torreta se queda en el límite y el chasis gira lo que
     * falte. No dispara hasta que lo que falta sea menor que esto (grados).
     */
    public static double SHORTFALL_TOL_DEG = 3;
    /** Potencia mínima del chasis al girar para ayudar a la torreta (con 0.12 no se movía: log 04:00). */
    public static double ASSIST_MIN_TURN = 0.35;   // con 0.22 tampoco giró (log 04:21)

    /** Tiempo máximo para ese giro en el lugar. */
    public static double TURN_TIMEOUT_S = 2.5;

    /** Sube la flower al terminar de comer (antes de ir a disparar). */
    public static boolean FLOWER_UP_AFTER_EAT = true;

    // ---------- AUTO DÉBIL (empieza sin ver el tag) ----------
    // Avanzar para salir de la zona → esperar a ver tags con la torreta en home → si ve, disparar
    // y estacionarse; si no ve, no hace nada más.
    /** Cuánto avanza para salir de la zona (pulgadas, hacia la flower). */
    public static double WEAK_LEAVE_IN = 24;
    public static double[] RED_WEAK_PARK  = {0, 0, 0};
    public static double[] BLUE_WEAK_PARK = {0, 0, 0};

    // ---------- Manejo hacia una posición (con el Pinpoint) ----------
    /** Potencia por pulgada de error. */
    public static double DRIVE_KP = 0.06;
    /** Potencia por grado de error de giro. */
    public static double TURN_KP = 0.015;
    /** Potencia máxima al trasladarse y al girar. */
    public static double DRIVE_MAX = 0.5;
    public static double TURN_MAX = 0.4;
    /** Potencia mínima mientras falte (vence la fricción). */
    public static double DRIVE_MIN = 0.12;
    /** Ya llegó: a menos de esto... */
    public static double POS_TOL_IN = 1.5;
    /** ...y con el giro a menos de esto. */
    public static double HEADING_TOL_DEG = 4;
    /** Tiempo máximo por traslado; si no llega, sigue con el siguiente paso. */
    public static double DRIVE_TIMEOUT_S = 4;

    // ---------- Sin Pinpoint (respaldo) ----------
    /** Si el Pinpoint no está listo, "salir de la zona" = avanzar a esta potencia este tiempo. */
    public static double TIMED_LEAVE_POWER = 0.4;
    public static double TIMED_LEAVE_S = 1.2;
}
