package org.firstinspires.ftc.teamcode.config;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Ajustes de Pedro que se cambian en vivo desde Panels (http://192.168.43.1:8001). Se leen al
 * presionar INIT del autónomo: cambia el valor en Panels, luego STOP e INIT otra vez.
 */
@Configurable
public class PedroTuning {
    /**
     * Potencia de giro por radián de error de heading. El tuner dio 79.7 y 1088; con 79.7 el robot
     * temblaba (satura con menos de 1° de error). Si tiembla o zigzaguea: bájalo. Si tarda mucho en
     * llegar a su ángulo: súbelo.
     */
    public static double HEADING_KP = 2.0;

    /**
     * Velocidad máxima en las trayectorias (pulgadas/s). El robot llega a ~69 in/s; a toda velocidad
     * chocaba con la estructura del centro al ir a la flower. Más bajo = más lento y más preciso.
     */
    public static double MAX_PATH_SPEED = 30;
}
