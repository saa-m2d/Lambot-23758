package org.firstinspires.ftc.teamcode.commands;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.ShooterConstants;

/**
 * Regla del tope (la misma en TeleOp, autónomo y Test 6):
 *   - ABRE solo si se pide disparar y el shooter ya llegó a sus RPM (y lo demás está listo).
 *   - Ya abierto, NO se cierra durante FEED_BURST_S, pase lo que pase con las RPM o el gatillo:
 *     las 4 pelotas salen sin que el tope les corte la trayectoria.
 *   - Después de FEED_BURST_S, se cierra en cuanto se suelta el disparo.
 */
public class FeedLatch {
    private boolean open;
    private final ElapsedTime sinceOpen = new ElapsedTime();

    /**
     * @param fire        se está pidiendo disparar
     * @param readyToOpen el shooter está en sus RPM (y, en automático, la torreta apunta)
     * @return true = tope abierto
     */
    public boolean update(boolean fire, boolean readyToOpen) {
        if (!open) {
            if (fire && readyToOpen) {
                open = true;
                sinceOpen.reset();
            }
        } else if (!fire && sinceOpen.seconds() >= ShooterConstants.FEED_BURST_S) {
            open = false;
        }
        return open;
    }

    public boolean isOpen() {
        return open;
    }

    /** Cierra ya (al terminar el OpMode). */
    public void reset() {
        open = false;
    }
}
