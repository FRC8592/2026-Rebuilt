package frc.robot.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import org.junit.jupiter.api.Test;

class CRTTest {
    @Test
    void solvesPositiveTurretToothPosition() {
        CRT crt = new CRT(new int[] {21, 23}, new int[] {19, 17});
        assertEquals(483, crt.getLcm());
        assertEquals(40, crt.solve());
    }

    @Test
    void solvesWrappedNegativeTurretToothPosition() {
        assertEquals(482, new CRT(new int[] {21, 23}, new int[] {20, 22}).solve());
        assertEquals(482, new CRT(new int[] {21, 23}, new int[] {-1, -1}).solve());
    }

    @Test
    void rejectsNonCoprimeModuli() {
        assertThrows(IllegalArgumentException.class, () -> new CRT(new int[] {6, 8}, new int[] {1, 3}));
        assertThrows(IllegalArgumentException.class, () -> new CRT(new int[] {21, 21}, new int[] {1, 1}));
    }

    @Test
    void wrapsSignedEncoderOffsetsToOneTurretRevolution() {
        for (int teeth = -241; teeth <= 241; teeth++) {
            double e1 = Math.floorMod(teeth, 21) * 360.0 / 21;
            double e2 = Math.floorMod(teeth, 23) * 360.0 / 23;
            int expected = teeth - 80 * (int) Math.round(teeth / 80.0);
            assertEquals(expected, Turret.calcAngle(e1, e2), "Input teeth: " + teeth);
        }
    }
}
