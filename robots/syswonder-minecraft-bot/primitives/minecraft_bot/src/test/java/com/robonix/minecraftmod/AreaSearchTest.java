// SPDX-License-Identifier: MulanPSL-2.0
package com.robonix.minecraftmod;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** Unit tests for AreaSearch pure polygon geometry and caps. */
public final class AreaSearchTest {
    private static final double[] SQUARE = {0, 0, 10, 0, 10, 10, 0, 10};

    @Test
    public void squareInsideAndOutside() {
        AreaSearch.validate(SQUARE);
        double[] nativePoints = AreaSearch.toNative(SQUARE);
        assertTrue(AreaSearch.inside(5.5, -5.5, nativePoints));
        assertFalse(AreaSearch.inside(10.5, -5.5, nativePoints));
        assertFalse(AreaSearch.inside(5.5, -10.5, nativePoints));
    }

    @Test
    public void concavePolygonRespectsNotch() {
        double[] polygon = {0, 0, 10, 0, 10, 4, 4, 4, 4, 10, 0, 10};
        AreaSearch.validate(polygon);
        double[] nativePoints = AreaSearch.toNative(polygon);
        assertTrue(AreaSearch.inside(2.5, -2.5, nativePoints));
        assertTrue(AreaSearch.inside(8.5, -2.5, nativePoints));
        assertTrue(AreaSearch.inside(2.5, -8.5, nativePoints));
        assertFalse(AreaSearch.inside(8.5, -8.5, nativePoints));
    }

    @Test
    public void northMapsToNegativeNativeZ() {
        double[] nativePoints = AreaSearch.toNative(new double[]{4, 7, 4, 9, 6, 9});
        assertEquals(4.0, nativePoints[0], 0.0);
        assertEquals(-7.0, nativePoints[1], 0.0);
        assertEquals(-9.0, nativePoints[3], 0.0);
    }

    @Test
    public void boundsExpandByOneBlock() {
        int[] bounds = AreaSearch.bounds(AreaSearch.toNative(SQUARE));
        assertEquals(-1, bounds[0]);
        assertEquals(11, bounds[1]);
        assertEquals(-11, bounds[2]);
        assertEquals(1, bounds[3]);
    }

    @Test
    public void columnsAreOrderedNearestFirst() {
        double[] nativePoints = AreaSearch.toNative(SQUARE);
        int[] bounds = AreaSearch.bounds(nativePoints);
        long[] columns = AreaSearch.columns(nativePoints, bounds, 0.5, -0.5, 1000);
        assertEquals(100, columns.length);
        assertEquals(0, AreaSearch.unpackX(columns[0]));
        assertEquals(-1, AreaSearch.unpackZ(columns[0]));
        double previous = -1.0;
        for (long column : columns) {
            double dx = AreaSearch.unpackX(column) + 0.5 - 0.5;
            double dz = AreaSearch.unpackZ(column) + 0.5 + 0.5;
            double dist = dx * dx + dz * dz;
            assertTrue(dist >= previous);
            previous = dist;
        }
    }

    @Test
    public void rejectsDegeneratePolygonsAndEnforcesColumnCap() {
        assertThrows(IllegalArgumentException.class, () -> AreaSearch.validate(new double[]{0, 0, 1, 0}));
        assertThrows(IllegalArgumentException.class, () -> AreaSearch.validate(new double[]{0, 0, 1, 0, 2, 0}));
        assertThrows(IllegalArgumentException.class, () -> AreaSearch.validate(new double[]{0, 0, 1, Double.NaN, 1, 1}));
        assertThrows(IllegalArgumentException.class, () -> AreaSearch.validate(new double[]{0, 0, 1}));

        double[] nativePoints = AreaSearch.toNative(SQUARE);
        int[] bounds = AreaSearch.bounds(nativePoints);
        assertThrows(IllegalArgumentException.class,
                () -> AreaSearch.columns(nativePoints, bounds, 0.5, -0.5, 99));
    }
}
