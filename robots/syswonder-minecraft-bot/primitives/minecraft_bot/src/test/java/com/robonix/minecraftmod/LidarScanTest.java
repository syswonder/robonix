// SPDX-License-Identifier: MulanPSL-2.0
package com.robonix.minecraftmod;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;

import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import java.util.Arrays;
import java.util.List;
import org.junit.Test;

/** Unit tests for LidarScan parameter validation, merging, and JSON serialization. */
public final class LidarScanTest {
    @Test
    public void validateScanParamsEnforcesBounds() {
        LidarScan.validateScanParams(16, 1.0);
        LidarScan.validateScanParams(1440, 64.0);
        assertThrows(IllegalArgumentException.class, () -> LidarScan.validateScanParams(15, 16.0));
        assertThrows(IllegalArgumentException.class, () -> LidarScan.validateScanParams(1441, 16.0));
        assertThrows(IllegalArgumentException.class, () -> LidarScan.validateScanParams(180, 0.5));
        assertThrows(IllegalArgumentException.class, () -> LidarScan.validateScanParams(180, 65.0));
        assertThrows(IllegalArgumentException.class, () -> LidarScan.validateScanParams(180, Double.NaN));
        assertThrows(IllegalArgumentException.class, () -> LidarScan.validateScanParams(180, Double.POSITIVE_INFINITY));
    }

    @Test
    public void validateRingsEnforcesCountUniqueNamesAndHeight() {
        LidarScan.validateRings(List.of(
                new LidarScan.Ring("low", 0.6),
                new LidarScan.Ring("high", 1.5)));
        assertThrows(IllegalArgumentException.class, () -> LidarScan.validateRings(List.of()));
        assertThrows(IllegalArgumentException.class, () -> LidarScan.validateRings(List.of(
                new LidarScan.Ring("a", 0.5),
                new LidarScan.Ring("b", 0.6),
                new LidarScan.Ring("c", 0.7),
                new LidarScan.Ring("d", 0.8),
                new LidarScan.Ring("e", 0.9))));
        assertThrows(IllegalArgumentException.class,
                () -> LidarScan.validateRings(List.of(new LidarScan.Ring(" ", 0.5))));
        assertThrows(IllegalArgumentException.class, () -> LidarScan.validateRings(List.of(
                new LidarScan.Ring("low", 0.5),
                new LidarScan.Ring("low", 1.0))));
        assertThrows(IllegalArgumentException.class,
                () -> LidarScan.validateRings(List.of(new LidarScan.Ring("low", -0.1))));
        assertThrows(IllegalArgumentException.class,
                () -> LidarScan.validateRings(List.of(new LidarScan.Ring("low", 3.1))));
        assertThrows(IllegalArgumentException.class,
                () -> LidarScan.validateRings(List.of(new LidarScan.Ring("low", Double.NaN))));
    }

    @Test
    public void mergeNearestKeepsMinimumFiniteDistances() {
        double[] merged = new double[]{Double.POSITIVE_INFINITY, 5.0, 2.0};
        LidarScan.mergeNearest(merged, new double[]{3.0, 2.5, Double.POSITIVE_INFINITY});
        assertArrayEquals(new double[]{3.0, 2.5, 2.0}, merged, 0.0);
    }

    @Test
    public void describeScanEmitsExactMetadataAndNullForInfinity() {
        SimulationClock.SampleContext sample =
                new SimulationClock.SampleContext(42L, 0.25F, 2_112_500_000L, 9L);
        double[] distances = new double[16];
        Arrays.fill(distances, Double.POSITIVE_INFINITY);
        distances[0] = 3.25;
        JsonObject scan = LidarScan.describeScan(sample, distances, 16.0);

        assertEquals(42L, scan.get("tickId").getAsLong());
        assertEquals(2_112_500_000L, scan.get("simTimeNanos").getAsLong());
        assertEquals(9L, scan.get("captureSequence").getAsLong());
        assertEquals(16.0, scan.get("rangeMax").getAsDouble(), 0.0);
        assertEquals(-Math.PI, scan.get("angleMin").getAsDouble(), 1e-12);
        assertEquals(Math.PI * 2.0 / 16.0, scan.get("angleIncrement").getAsDouble(), 1e-12);
        JsonArray ranges = scan.getAsJsonArray("ranges");
        assertEquals(16, ranges.size());
        assertEquals(3.25, ranges.get(0).getAsDouble(), 0.0);
        assertTrue(ranges.get(1).isJsonNull());
    }
}
