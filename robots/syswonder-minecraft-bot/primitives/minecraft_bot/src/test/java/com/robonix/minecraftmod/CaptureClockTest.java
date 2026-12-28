// SPDX-License-Identifier: MulanPSL-2.0
package com.robonix.minecraftmod;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertThrows;

import org.junit.Test;

/** Unit tests for CaptureClock monotonic bracketing and session identity. */
public final class CaptureClockTest {
    @Test
    public void capturesBracketedElapsedReferenceAndUncertainty() {
        long[] ticks = {10L, 110L, 115L, 210L, 220L};
        int[] index = {0};
        CaptureClock clock = new CaptureClock("test-session", () -> ticks[index[0]++], () -> 1234L);

        CaptureClock.Sample first = clock.capture();
        CaptureClock.Sample second = clock.capture();

        assertEquals("test-session", first.sessionId());
        assertEquals(first.sessionId(), second.sessionId());
        assertEquals(102L, first.elapsedNanos());
        assertEquals(1234L, first.referenceMs());
        assertEquals(1_000_003L, first.uncertaintyNanos());
        assertEquals(205L, second.elapsedNanos());
    }

    @Test
    public void rejectsBackwardsMonotonicClock() {
        long[] ticks = {100L, 90L, 80L};
        int[] index = {0};
        CaptureClock clock = new CaptureClock("test-session", () -> ticks[index[0]++], () -> 1234L);

        assertThrows(IllegalStateException.class, clock::capture);
    }
}
