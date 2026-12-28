// SPDX-License-Identifier: MulanPSL-2.0
package com.robonix.minecraftmod;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;

import net.minecraft.client.Minecraft;
import org.junit.Test;

/** Unit tests for SimulationClock monotonic progression, clamping, and level switches. */
public final class SimulationClockTest {
    @Test
    public void advancesMonotonicallyWithClampedPartialTick() {
        SimulationClock clock = new SimulationClock();
        Object level = new Object();

        SimulationClock.SampleContext first = clock.captureTick(level, 100L, -0.5F);
        SimulationClock.SampleContext second = clock.captureTick(level, 100L, 0.5F);
        SimulationClock.SampleContext third = clock.captureTick(level, 100L, 1.5F);

        assertEquals(100L, first.tickId());
        assertEquals(0.0F, first.partialTick(), 0.0F);
        assertEquals(100L * SimulationClock.TICK_NANOS, first.simTimeNanos());
        assertEquals(100L * SimulationClock.TICK_NANOS + SimulationClock.TICK_NANOS / 2L,
                second.simTimeNanos());
        assertTrue(third.partialTick() < 1.0F);
        assertTrue(third.simTimeNanos() < 101L * SimulationClock.TICK_NANOS);
        assertEquals(1L, first.captureSequence());
        assertEquals(2L, second.captureSequence());
        assertEquals(3L, third.captureSequence());
    }

    @Test
    public void preservesContinuityAcrossLevelSwitchAndRawTickReset() {
        SimulationClock clock = new SimulationClock();
        Object levelA = new Object();
        Object levelB = new Object();

        SimulationClock.SampleContext beforeSwitch = clock.captureTick(levelA, 500L, 0.0F);
        SimulationClock.SampleContext afterSwitch = clock.captureTick(levelB, 10L, 0.0F);
        SimulationClock.SampleContext afterReset = clock.captureTick(levelB, 2L, 0.0F);

        assertEquals(500L, beforeSwitch.tickId());
        assertEquals(501L, afterSwitch.tickId());
        assertEquals(502L, afterReset.tickId());
        assertTrue(afterSwitch.simTimeNanos() > beforeSwitch.simTimeNanos());
        assertTrue(afterReset.simTimeNanos() > afterSwitch.simTimeNanos());
    }

    @Test
    public void rejectsNullLevelAndNonFinitePartialTick() {
        SimulationClock clock = new SimulationClock();
        assertThrows(IllegalStateException.class, () -> clock.captureTick(null, 1L, 0.0F));
        assertThrows(IllegalArgumentException.class, () -> clock.captureTick(new Object(), 1L, Float.NaN));
        assertThrows(IllegalArgumentException.class,
                () -> clock.captureTick(new Object(), 1L, Float.POSITIVE_INFINITY));
    }

    @Test
    public void observationFactoryAndControlRequireSharedSimulationClock() throws Exception {
        assertNotNull(ObservationFactory.class.getMethod("create", Minecraft.class, SimulationClock.class));
        assertThrows(NoSuchMethodException.class,
                () -> ObservationFactory.class.getMethod("create", Minecraft.class));
        assertNotNull(MinecraftControl.class.getConstructor(SimulationClock.class));
        assertThrows(NoSuchMethodException.class, MinecraftControl.class::getConstructor);
    }
}
