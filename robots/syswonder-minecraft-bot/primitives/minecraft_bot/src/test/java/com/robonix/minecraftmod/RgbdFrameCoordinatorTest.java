// SPDX-License-Identifier: MulanPSL-2.0
package com.robonix.minecraftmod;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;

import java.util.List;
import org.junit.Test;

/** Unit tests for RGB-D frame token claiming and renderFrameId matching. */
public final class RgbdFrameCoordinatorTest {
    @Test
    public void claimsFrameTokenOnceAndDiscardsOnNewRenderFrame() {
        RgbdFrameCoordinator coordinator = new RgbdFrameCoordinator(new SimulationClock());
        SimulationClock.SampleContext s1 = new SimulationClock.SampleContext(10L, 0.25F, 512_500_000L, 1L);
        SimulationClock.SampleContext s2 = new SimulationClock.SampleContext(11L, 0.0F, 550_000_000L, 2L);

        RgbdFrameCoordinator.FrameToken t1 = coordinator.startCapture(s1);
        assertEquals(1L, t1.renderFrameId());
        assertSame(t1, coordinator.claimForRgb());
        assertNull(coordinator.claimForRgb());

        coordinator.startCapture(s2);
        coordinator.beginRenderFrame();
        assertNull(coordinator.claimForRgb());
    }

    @Test
    public void selectMatchedRgbdPicksLatestSharedNonZeroFrameAndIgnoresUnpaired() {
        CaptureClock.Sample host = new CaptureClock.Sample("s", 1L, 2L, 1_000_000L);
        FrameCapture.Frame rgbUnpaired = new FrameCapture.Frame(
                new byte[]{1}, 1, 1, 0L, 1L, 0.0F, 50_000_000L, 1L, 100L, 100L, host);
        DepthCapture.Frame depthUnpaired = new DepthCapture.Frame(
                new byte[]{1, 2, 3, 4}, 1, 1, 0L, 1L, 0.0F, 50_000_000L, 1L, 100L, 100L, 70, host);
        FrameCapture.Frame rgb1 = new FrameCapture.Frame(
                new byte[]{1}, 1, 1, 3L, 3L, 0.0F, 150_000_000L, 3L, 300L, 300L, host);
        DepthCapture.Frame depth1 = new DepthCapture.Frame(
                new byte[]{1, 2, 3, 4}, 1, 1, 3L, 3L, 0.0F, 150_000_000L, 3L, 300L, 300L, 70, host);
        FrameCapture.Frame rgb2 = new FrameCapture.Frame(
                new byte[]{2}, 1, 1, 5L, 5L, 0.0F, 250_000_000L, 5L, 500L, 500L, host);
        DepthCapture.Frame depth2 = new DepthCapture.Frame(
                new byte[]{5, 6, 7, 8}, 1, 1, 5L, 5L, 0.0F, 250_000_000L, 5L, 500L, 500L, 75, host);
        FrameCapture.Frame rgbOnly = new FrameCapture.Frame(
                new byte[]{3}, 1, 1, 7L, 7L, 0.0F, 350_000_000L, 7L, 700L, 700L, host);

        assertNull(LocalCommandServer.selectMatchedRgbd(List.of(rgbUnpaired), List.of(depthUnpaired)));
        assertNull(LocalCommandServer.selectMatchedRgbd(List.of(rgbOnly), List.of(depth1)));

        LocalCommandServer.MatchedRgbd matched = LocalCommandServer.selectMatchedRgbd(
                List.of(rgbUnpaired, rgb1, rgb2, rgbOnly),
                List.of(depthUnpaired, depth1, depth2));
        assertNotNull(matched);
        assertSame(rgb2, matched.rgb());
        assertSame(depth2, matched.depth());
        assertEquals(75, matched.depth().verticalFovDeg());
    }
}
