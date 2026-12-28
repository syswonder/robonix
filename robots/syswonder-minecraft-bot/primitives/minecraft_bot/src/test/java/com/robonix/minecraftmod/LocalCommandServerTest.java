// SPDX-License-Identifier: MulanPSL-2.0
package com.robonix.minecraftmod;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;

import com.google.gson.JsonObject;
import java.io.BufferedReader;
import java.io.IOException;
import java.io.StringReader;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.Test;

/** Unit tests for LocalCommandServer port fallback, unbounded wait, timeout cancel, and framing. */
public final class LocalCommandServerTest {
    @Test
    public void parsePortAcceptsValidAndFallsBackOnInvalid() {
        assertEquals(25576, LocalCommandServer.parsePort("25576"));
        assertEquals(1, LocalCommandServer.parsePort("1"));
        assertEquals(65535, LocalCommandServer.parsePort("65535"));
        assertEquals(LocalCommandServer.DEFAULT_PORT, LocalCommandServer.parsePort("0"));
        assertEquals(LocalCommandServer.DEFAULT_PORT, LocalCommandServer.parsePort("65536"));
        assertEquals(LocalCommandServer.DEFAULT_PORT, LocalCommandServer.parsePort("not-a-port"));
        assertEquals(LocalCommandServer.DEFAULT_PORT, LocalCommandServer.parsePort(""));
    }

    @Test
    public void isUnboundedWaitMatchesOnlyPlayerUntilDeath() {
        JsonObject attackPlayer = new JsonObject();
        attackPlayer.addProperty("cmd", "attack_entity");
        attackPlayer.addProperty("expected_entity", "minecraft:player");
        assertTrue(LocalCommandServer.isUnboundedWait(attackPlayer, true));
        assertFalse(LocalCommandServer.isUnboundedWait(attackPlayer, false));

        JsonObject attackZombie = new JsonObject();
        attackZombie.addProperty("cmd", "attack_entity");
        attackZombie.addProperty("expected_entity", "minecraft:zombie");
        assertFalse(LocalCommandServer.isUnboundedWait(attackZombie, true));

        JsonObject other = new JsonObject();
        other.addProperty("cmd", "break_block");
        other.addProperty("expected_entity", "minecraft:player");
        assertFalse(LocalCommandServer.isUnboundedWait(other, true));
    }

    @Test
    public void awaitResponseCancelsAndWaitsSynchronouslyOnTimeout() {
        CompletableFuture<JsonObject> hung = new CompletableFuture<>();
        CountDownLatch cancelStarted = new CountDownLatch(1);
        CountDownLatch allowCancelFinish = new CountDownLatch(1);
        AtomicBoolean cancelled = new AtomicBoolean(false);
        AtomicReference<CompletableFuture<JsonObject>> seenFuture = new AtomicReference<>();
        ScheduledExecutorService releaser = Executors.newSingleThreadScheduledExecutor();
        try {
            JsonObject response = LocalCommandServer.awaitResponse(
                    "req-1",
                    hung,
                    false,
                    40L,
                    500L,
                    pending -> {
                        seenFuture.set(pending);
                        return CompletableFuture.runAsync(() -> {
                            cancelStarted.countDown();
                            releaser.schedule(allowCancelFinish::countDown, 15L, TimeUnit.MILLISECONDS);
                            try {
                                allowCancelFinish.await(500L, TimeUnit.MILLISECONDS);
                            } catch (InterruptedException ignored) {
                                Thread.currentThread().interrupt();
                            }
                            cancelled.set(true);
                        });
                    });

            assertFalse(response.get("ok").getAsBoolean());
            assertEquals("req-1", response.get("id").getAsString());
            assertEquals(hung, seenFuture.get());
            assertEquals(0L, cancelStarted.getCount());
            assertTrue("awaitResponse must wait for cancel cleanup before returning", cancelled.get());
        } finally {
            allowCancelFinish.countDown();
            releaser.shutdownNow();
        }
    }

    @Test
    public void awaitResponseAllowsUnboundedWaitToCompletePastTimeout() {
        CompletableFuture<JsonObject> future = new CompletableFuture<>();
        ScheduledExecutorService scheduler = Executors.newSingleThreadScheduledExecutor();
        try {
            JsonObject payload = new JsonObject();
            payload.addProperty("killed", true);
            scheduler.schedule(() -> future.complete(payload), 80L, TimeUnit.MILLISECONDS);
            AtomicBoolean cancelled = new AtomicBoolean(false);

            JsonObject response = LocalCommandServer.awaitResponse(
                    "req-2",
                    future,
                    true,
                    10L,
                    500L,
                    pending -> {
                        cancelled.set(true);
                        return CompletableFuture.completedFuture(null);
                    });

            assertTrue(response.get("ok").getAsBoolean());
            assertTrue(response.getAsJsonObject("result").get("killed").getAsBoolean());
            assertFalse(cancelled.get());
        } finally {
            scheduler.shutdownNow();
        }
    }

    @Test
    public void readBoundedLineStripsCrLfHandlesEofAndEnforcesLimit() throws IOException {
        assertEquals("{\"cmd\":\"ping\"}",
                LocalCommandServer.readBoundedLine(new BufferedReader(new StringReader("{\"cmd\":\"ping\"}\r\n")), 64));
        assertEquals("abc",
                LocalCommandServer.readBoundedLine(new BufferedReader(new StringReader("abc")), 64));
        assertNull(LocalCommandServer.readBoundedLine(new BufferedReader(new StringReader("")), 64));
        assertThrows(IllegalArgumentException.class,
                () -> LocalCommandServer.readBoundedLine(new BufferedReader(new StringReader("123456\n")), 4));
    }
}
