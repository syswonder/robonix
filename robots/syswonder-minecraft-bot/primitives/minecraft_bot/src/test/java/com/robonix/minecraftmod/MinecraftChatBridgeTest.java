// SPDX-License-Identifier: MulanPSL-2.0
package com.robonix.minecraftmod;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;

import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.ExecutionException;
import org.junit.Test;

/** Unit tests for MinecraftChatBridge prefix parsing, extraction, buffering, and send validation. */
public final class MinecraftChatBridgeTest {
    @Test
    public void parsePrefixAcceptsValidValuesAndFallsBackOnInvalid() {
        assertEquals("!rbnx", MinecraftChatBridge.parsePrefix("!rbnx"));
        assertEquals("@bot", MinecraftChatBridge.parsePrefix(" @bot "));
        assertEquals(MinecraftChatBridge.DEFAULT_PREFIX, MinecraftChatBridge.parsePrefix(null));
        assertEquals(MinecraftChatBridge.DEFAULT_PREFIX, MinecraftChatBridge.parsePrefix("   "));
        assertEquals(MinecraftChatBridge.DEFAULT_PREFIX, MinecraftChatBridge.parsePrefix("@bot cmd"));
        assertEquals(MinecraftChatBridge.DEFAULT_PREFIX, MinecraftChatBridge.parsePrefix("x".repeat(33)));
    }

    @Test
    public void extractInstructionMatchesExactPrefixAndWhitespaceBoundary() {
        assertEquals("", MinecraftChatBridge.extractInstruction("@bot", "@bot"));
        assertEquals("explore area", MinecraftChatBridge.extractInstruction("@bot", "  @bot  explore area "));
        assertNull(MinecraftChatBridge.extractInstruction("@bot", "@botfoo bar"));
        assertNull(MinecraftChatBridge.extractInstruction("@bot", "hello world"));
        assertNull(MinecraftChatBridge.extractInstruction("@bot", null));
    }

    @Test
    public void enqueueAndPollPreserveFifoClampLimitsAndDropOldestOnOverflow() {
        MinecraftChatBridge bridge = new MinecraftChatBridge();
        bridge.enqueue("u1", "alice", "first");
        bridge.enqueue("u2", "bob", "second");

        JsonArray clampedLow = bridge.poll(0).join().getAsJsonArray("messages");
        assertEquals(1, clampedLow.size());
        assertEquals("first", clampedLow.get(0).getAsJsonObject().get("text").getAsString());

        JsonArray remaining = bridge.poll(10).join().getAsJsonArray("messages");
        assertEquals(1, remaining.size());
        assertEquals("second", remaining.get(0).getAsJsonObject().get("text").getAsString());

        for (int i = 0; i < MinecraftChatBridge.QUEUE_CAPACITY + 5; i++) {
            bridge.enqueue("u" + i, "p" + i, "msg-" + i);
        }

        JsonArray firstBatch = bridge.poll(100).join().getAsJsonArray("messages");
        assertEquals(MinecraftChatBridge.MAX_DRAIN, firstBatch.size());
        assertEquals("msg-5", firstBatch.get(0).getAsJsonObject().get("text").getAsString());

        int drained = firstBatch.size();
        while (true) {
            JsonArray batch = bridge.poll(MinecraftChatBridge.MAX_DRAIN).join().getAsJsonArray("messages");
            if (batch.isEmpty()) {
                break;
            }
            JsonObject last = batch.get(batch.size() - 1).getAsJsonObject();
            drained += batch.size();
            if (drained == MinecraftChatBridge.QUEUE_CAPACITY) {
                assertEquals("msg-" + (MinecraftChatBridge.QUEUE_CAPACITY + 4), last.get("text").getAsString());
            }
        }
        assertEquals(MinecraftChatBridge.QUEUE_CAPACITY, drained);
    }

    @Test
    public void sendRejectsNullBlankAndOverlongMessages() {
        MinecraftChatBridge bridge = new MinecraftChatBridge();
        for (String invalid : new String[] {null, "", "   ", "a".repeat(MinecraftChatBridge.MAX_CHAT_LENGTH + 1)}) {
            CompletableFuture<JsonObject> future = bridge.send(invalid);
            assertTrue(future.isCompletedExceptionally());
            ExecutionException error = assertThrows(ExecutionException.class, future::get);
            assertTrue(error.getCause() instanceof IllegalArgumentException);
        }
    }
}
