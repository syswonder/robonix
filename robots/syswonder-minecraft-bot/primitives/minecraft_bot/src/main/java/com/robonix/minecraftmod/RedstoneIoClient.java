// SPDX-License-Identifier: MulanPSL-2.0
package com.robonix.minecraftmod;

import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicInteger;
import net.minecraft.client.Minecraft;
import net.minecraft.core.BlockPos;

/** Correlates client loopback redstone I/O requests with server-authoritative responses. */
public final class RedstoneIoClient {
    private static final AtomicInteger IDS = new AtomicInteger();
    private static final ConcurrentHashMap<Integer, CompletableFuture<JsonObject>> PENDING = new ConcurrentHashMap<>();

    private RedstoneIoClient() {}

    public static CompletableFuture<JsonObject> execute(
            RedstoneIoProtocol.Op op, String dimension, BlockPos position, int power) {
        CompletableFuture<JsonObject> result = new CompletableFuture<>();
        result.orTimeout(10, TimeUnit.SECONDS);
        Minecraft.getInstance().execute(() -> {
            if (result.isDone()) return;
            var listener = Minecraft.getInstance().getConnection();
            if (listener == null || !RedstoneIoNetwork.CHANNEL.isRemotePresent(listener.getConnection())) {
                result.completeExceptionally(new IllegalStateException("connected server needs the redstone I/O Mod"));
                return;
            }
            if (PENDING.size() >= 32) {
                result.completeExceptionally(new IllegalStateException("too many pending redstone I/O requests"));
                return;
            }
            int id = IDS.incrementAndGet();
            PENDING.put(id, result);
            result.whenComplete((value, error) -> PENDING.remove(id, result));
            try {
                RedstoneIoNetwork.CHANNEL.send(
                        new RedstoneIoProtocol.Request(id, op, dimension, position, power),
                        listener.getConnection());
            } catch (Exception exception) {
                result.completeExceptionally(exception);
            }
        });
        return result;
    }

    public static void accept(RedstoneIoProtocol.Reply reply) {
        var result = PENDING.get(reply.id());
        if (result == null) return;
        if (!reply.error().isEmpty()) {
            result.completeExceptionally(new IllegalStateException(reply.error()));
        } else {
            result.complete(JsonParser.parseString(reply.json()).getAsJsonObject());
        }
    }

    static void putPendingForTest(int id, CompletableFuture<JsonObject> future) {
        PENDING.put(id, future);
        future.whenComplete((value, error) -> PENDING.remove(id, future));
    }

    /** Fails and clears all in-flight redstone I/O requests on disconnect. */
    static void clear() {
        var error = new IllegalStateException("disconnected from Minecraft server");
        for (var entry : PENDING.entrySet()) {
            if (PENDING.remove(entry.getKey(), entry.getValue())) {
                entry.getValue().completeExceptionally(error);
            }
        }
    }
}
