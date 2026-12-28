// SPDX-License-Identifier: MulanPSL-2.0
package com.robonix.minecraftmod;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;

import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import io.netty.buffer.Unpooled;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.ExecutionException;
import net.minecraft.core.BlockPos;
import net.minecraft.network.FriendlyByteBuf;
import org.junit.Test;

/** Unit tests for pure redstone I/O protocol parsing, aggregation, and packet codec. */
public final class RedstoneIoTest {
    @Test
    public void parsePowerRequestAcceptsAnalogOrBooleanAndRejectsInvalid() {
        assertEquals(0, RedstoneIoProtocol.parsePowerRequest(
                JsonParser.parseString("{\"power\":0}").getAsJsonObject()));
        assertEquals(7, RedstoneIoProtocol.parsePowerRequest(
                JsonParser.parseString("{\"power\":7}").getAsJsonObject()));
        assertEquals(15, RedstoneIoProtocol.parsePowerRequest(
                JsonParser.parseString("{\"power\":15}").getAsJsonObject()));
        assertEquals(15, RedstoneIoProtocol.parsePowerRequest(
                JsonParser.parseString("{\"powered\":true}").getAsJsonObject()));
        assertEquals(0, RedstoneIoProtocol.parsePowerRequest(
                JsonParser.parseString("{\"powered\":false}").getAsJsonObject()));

        String[] invalid = {
                "{}",
                "{\"power\":5,\"powered\":true}",
                "{\"power\":-1}",
                "{\"power\":16}",
                "{\"power\":3.5}",
                "{\"power\":\"5\"}",
                "{\"power\":true}",
                "{\"power\":null}",
                "{\"powered\":1}",
                "{\"powered\":\"true\"}",
                "{\"powered\":null}",
        };
        for (String raw : invalid) {
            assertThrows(raw, IllegalArgumentException.class,
                    () -> RedstoneIoProtocol.parsePowerRequest(JsonParser.parseString(raw).getAsJsonObject()));
        }
    }

    @Test
    public void parseOptionalDimensionValidatesDefaultAndBounds() {
        assertEquals("minecraft:overworld", RedstoneIoProtocol.parseOptionalDimension(
                JsonParser.parseString("{}").getAsJsonObject()));
        assertEquals("minecraft:the_nether", RedstoneIoProtocol.parseOptionalDimension(
                JsonParser.parseString("{\"dimension\":\"minecraft:the_nether\"}").getAsJsonObject()));
        assertThrows(IllegalArgumentException.class, () -> RedstoneIoProtocol.parseOptionalDimension(
                JsonParser.parseString("{\"dimension\":\"\"}").getAsJsonObject()));
        assertThrows(IllegalArgumentException.class, () -> RedstoneIoProtocol.parseOptionalDimension(
                JsonParser.parseString("{\"dimension\":123}").getAsJsonObject()));
        assertThrows(IllegalArgumentException.class, () -> RedstoneIoProtocol.parseOptionalDimension(
                JsonParser.parseString("{\"dimension\":null}").getAsJsonObject()));
        String tooLong = "a".repeat(RedstoneIoProtocol.MAX_DIMENSION_LENGTH + 1);
        assertThrows(IllegalArgumentException.class, () -> RedstoneIoProtocol.parseOptionalDimension(
                JsonParser.parseString("{\"dimension\":\"" + tooLong + "\"}").getAsJsonObject()));
    }

    @Test
    public void clampAndAggregateSignalRespectRedstoneBounds() {
        assertEquals(0, RedstoneIoProtocol.clampSignal(-4));
        assertEquals(9, RedstoneIoProtocol.clampSignal(9));
        assertEquals(15, RedstoneIoProtocol.clampSignal(22));

        // Signal sources report their own emitted power (plus optional block_power), never neighbor/POWERED=15.
        assertEquals(15, RedstoneIoProtocol.aggregateRedstoneSignal(true, 15, 0, null, null)); // redstone_block
        assertEquals(15, RedstoneIoProtocol.aggregateRedstoneSignal(true, 15, 0, null, null)); // lit redstone_torch
        assertEquals(0, RedstoneIoProtocol.aggregateRedstoneSignal(true, 0, 15, null, null));  // unlit torch on powered block
        assertEquals(4, RedstoneIoProtocol.aggregateRedstoneSignal(true, 4, 12, null, true));  // comparator outputting 4
        assertEquals(9, RedstoneIoProtocol.aggregateRedstoneSignal(true, 9, 10, 9, null));     // redstone_wire

        // Non-source blocks reflect received power.
        assertEquals(0, RedstoneIoProtocol.aggregateRedstoneSignal(false, 0, 0, null, null));  // composter without neighbor signal
        assertEquals(11, RedstoneIoProtocol.aggregateRedstoneSignal(false, 0, 11, null, false));
        assertEquals(15, RedstoneIoProtocol.aggregateRedstoneSignal(false, 0, 2, 3, true));
        assertEquals(15, RedstoneIoProtocol.aggregateRedstoneSignal(false, 0, 30, -5, false));
    }

    @Test
    public void clientAcceptAndClearCompleteAndCleanPendingFutures() throws Exception {
        CompletableFuture<JsonObject> okFuture = new CompletableFuture<>();
        RedstoneIoClient.putPendingForTest(9001, okFuture);
        RedstoneIoClient.accept(new RedstoneIoProtocol.Reply(9001, "{\"signal\":7}", ""));
        assertEquals(7, okFuture.get().get("signal").getAsInt());

        CompletableFuture<JsonObject> errFuture = new CompletableFuture<>();
        RedstoneIoClient.putPendingForTest(9002, errFuture);
        RedstoneIoClient.accept(new RedstoneIoProtocol.Reply(9002, "", "permission denied"));
        ExecutionException err = assertThrows(ExecutionException.class, errFuture::get);
        assertTrue(err.getCause().getMessage().contains("permission denied"));

        CompletableFuture<JsonObject> clearedFuture = new CompletableFuture<>();
        RedstoneIoClient.putPendingForTest(9003, clearedFuture);
        RedstoneIoClient.clear();
        ExecutionException cleared = assertThrows(ExecutionException.class, clearedFuture::get);
        assertTrue(cleared.getCause().getMessage().contains("disconnected"));
    }

    @Test
    public void requestCodecRoundTripsAndRejectsMalformedPayloads() {
        BlockPos pos = new BlockPos(12, 64, -8);
        RedstoneIoProtocol.Request[] samples = {
                new RedstoneIoProtocol.Request(1, RedstoneIoProtocol.Op.IO_GET, "minecraft:overworld", pos, -1),
                new RedstoneIoProtocol.Request(2, RedstoneIoProtocol.Op.IO_SET, "minecraft:overworld", pos, 0),
                new RedstoneIoProtocol.Request(3, RedstoneIoProtocol.Op.IO_SET, "minecraft:the_end", pos, 8),
                new RedstoneIoProtocol.Request(4, RedstoneIoProtocol.Op.IO_SET, "minecraft:overworld", pos, 15),
                new RedstoneIoProtocol.Request(5, RedstoneIoProtocol.Op.READ, "minecraft:overworld", pos, -1),
        };
        for (RedstoneIoProtocol.Request expected : samples) {
            FriendlyByteBuf buf = new FriendlyByteBuf(Unpooled.buffer());
            RedstoneIoProtocol.encode(expected, buf);
            RedstoneIoProtocol.Request decoded = RedstoneIoProtocol.decode(buf);
            assertEquals(expected, decoded);
            assertEquals(0, buf.readableBytes());
        }

        // Invalid op ordinal
        FriendlyByteBuf badOrdinal = new FriendlyByteBuf(Unpooled.buffer());
        badOrdinal.writeInt(7);
        badOrdinal.writeByte(9);
        badOrdinal.writeUtf("minecraft:overworld", RedstoneIoProtocol.MAX_DIMENSION_LENGTH);
        badOrdinal.writeBlockPos(pos);
        badOrdinal.writeByte(-1);
        assertThrows(IllegalArgumentException.class, () -> RedstoneIoProtocol.decode(badOrdinal));

        // Invalid power for IO_SET and non -1 power for IO_GET/READ
        assertThrows(IllegalArgumentException.class,
                () -> new RedstoneIoProtocol.Request(1, RedstoneIoProtocol.Op.IO_SET, "minecraft:overworld", pos, -1));
        assertThrows(IllegalArgumentException.class,
                () -> new RedstoneIoProtocol.Request(1, RedstoneIoProtocol.Op.IO_SET, "minecraft:overworld", pos, 16));
        assertThrows(IllegalArgumentException.class,
                () -> new RedstoneIoProtocol.Request(1, RedstoneIoProtocol.Op.IO_GET, "minecraft:overworld", pos, 5));
        assertThrows(IllegalArgumentException.class,
                () -> new RedstoneIoProtocol.Request(1, RedstoneIoProtocol.Op.READ, "minecraft:overworld", pos, 0));
    }
}
