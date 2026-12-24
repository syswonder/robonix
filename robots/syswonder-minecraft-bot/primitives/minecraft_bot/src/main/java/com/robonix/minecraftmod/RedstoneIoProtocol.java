// SPDX-License-Identifier: MulanPSL-2.0
package com.robonix.minecraftmod;

import com.google.gson.JsonObject;
import net.minecraft.core.BlockPos;
import net.minecraft.network.FriendlyByteBuf;

/** Pure protocol types, codec, and validation helpers for generic redstone I/O. */
public final class RedstoneIoProtocol {
    public static final int MAX_DIMENSION_LENGTH = 128;
    public static final int MIN_POWER = 0;
    public static final int MAX_POWER = 15;
    public static final String DEFAULT_DIMENSION = "minecraft:overworld";

    public enum Op {
        IO_GET,
        IO_SET,
        READ
    }

    public record Request(int id, Op op, String dimension, BlockPos position, int power) {
        public Request {
            if (op == null) {
                throw new IllegalArgumentException("redstone op must not be null");
            }
            if (dimension == null || dimension.isEmpty() || dimension.length() > MAX_DIMENSION_LENGTH) {
                throw new IllegalArgumentException(
                        "dimension must be a non-empty string up to " + MAX_DIMENSION_LENGTH + " characters");
            }
            if (position == null) {
                throw new IllegalArgumentException("position must not be null");
            }
            if (op == Op.IO_SET) {
                validatePower(power);
            } else if (power != -1) {
                throw new IllegalArgumentException("power must be -1 for non-set redstone operations");
            }
        }
    }

    public record Reply(int id, String json, String error) {}

    private RedstoneIoProtocol() {}

    public static void encode(Request request, FriendlyByteBuf buf) {
        buf.writeInt(request.id());
        buf.writeByte(request.op().ordinal());
        buf.writeUtf(request.dimension(), MAX_DIMENSION_LENGTH);
        buf.writeBlockPos(request.position());
        buf.writeByte(request.power());
    }

    public static Request decode(FriendlyByteBuf buf) {
        int id = buf.readInt();
        int ordinal = buf.readByte();
        Op[] ops = Op.values();
        if (ordinal < 0 || ordinal >= ops.length) {
            throw new IllegalArgumentException("invalid redstone operation ordinal: " + ordinal);
        }
        String dimension = buf.readUtf(MAX_DIMENSION_LENGTH);
        BlockPos position = buf.readBlockPos();
        int power = buf.readByte();
        return new Request(id, ops[ordinal], dimension, position, power);
    }

    public static int validatePower(int power) {
        if (power < MIN_POWER || power > MAX_POWER) {
            throw new IllegalArgumentException("power must be an integer between 0 and 15");
        }
        return power;
    }

    public static int clampSignal(int value) {
        return Math.max(MIN_POWER, Math.min(MAX_POWER, value));
    }

    public static int parsePowerRequest(JsonObject json) {
        boolean hasPower = json.has("power");
        boolean hasPowered = json.has("powered");
        if (hasPower && hasPowered) {
            throw new IllegalArgumentException("specify either power or powered, not both");
        }
        if (!hasPower && !hasPowered) {
            throw new IllegalArgumentException("missing power (0..15) or powered (boolean)");
        }
        if (hasPowered) {
            var value = json.get("powered");
            if (value == null || !value.isJsonPrimitive() || !value.getAsJsonPrimitive().isBoolean()) {
                throw new IllegalArgumentException("powered must be a JSON boolean");
            }
            return value.getAsBoolean() ? MAX_POWER : MIN_POWER;
        }
        var value = json.get("power");
        if (value == null || !value.isJsonPrimitive() || !value.getAsJsonPrimitive().isNumber()) {
            throw new IllegalArgumentException("power must be an integer between 0 and 15");
        }
        int parsed;
        try {
            parsed = value.getAsBigDecimal().intValueExact();
        } catch (ArithmeticException | NumberFormatException exception) {
            throw new IllegalArgumentException("power must be an exact integer between 0 and 15", exception);
        }
        return validatePower(parsed);
    }

    public static String parseOptionalDimension(JsonObject json) {
        if (!json.has("dimension")) {
            return DEFAULT_DIMENSION;
        }
        var value = json.get("dimension");
        if (value == null || !value.isJsonPrimitive() || !value.getAsJsonPrimitive().isString()) {
            throw new IllegalArgumentException("dimension must be a non-empty string");
        }
        String dimension = value.getAsString();
        if (dimension.isEmpty() || dimension.length() > MAX_DIMENSION_LENGTH) {
            throw new IllegalArgumentException(
                    "dimension must be a non-empty string up to " + MAX_DIMENSION_LENGTH + " characters");
        }
        return dimension;
    }

    public static int aggregateRedstoneSignal(
            boolean isSignalSource,
            int emittedSignal,
            int bestNeighborSignal,
            Integer blockPower,
            Boolean blockPowered) {
        int fromBlockPower = blockPower != null ? clampSignal(blockPower) : MIN_POWER;
        if (isSignalSource) {
            return Math.max(clampSignal(emittedSignal), fromBlockPower);
        }
        int fromBlockPowered = Boolean.TRUE.equals(blockPowered) ? MAX_POWER : MIN_POWER;
        return Math.max(clampSignal(bestNeighborSignal), Math.max(fromBlockPower, fromBlockPowered));
    }
}
