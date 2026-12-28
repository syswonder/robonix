// SPDX-License-Identifier: MulanPSL-2.0
package com.robonix.minecraftmod;

import com.google.gson.JsonNull;
import com.google.gson.JsonObject;
import net.minecraft.core.BlockPos;
import net.minecraft.core.Direction;
import net.minecraft.core.registries.BuiltInRegistries;
import net.minecraft.core.registries.Registries;
import net.minecraft.resources.ResourceKey;
import net.minecraft.resources.ResourceLocation;
import net.minecraft.server.MinecraftServer;
import net.minecraft.server.level.ServerLevel;
import net.minecraft.world.level.Level;
import net.minecraft.world.level.block.Block;
import net.minecraft.world.level.block.state.BlockState;
import net.minecraft.world.level.block.state.properties.BlockStateProperties;

/** Server-thread-only generic redstone I/O and signal-read operations. */
public final class RedstoneIoAccess {
    private RedstoneIoAccess() {}

    public static JsonObject execute(MinecraftServer server, RedstoneIoProtocol.Request request) {
        if (!server.isSameThread()) {
            throw new IllegalStateException("redstone I/O access requires the game server thread");
        }
        ResourceLocation dimLoc = ResourceLocation.tryParse(request.dimension());
        if (dimLoc == null) {
            throw new IllegalArgumentException("invalid dimension: " + request.dimension());
        }
        ServerLevel level = server.getLevel(ResourceKey.create(Registries.DIMENSION, dimLoc));
        if (level == null) {
            throw new IllegalArgumentException("unknown dimension: " + request.dimension());
        }
        return switch (request.op()) {
            case IO_GET -> readIo(level, request.position());
            case IO_SET -> setIo(level, request.position(), request.power());
            case READ -> readSignalAt(level, request.position());
        };
    }

    public static JsonObject readIo(ServerLevel level, BlockPos pos) {
        BlockState state = requireRedstoneIo(level, pos);
        Direction facing = state.getValue(RedstoneIoBlock.FACING);
        int power = state.getValue(RedstoneIoBlock.POWER);

        JsonObject inputs = new JsonObject();
        int maxInput = 0;
        for (Direction side : Direction.values()) {
            if (side == facing) {
                continue;
            }
            BlockPos neighbor = pos.relative(side);
            int signal = (level.isInWorldBounds(neighbor) && level.hasChunkAt(neighbor))
                    ? RedstoneIoProtocol.clampSignal(Math.max(
                            level.getSignal(neighbor, side),
                            level.getDirectSignal(neighbor, side)))
                    : 0;
            inputs.addProperty(side.getName(), signal);
            if (signal > maxInput) {
                maxInput = signal;
            }
        }

        JsonObject result = new JsonObject();
        result.addProperty("dimension", level.dimension().location().toString());
        result.addProperty("x", pos.getX());
        result.addProperty("y", pos.getY());
        result.addProperty("z", pos.getZ());
        result.addProperty("facing", facing.getName());
        result.addProperty("power", power);
        result.addProperty("signal", power);
        result.addProperty("powered", power > 0);
        result.addProperty("input_signal", maxInput);
        result.addProperty("input_powered", maxInput > 0);
        result.add("inputs", inputs);
        result.addProperty("game_time", level.getGameTime());
        return result;
    }

    public static JsonObject setIo(ServerLevel level, BlockPos pos, int power) {
        RedstoneIoProtocol.validatePower(power);
        BlockState state = requireRedstoneIo(level, pos);
        if (state.getValue(RedstoneIoBlock.POWER) != power) {
            if (!level.setBlock(pos, state.setValue(RedstoneIoBlock.POWER, power), Block.UPDATE_ALL)) {
                throw new IllegalStateException("could not update redstone I/O block");
            }
        }
        return readIo(level, pos);
    }

    public static JsonObject readSignalAt(ServerLevel level, BlockPos pos) {
        requireLoadedPosition(level, pos);
        BlockState state = level.getBlockState(pos);
        String blockId = BuiltInRegistries.BLOCK.getKey(state.getBlock()).toString();

        JsonObject sides = new JsonObject();
        int bestNeighbor = 0;
        int bestDirect = 0;
        for (Direction side : Direction.values()) {
            BlockPos neighbor = pos.relative(side);
            int combined = 0;
            int directSignal = 0;
            if (level.isInWorldBounds(neighbor) && level.hasChunkAt(neighbor)) {
                int weakSignal = RedstoneIoProtocol.clampSignal(level.getSignal(neighbor, side));
                directSignal = RedstoneIoProtocol.clampSignal(level.getDirectSignal(neighbor, side));
                combined = Math.max(weakSignal, directSignal);
            }
            sides.addProperty(side.getName(), combined);
            if (combined > bestNeighbor) {
                bestNeighbor = combined;
            }
            if (directSignal > bestDirect) {
                bestDirect = directSignal;
            }
        }

        boolean isSignalSource = state.isSignalSource();
        int emittedSignal = 0;
        if (isSignalSource) {
            for (Direction dir : Direction.values()) {
                emittedSignal = Math.max(emittedSignal,
                        RedstoneIoProtocol.clampSignal(Math.max(
                                state.getSignal(level, pos, dir),
                                state.getDirectSignal(level, pos, dir))));
            }
        }

        Integer blockPower = state.hasProperty(BlockStateProperties.POWER)
                ? state.getValue(BlockStateProperties.POWER) : null;
        Boolean blockPowered = state.hasProperty(BlockStateProperties.POWERED)
                ? state.getValue(BlockStateProperties.POWERED) : null;
        Boolean blockLit = state.hasProperty(BlockStateProperties.LIT)
                ? state.getValue(BlockStateProperties.LIT) : null;
        Integer analogOutput = state.hasAnalogOutputSignal()
                ? RedstoneIoProtocol.clampSignal(state.getAnalogOutputSignal(level, pos)) : null;

        int signal = RedstoneIoProtocol.aggregateRedstoneSignal(
                isSignalSource, emittedSignal, bestNeighbor, blockPower, blockPowered);

        JsonObject result = new JsonObject();
        result.addProperty("dimension", level.dimension().location().toString());
        result.addProperty("x", pos.getX());
        result.addProperty("y", pos.getY());
        result.addProperty("z", pos.getZ());
        result.addProperty("block", blockId);
        result.addProperty("is_signal_source", isSignalSource);
        result.addProperty("emitted_signal", emittedSignal);
        result.addProperty("signal", signal);
        result.addProperty("powered", signal > 0);
        result.addProperty("best_neighbor_signal", bestNeighbor);
        result.addProperty("direct_signal", bestDirect);
        if (blockPower != null) {
            result.addProperty("block_power", blockPower);
        } else {
            result.add("block_power", JsonNull.INSTANCE);
        }
        if (blockPowered != null) {
            result.addProperty("block_powered", blockPowered);
        } else {
            result.add("block_powered", JsonNull.INSTANCE);
        }
        if (blockLit != null) {
            result.addProperty("block_lit", blockLit);
        } else {
            result.add("block_lit", JsonNull.INSTANCE);
        }
        if (analogOutput != null) {
            result.addProperty("analog_output", analogOutput);
        } else {
            result.add("analog_output", JsonNull.INSTANCE);
        }
        result.add("sides", sides);
        result.addProperty("game_time", level.getGameTime());
        return result;
    }

    private static void requireLoadedPosition(ServerLevel level, BlockPos pos) {
        if (!level.getServer().isSameThread()) {
            throw new IllegalStateException("redstone I/O access requires the game server thread");
        }
        if (!level.isInWorldBounds(pos) || !level.hasChunkAt(pos)) {
            throw new IllegalArgumentException("position is outside world bounds or in an unloaded chunk");
        }
    }

    private static BlockState requireRedstoneIo(ServerLevel level, BlockPos pos) {
        requireLoadedPosition(level, pos);
        BlockState state = level.getBlockState(pos);
        if (!state.is(RedstoneIoRegistry.REDSTONE_IO.get())) {
            throw new IllegalArgumentException("no redstone_io block at the requested position");
        }
        return state;
    }
}
