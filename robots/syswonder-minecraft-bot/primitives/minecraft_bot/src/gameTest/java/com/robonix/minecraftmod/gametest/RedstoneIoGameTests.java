// SPDX-License-Identifier: MulanPSL-2.0
package com.robonix.minecraftmod.gametest;

import com.google.gson.JsonObject;
import com.robonix.minecraftmod.RedstoneIoAccess;
import com.robonix.minecraftmod.RedstoneIoBlock;
import com.robonix.minecraftmod.RedstoneIoNetwork;
import com.robonix.minecraftmod.RedstoneIoProtocol;
import com.robonix.minecraftmod.RedstoneIoRegistry;
import com.robonix.minecraftmod.RobonixMinecraftMod;
import net.minecraft.core.BlockPos;
import net.minecraft.core.Direction;
import net.minecraft.gametest.framework.GameTest;
import net.minecraft.gametest.framework.GameTestHelper;
import net.minecraft.server.players.ServerOpListEntry;
import net.minecraft.world.level.block.Block;
import net.minecraft.world.level.block.Blocks;
import net.minecraft.world.level.block.ComparatorBlock;
import net.minecraft.world.level.block.ComposterBlock;
import net.minecraft.world.level.block.LeverBlock;
import net.minecraft.world.level.block.Mirror;
import net.minecraft.world.level.block.RedStoneWireBlock;
import net.minecraft.world.level.block.RedstoneTorchBlock;
import net.minecraft.world.level.block.Rotation;
import net.minecraftforge.gametest.GameTestHolder;

/** GameTests verifying analog/direct output, 5-side input, redstone_read semantics, permissions, and chunk safety. */
@GameTestHolder(RobonixMinecraftMod.MOD_ID)
public final class RedstoneIoGameTests {
    @GameTest(template = "robonix_minecraft:empty")
    public static void analogOutputAndFiveSideInputSensing(GameTestHelper helper) {
        var level = helper.getLevel();
        BlockPos ioPos = helper.absolutePos(new BlockPos(2, 2, 2));
        BlockPos stonePos = ioPos.east();
        BlockPos wirePos = stonePos.east();
        BlockPos sourcePos = ioPos.west();

        level.setBlock(ioPos.below(), Blocks.STONE.defaultBlockState(), Block.UPDATE_ALL);
        level.setBlock(stonePos.below(), Blocks.STONE.defaultBlockState(), Block.UPDATE_ALL);
        level.setBlock(wirePos.below(), Blocks.STONE.defaultBlockState(), Block.UPDATE_ALL);
        level.setBlock(sourcePos.below(), Blocks.STONE.defaultBlockState(), Block.UPDATE_ALL);

        var northState = RedstoneIoRegistry.REDSTONE_IO.get().defaultBlockState();
        helper.assertTrue(northState.rotate(Rotation.CLOCKWISE_90).getValue(RedstoneIoBlock.FACING) == Direction.EAST,
                "rotate CLOCKWISE_90 from NORTH must face EAST");
        helper.assertTrue(northState.mirror(Mirror.LEFT_RIGHT).getValue(RedstoneIoBlock.FACING) == Direction.SOUTH,
                "LEFT_RIGHT mirror of NORTH must face SOUTH");
        helper.assertTrue(northState.rotate(Rotation.CLOCKWISE_90).mirror(Mirror.FRONT_BACK)
                .getValue(RedstoneIoBlock.FACING) == Direction.WEST,
                "FRONT_BACK mirror of EAST must face WEST");

        level.setBlock(ioPos, northState.setValue(RedstoneIoBlock.FACING, Direction.EAST), Block.UPDATE_ALL);
        level.setBlock(stonePos, Blocks.STONE.defaultBlockState(), Block.UPDATE_ALL);
        level.setBlock(wirePos, Blocks.REDSTONE_WIRE.defaultBlockState(), Block.UPDATE_ALL);
        level.setBlock(sourcePos, Blocks.REDSTONE_BLOCK.defaultBlockState(), Block.UPDATE_ALL);

        JsonObject initial = RedstoneIoAccess.setIo(level, ioPos, 7);
        helper.assertTrue(initial.get("power").getAsInt() == 7, "expected output power 7");
        helper.assertTrue(initial.get("powered").getAsBoolean(), "expected powered true for power 7");
        helper.assertTrue(initial.get("input_signal").getAsInt() == 15, "expected input_signal 15 from west block");
        JsonObject inputs = initial.getAsJsonObject("inputs");
        helper.assertTrue(inputs.get("west").getAsInt() == 15, "expected west input 15");
        helper.assertTrue(!inputs.has("east"), "output face east must not appear in inputs");

        helper.runAfterDelay(2, () -> {
            int wirePower = level.getBlockState(wirePos).getValue(RedStoneWireBlock.POWER);
            helper.assertTrue(wirePower == 7,
                    "expected direct power 7 through solid stone into wire, got " + wirePower);
            JsonObject off = RedstoneIoAccess.setIo(level, ioPos, 0);
            helper.assertTrue(off.get("power").getAsInt() == 0 && !off.get("powered").getAsBoolean(),
                    "expected output reset to 0");
            helper.succeed();
        });
    }

    @GameTest(template = "robonix_minecraft:empty")
    public static void readSignalAtObservesRedstoneSourcesComparatorAndComposter(GameTestHelper helper) {
        var level = helper.getLevel();
        BlockPos wirePos = helper.absolutePos(new BlockPos(1, 2, 1));
        BlockPos leverPos = helper.absolutePos(new BlockPos(3, 2, 1));
        BlockPos blockSourcePos = helper.absolutePos(new BlockPos(5, 2, 1));
        BlockPos litTorchPos = helper.absolutePos(new BlockPos(1, 2, 3));
        BlockPos unlitTorchBasePos = helper.absolutePos(new BlockPos(3, 2, 3));
        BlockPos unlitTorchPos = unlitTorchBasePos.above();
        BlockPos composterPos = helper.absolutePos(new BlockPos(1, 2, 5));
        BlockPos comparatorPos = composterPos.east();

        for (BlockPos pos : new BlockPos[] {
                wirePos, leverPos, blockSourcePos, litTorchPos, unlitTorchBasePos, composterPos, comparatorPos}) {
            level.setBlock(pos.below(), Blocks.STONE.defaultBlockState(), Block.UPDATE_ALL);
        }

        level.setBlock(wirePos, Blocks.REDSTONE_WIRE.defaultBlockState()
                .setValue(RedStoneWireBlock.POWER, 9), Block.UPDATE_CLIENTS);
        level.setBlock(leverPos, Blocks.LEVER.defaultBlockState()
                .setValue(LeverBlock.POWERED, true), Block.UPDATE_ALL);
        level.setBlock(blockSourcePos, Blocks.REDSTONE_BLOCK.defaultBlockState(), Block.UPDATE_ALL);
        level.setBlock(litTorchPos, Blocks.REDSTONE_TORCH.defaultBlockState()
                .setValue(RedstoneTorchBlock.LIT, true), Block.UPDATE_ALL);
        level.setBlock(unlitTorchBasePos, Blocks.REDSTONE_BLOCK.defaultBlockState(), Block.UPDATE_ALL);
        level.setBlock(unlitTorchPos, Blocks.REDSTONE_TORCH.defaultBlockState()
                .setValue(RedstoneTorchBlock.LIT, false), Block.UPDATE_CLIENTS);
        level.setBlock(composterPos, Blocks.COMPOSTER.defaultBlockState()
                .setValue(ComposterBlock.LEVEL, 4), Block.UPDATE_ALL);
        level.setBlock(comparatorPos, Blocks.COMPARATOR.defaultBlockState()
                .setValue(ComparatorBlock.FACING, Direction.WEST), Block.UPDATE_ALL);

        helper.runAfterDelay(4, () -> {
            JsonObject wire = RedstoneIoAccess.readSignalAt(level, wirePos);
            helper.assertTrue("minecraft:redstone_wire".equals(wire.get("block").getAsString()),
                    "unexpected wire block id");
            helper.assertTrue(wire.get("block_power").getAsInt() == 9, "expected wire block_power 9");
            helper.assertTrue(wire.get("signal").getAsInt() == 9 && wire.get("powered").getAsBoolean(),
                    "expected wire signal 9");

            JsonObject lever = RedstoneIoAccess.readSignalAt(level, leverPos);
            helper.assertTrue("minecraft:lever".equals(lever.get("block").getAsString()),
                    "unexpected lever block id");
            helper.assertTrue(lever.get("block_powered").getAsBoolean(), "expected lever block_powered true");
            helper.assertTrue(lever.get("signal").getAsInt() == 15, "expected lever signal 15");

            JsonObject redstoneBlock = RedstoneIoAccess.readSignalAt(level, blockSourcePos);
            helper.assertTrue(redstoneBlock.get("is_signal_source").getAsBoolean(),
                    "expected redstone_block is_signal_source true");
            helper.assertTrue(redstoneBlock.get("emitted_signal").getAsInt() == 15,
                    "expected redstone_block emitted_signal 15");
            helper.assertTrue(redstoneBlock.get("signal").getAsInt() == 15
                    && redstoneBlock.get("powered").getAsBoolean(),
                    "expected redstone_block signal 15 and powered true");

            JsonObject litTorch = RedstoneIoAccess.readSignalAt(level, litTorchPos);
            helper.assertTrue(litTorch.get("block_lit").getAsBoolean(), "expected lit torch block_lit true");
            helper.assertTrue(litTorch.get("signal").getAsInt() == 15, "expected lit torch signal 15");

            JsonObject unlitTorch = RedstoneIoAccess.readSignalAt(level, unlitTorchPos);
            helper.assertTrue(!unlitTorch.get("block_lit").getAsBoolean(), "expected unlit torch block_lit false");
            helper.assertTrue(unlitTorch.get("signal").getAsInt() == 0
                    && !unlitTorch.get("powered").getAsBoolean(),
                    "expected unlit torch signal 0 even on a powered block");

            JsonObject composter = RedstoneIoAccess.readSignalAt(level, composterPos);
            helper.assertTrue("minecraft:composter".equals(composter.get("block").getAsString()),
                    "unexpected composter block id");
            helper.assertTrue(!composter.get("is_signal_source").getAsBoolean(),
                    "expected composter is_signal_source false");
            helper.assertTrue(composter.get("analog_output").getAsInt() == 4,
                    "expected composter analog_output 4");
            helper.assertTrue(composter.get("signal").getAsInt() == 0,
                    "expected non-source composter signal 0");

            JsonObject comparator = RedstoneIoAccess.readSignalAt(level, comparatorPos);
            helper.assertTrue("minecraft:comparator".equals(comparator.get("block").getAsString()),
                    "unexpected comparator block id");
            helper.assertTrue(comparator.get("is_signal_source").getAsBoolean(),
                    "expected comparator is_signal_source true");
            helper.assertTrue(comparator.get("emitted_signal").getAsInt() == 4,
                    "expected comparator emitted_signal 4");
            helper.assertTrue(comparator.get("signal").getAsInt() == 4
                    && comparator.get("powered").getAsBoolean(),
                    "expected comparator signal 4 (not 15), got " + comparator.get("signal"));
            helper.succeed();
        });
    }

    @GameTest(template = "robonix_minecraft:empty")
    public static void permissionGateAndBoundsRejectUnloadedWithoutForceLoading(GameTestHelper helper) {
        var level = helper.getLevel();
        BlockPos ioPos = helper.absolutePos(new BlockPos(2, 2, 2));
        level.setBlock(ioPos, RedstoneIoRegistry.REDSTONE_IO.get().defaultBlockState()
                .setValue(RedstoneIoBlock.FACING, Direction.EAST), Block.UPDATE_ALL);
        String dimension = level.dimension().location().toString();
        var player = helper.makeMockServerPlayerInLevel();
        var setRequest = new RedstoneIoProtocol.Request(1, RedstoneIoProtocol.Op.IO_SET, dimension, ioPos, 10);

        try {
            RedstoneIoNetwork.execute(setRequest, player);
            helper.fail("non-operator modified redstone_io");
        } catch (IllegalArgumentException expected) {
            helper.assertTrue(level.getBlockState(ioPos).getValue(RedstoneIoBlock.POWER) == 0,
                    "rejected request changed redstone_io power");
        }

        level.getServer().getPlayerList().getOps().add(
                new ServerOpListEntry(player.getGameProfile(), 2, false));
        helper.addCleanup(success -> {
            level.getServer().getPlayerList().deop(player.getGameProfile());
            player.discard();
        });
        JsonObject setResponse = RedstoneIoNetwork.execute(setRequest, player);
        helper.assertTrue(setResponse.get("power").getAsInt() == 10, "OP 2 request should set power 10");

        BlockPos outOfBounds = new BlockPos(ioPos.getX(), 400, ioPos.getZ());
        for (Runnable check : new Runnable[] {
                () -> RedstoneIoAccess.readIo(level, outOfBounds),
                () -> RedstoneIoAccess.readSignalAt(level, outOfBounds)}) {
            try {
                check.run();
                helper.fail("expected out-of-bounds rejection");
            } catch (IllegalArgumentException expected) {
                // expected
            }
        }

        BlockPos unloaded = new BlockPos(1_000_000, 64, 1_000_000);
        helper.assertFalse(level.hasChunkAt(unloaded), "test requires an unloaded chunk");
        for (Runnable check : new Runnable[] {
                () -> RedstoneIoAccess.readIo(level, unloaded),
                () -> RedstoneIoAccess.readSignalAt(level, unloaded)}) {
            try {
                check.run();
                helper.fail("expected unloaded-chunk rejection");
            } catch (IllegalArgumentException expected) {
                helper.assertFalse(level.hasChunkAt(unloaded), "redstone access force-loaded a chunk");
            }
        }
        helper.succeed();
    }
}
