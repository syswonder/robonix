// SPDX-License-Identifier: MulanPSL-2.0
package com.robonix.minecraftmod;

import net.minecraft.network.chat.Component;
import net.minecraft.server.level.ServerLevel;
import net.minecraft.server.level.ServerPlayer;
import net.minecraft.world.InteractionHand;
import net.minecraft.world.InteractionResultHolder;
import net.minecraft.world.entity.player.Player;
import net.minecraft.world.item.Item;
import net.minecraft.world.item.ItemStack;
import net.minecraft.world.level.Level;

/**
 * Handheld RTK surveyor tool. Any player holding this item in either hand is
 * tracked during manual outdoor mapping mode; right-clicking drops an instant
 * survey mark event.
 */
public final class RtkMapperItem extends Item {
    private static final double DEFAULT_RTK_RANGE_M = 256.0;

    public RtkMapperItem(Properties properties) {
        super(properties);
    }

    @Override
    public InteractionResultHolder<ItemStack> use(Level level, Player player, InteractionHand hand) {
        ItemStack stack = player.getItemInHand(hand);
        if (!level.isClientSide && level instanceof ServerLevel serverLevel && player instanceof ServerPlayer serverPlayer) {
            var data = RtkStationSavedData.get(serverLevel);
            if (data.pruneMissing(serverLevel)) {
                RtkNetwork.broadcastStations(serverLevel);
            }
            var stations = data.listStations();
            double ts = serverLevel.getGameTime() / 20.0;
            var fix = RtkPhysics.computeFix(serverLevel, serverPlayer, stations, DEFAULT_RTK_RANGE_M, true, ts);
            boolean closing = serverPlayer.isShiftKeyDown();
            String action = closing ? "close" : "mark";
            RtkMapperTracker.recordMark(serverPlayer, fix, action);
            String msg;
            if (closing) {
                msg = "RTK surveyor sent a request to close the current building or plot.";
            } else if (fix.valid()) {
                msg = String.format("RTK point (E %.1f, N %.1f) [%s, base %s %.0fm, sneak and right-click to close]",
                        fix.east(), fix.north(), fix.fixType(),
                        fix.baseId().isEmpty() ? "none" : fix.baseId(),
                        Math.max(0.0, fix.baseDistanceM()));
            } else {
                msg = String.format("RTK surveyor has no fix [NO_FIX, sky %.0f%%]. Move outdoors.",
                        fix.skyVisibility() * 100.0);
            }
            serverPlayer.displayClientMessage(Component.literal(msg), true);
        }
        return InteractionResultHolder.sidedSuccess(stack, level.isClientSide);
    }
}
