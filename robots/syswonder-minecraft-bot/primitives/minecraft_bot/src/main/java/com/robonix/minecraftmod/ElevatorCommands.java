// SPDX-License-Identifier: MulanPSL-2.0
package com.robonix.minecraftmod;

import com.mojang.brigadier.CommandDispatcher;
import com.mojang.brigadier.arguments.IntegerArgumentType;
import com.mojang.brigadier.arguments.StringArgumentType;
import net.minecraft.ChatFormatting;
import net.minecraft.commands.CommandSourceStack;
import net.minecraft.commands.Commands;
import net.minecraft.network.chat.Component;
import net.minecraft.server.level.ServerLevel;
import net.minecraftforge.event.RegisterCommandsEvent;

/**
 * In-game management & player control commands for reusable native elevators:
 * - /robonix_elevator list
 * - /robonix_elevator build <id> (OP 2)
 * - /robonix_elevator call <id> <floor>
 * - /robonix_elevator door <id> <open|close>
 * - /robonix_elevator rename_floor <id> <anchorY> <label> (OP 2)
 * - /robonix_elevator resize <id> <width> <depth> <height> (OP 2)
 */
public final class ElevatorCommands {
    static final int MUTATING_OP_LEVEL = 2;

    private ElevatorCommands() {}

    public static void onRegisterCommands(RegisterCommandsEvent event) {
        register(event.getDispatcher());
    }

    public static void register(CommandDispatcher<CommandSourceStack> dispatcher) {
        dispatcher.register(Commands.literal("robonix_elevator")
                .then(Commands.literal("list").executes(ctx -> {
                    ServerLevel level = ctx.getSource().getLevel();
                    ElevatorSavedData data = ElevatorSavedData.get(level);
                    data.pruneMissing(level);
                    var list = data.listElevators();
                    if (list.isEmpty()) {
                        ctx.getSource().sendSuccess(() -> Component.literal("No elevators in this dimension. Place an elevator station first."), false);
                        return 0;
                    }
                    for (var rec : list) {
                        StringBuilder floors = new StringBuilder();
                        for (var f : rec.floors) {
                            if (floors.length() > 0) floors.append(", ");
                            floors.append(f.label).append("(y=").append(f.floorY()).append(")");
                        }
                        String line = String.format("%s | facing=%s | %dx%dx%d | current=%s(%s) | floors=[%s]",
                                rec.id, rec.facing.getName(), rec.width, rec.depth, rec.height,
                                rec.currentFloorLabel(), rec.moving ? "moving" : (rec.doorOpen ? "doors open" : "doors closed"),
                                floors);
                        ctx.getSource().sendSuccess(() -> Component.literal(line).withStyle(ChatFormatting.AQUA), false);
                    }
                    return list.size();
                }))
                .then(Commands.literal("build")
                        .requires(source -> source.hasPermission(MUTATING_OP_LEVEL))
                        .then(Commands.argument("id", StringArgumentType.word()).executes(ctx -> {
                            ServerLevel level = ctx.getSource().getLevel();
                            ElevatorSavedData data = ElevatorSavedData.get(level);
                            var rec = lookupElevator(ctx.getSource(), data, StringArgumentType.getString(ctx, "id"));
                            if (rec == null) return 0;
                            ElevatorEngine.buildShaftAndCabin(level, data, rec);
                            ctx.getSource().sendSuccess(() -> Component.literal(
                                    "Built shaft and cabin for elevator " + rec.id).withStyle(ChatFormatting.GREEN), false);
                            return 1;
                        })))
                .then(Commands.literal("call")
                        .then(Commands.argument("id", StringArgumentType.word())
                                .then(Commands.argument("floor", StringArgumentType.word()).executes(ctx -> {
                                    ServerLevel level = ctx.getSource().getLevel();
                                    ElevatorSavedData data = ElevatorSavedData.get(level);
                                    var rec = lookupElevator(ctx.getSource(), data, StringArgumentType.getString(ctx, "id"));
                                    if (rec == null) return 0;
                                    String fl = StringArgumentType.getString(ctx, "floor");
                                    var stop = rec.resolveFloor(fl);
                                    if (stop == null) {
                                        ctx.getSource().sendFailure(Component.literal("Floor not found: " + fl));
                                        return 0;
                                    }
                                    try {
                                        boolean ok = ElevatorEngine.dispatchToFloor(level, data, rec, stop, true);
                                        if (!ok) {
                                            ctx.getSource().sendFailure(Component.literal(
                                                    String.format("Elevator %s cannot depart. Clear the doorway first.", rec.id)));
                                            return 0;
                                        }
                                    } catch (IllegalStateException exception) {
                                        ctx.getSource().sendFailure(Component.literal(exception.getMessage()));
                                        return 0;
                                    }
                                    ctx.getSource().sendSuccess(() -> Component.literal(
                                            String.format("Elevator %s is heading to %s", rec.id, stop.label)), false);
                                    return 1;
                                }))))
                .then(Commands.literal("door")
                        .then(Commands.argument("id", StringArgumentType.word())
                                .then(Commands.argument("action", StringArgumentType.word()).executes(ctx -> {
                                    ServerLevel level = ctx.getSource().getLevel();
                                    ElevatorSavedData data = ElevatorSavedData.get(level);
                                    var rec = lookupElevator(ctx.getSource(), data, StringArgumentType.getString(ctx, "id"));
                                    if (rec == null) return 0;
                                    String act = StringArgumentType.getString(ctx, "action").toLowerCase();
                                    boolean open = act.equals("open");
                                    if (!open && !act.equals("close")) {
                                        ctx.getSource().sendFailure(Component.literal("Action must be open or close"));
                                        return 0;
                                    }
                                    try {
                                        boolean ok = ElevatorEngine.setDoorAtCurrentFloor(level, data, rec, open);
                                        if (!ok) {
                                            ctx.getSource().sendFailure(Component.literal(
                                                    String.format("Elevator %s cannot close its doors while the doorway is blocked.", rec.id)));
                                            return 0;
                                        }
                                    } catch (IllegalStateException exception) {
                                        ctx.getSource().sendFailure(Component.literal(exception.getMessage()));
                                        return 0;
                                    }
                                    ctx.getSource().sendSuccess(() -> Component.literal(
                                            String.format("Elevator %s doors %s", rec.id, open ? "opened" : "closed")), false);
                                    return 1;
                                }))))
                .then(Commands.literal("rename_floor")
                        .requires(source -> source.hasPermission(MUTATING_OP_LEVEL))
                        .then(Commands.argument("id", StringArgumentType.word())
                                .then(Commands.argument("anchorY", IntegerArgumentType.integer())
                                        .then(Commands.argument("label", StringArgumentType.word()).executes(ctx -> {
                                            ServerLevel level = ctx.getSource().getLevel();
                                            ElevatorSavedData data = ElevatorSavedData.get(level);
                                            var rec = lookupElevator(ctx.getSource(), data, StringArgumentType.getString(ctx, "id"));
                                            if (rec == null) return 0;
                                            int ay = IntegerArgumentType.getInteger(ctx, "anchorY");
                                            String label = StringArgumentType.getString(ctx, "label");
                                            var stop = rec.findFloorByAnchorY(ay);
                                            if (stop == null) {
                                                stop = rec.findFloorByFloorY(ay);
                                            }
                                            if (stop == null) {
                                                ctx.getSource().sendFailure(Component.literal("No floor at height " + ay));
                                                return 0;
                                            }
                                            stop.label = label;
                                            stop.customLabel = true;
                                            data.markDirty();
                                            final int fy = stop.floorY();
                                            ctx.getSource().sendSuccess(() -> Component.literal(
                                                    String.format("Renamed %s (y=%d) to %s", rec.id, fy, label)), false);
                                            return 1;
                                        })))))
                .then(Commands.literal("resize")
                        .requires(source -> source.hasPermission(MUTATING_OP_LEVEL))
                        .then(Commands.argument("id", StringArgumentType.word())
                                .then(Commands.argument("width", IntegerArgumentType.integer(2, 7))
                                        .then(Commands.argument("depth", IntegerArgumentType.integer(2, 7))
                                                .then(Commands.argument("height", IntegerArgumentType.integer(3, 6))
                                                        .executes(ctx -> {
                                                            ServerLevel level = ctx.getSource().getLevel();
                                                            ElevatorSavedData data = ElevatorSavedData.get(level);
                                                            var rec = lookupElevator(ctx.getSource(), data, StringArgumentType.getString(ctx, "id"));
                                                            if (rec == null) return 0;
                                                            rec.width = IntegerArgumentType.getInteger(ctx, "width");
                                                            rec.depth = IntegerArgumentType.getInteger(ctx, "depth");
                                                            rec.height = IntegerArgumentType.getInteger(ctx, "height");
                                                            ElevatorEngine.buildShaftAndCabin(level, data, rec);
                                                            ctx.getSource().sendSuccess(() -> Component.literal(
                                                                    String.format("Resized %s to %dx%dx%d inside and rebuilt the shaft",
                                                                            rec.id, rec.width, rec.depth, rec.height)), false);
                                                            return 1;
                                                        })))))));
    }

    private static ElevatorSavedData.ElevatorRecord lookupElevator(
            CommandSourceStack source, ElevatorSavedData data, String id) {
        var rec = data.getById(id);
        if (rec == null) {
            source.sendFailure(Component.literal("Elevator not found: " + id));
            return null;
        }
        return rec;
    }
}
