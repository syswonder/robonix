// SPDX-License-Identifier: MulanPSL-2.0
package com.robonix.minecraftmod;

import com.google.gson.JsonObject;
import net.minecraft.server.level.ServerPlayer;
import net.minecraftforge.api.distmarker.Dist;
import net.minecraftforge.event.network.CustomPayloadEvent;
import net.minecraftforge.fml.DistExecutor;
import net.minecraftforge.network.ChannelBuilder;
import net.minecraftforge.network.NetworkDirection;
import net.minecraftforge.network.SimpleChannel;

/** Client-server Forge network channel for generic redstone I/O requests. */
public final class RedstoneIoNetwork {
    public static final SimpleChannel CHANNEL = ChannelBuilder
            .named("robonix_minecraft:redstone_io").networkProtocolVersion(1).optional().simpleChannel();

    private RedstoneIoNetwork() {}

    public static void register() {
        CHANNEL.messageBuilder(RedstoneIoProtocol.Request.class, NetworkDirection.PLAY_TO_SERVER)
                .encoder(RedstoneIoProtocol::encode).decoder(RedstoneIoProtocol::decode)
                .consumerMainThread(RedstoneIoNetwork::handle).add();
        CHANNEL.messageBuilder(RedstoneIoProtocol.Reply.class, NetworkDirection.PLAY_TO_CLIENT)
                .encoder((reply, buf) -> {
                    buf.writeInt(reply.id());
                    buf.writeUtf(reply.json());
                    buf.writeUtf(reply.error());
                })
                .decoder(buf -> new RedstoneIoProtocol.Reply(buf.readInt(), buf.readUtf(), buf.readUtf()))
                .consumerNetworkThread((reply, context) -> {
                    DistExecutor.unsafeRunWhenOn(Dist.CLIENT, () -> () -> RedstoneIoClient.accept(reply));
                    context.setPacketHandled(true);
                }).add();
    }

    private static void handle(RedstoneIoProtocol.Request request, CustomPayloadEvent.Context context) {
        try {
            CHANNEL.reply(
                    new RedstoneIoProtocol.Reply(request.id(), execute(request, context.getSender()).toString(), ""),
                    context);
        } catch (Exception exception) {
            CHANNEL.reply(
                    new RedstoneIoProtocol.Reply(request.id(), "", String.valueOf(exception.getMessage())),
                    context);
        }
    }

    public static JsonObject execute(RedstoneIoProtocol.Request request, ServerPlayer player) {
        if (player == null || !player.hasPermissions(2)) {
            throw new IllegalArgumentException("redstone I/O control requires operator permission level 2");
        }
        return RedstoneIoAccess.execute(player.getServer(), request);
    }
}
