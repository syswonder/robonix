// SPDX-License-Identifier: MulanPSL-2.0
package com.robonix.minecraftmod;

import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import java.util.UUID;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.CompletableFuture;
import net.minecraft.client.Minecraft;
import net.minecraft.client.multiplayer.PlayerInfo;
import net.minecraftforge.client.event.ClientChatReceivedEvent;

/** Relays explicitly addressed player chat through the loopback command interface. */
public final class MinecraftChatBridge {
    static final String DEFAULT_PREFIX = "@bot";
    static final int QUEUE_CAPACITY = 128;
    static final int MAX_DRAIN = 32;
    static final int MAX_CHAT_LENGTH = 256;
    private final ArrayBlockingQueue<IncomingChat> incoming = new ArrayBlockingQueue<>(QUEUE_CAPACITY);
    private final String prefix = envPrefix();

    /** Captures signed player chat only when it addresses the configured bot prefix. */
    public void onPlayerChat(ClientChatReceivedEvent.Player event) {
        Minecraft minecraft = Minecraft.getInstance();
        UUID sender = event.getSender();
        if (minecraft.player != null && sender.equals(minecraft.player.getUUID())) {
            return;
        }

        String instruction = extractInstruction(prefix, event.getPlayerChatMessage().signedContent());
        if (instruction == null) {
            return;
        }

        String senderName = sender.toString();
        if (minecraft.getConnection() != null) {
            PlayerInfo info = minecraft.getConnection().getPlayerInfo(sender);
            if (info != null) {
                senderName = info.getProfile().getName();
            }
        }
        enqueue(sender.toString(), senderName, instruction);
    }

    /** Extracts the instruction text following an exact addressed prefix, or null if unmatched. */
    static String extractInstruction(String prefix, String signedContent) {
        if (signedContent == null) {
            return null;
        }
        String content = signedContent.trim();
        if (content.equals(prefix)) {
            return "";
        }
        if (content.startsWith(prefix)
                && content.length() > prefix.length()
                && Character.isWhitespace(content.charAt(prefix.length()))) {
            return content.substring(prefix.length()).trim();
        }
        return null;
    }

    /** Buffers one incoming addressed message, dropping the oldest entry when full. */
    void enqueue(String senderUuid, String senderName, String instruction) {
        IncomingChat chat = new IncomingChat(senderUuid, senderName, instruction);
        if (!incoming.offer(chat)) {
            incoming.poll();
            incoming.offer(chat);
            RobonixMinecraftMod.LOGGER.warn("Minecraft chat bridge queue was full; dropped oldest request");
        }
    }

    /** Drains a bounded batch without blocking the Mod command worker. */
    public CompletableFuture<JsonObject> poll(int requestedLimit) {
        int limit = Math.max(1, Math.min(requestedLimit, MAX_DRAIN));
        JsonArray messages = new JsonArray();
        for (int index = 0; index < limit; index++) {
            IncomingChat chat = incoming.poll();
            if (chat == null) {
                break;
            }
            JsonObject message = new JsonObject();
            message.addProperty("sender_uuid", chat.senderUuid());
            message.addProperty("sender_name", chat.senderName());
            message.addProperty("text", chat.text());
            messages.add(message);
        }
        JsonObject result = new JsonObject();
        result.add("messages", messages);
        return CompletableFuture.completedFuture(result);
    }

    /** Sends one public server-chat message as the bot player on the client thread. */
    public CompletableFuture<JsonObject> send(String message) {
        if (message == null || message.isBlank()) {
            return CompletableFuture.failedFuture(
                    new IllegalArgumentException("chat message must not be empty"));
        }
        if (message.length() > MAX_CHAT_LENGTH) {
            return CompletableFuture.failedFuture(
                    new IllegalArgumentException("chat message exceeds 256 characters"));
        }
        CompletableFuture<JsonObject> result = new CompletableFuture<>();
        Minecraft minecraft = Minecraft.getInstance();
        minecraft.execute(() -> {
            try {
                if (minecraft.player == null || minecraft.getConnection() == null) {
                    throw new IllegalStateException("Minecraft client is not connected to a server");
                }
                minecraft.getConnection().sendChat(message);
                JsonObject response = new JsonObject();
                response.addProperty("sent", true);
                result.complete(response);
            } catch (Exception exception) {
                result.completeExceptionally(exception);
            }
        });
        return result;
    }

    /** Validates the configured chat prefix and falls back safely on invalid env values. */
    static String parsePrefix(String raw) {
        if (raw == null) {
            return DEFAULT_PREFIX;
        }
        String value = raw.trim();
        if (value.isEmpty() || value.length() > 32 || value.chars().anyMatch(Character::isWhitespace)) {
            RobonixMinecraftMod.LOGGER.error(
                    "Invalid RBNX_MINECRAFT_CHAT_PREFIX '{}'; falling back to '{}'",
                    raw,
                    DEFAULT_PREFIX);
            return DEFAULT_PREFIX;
        }
        return value;
    }

    private static String envPrefix() {
        return parsePrefix(System.getenv("RBNX_MINECRAFT_CHAT_PREFIX"));
    }

    private record IncomingChat(String senderUuid, String senderName, String text) {}
}
