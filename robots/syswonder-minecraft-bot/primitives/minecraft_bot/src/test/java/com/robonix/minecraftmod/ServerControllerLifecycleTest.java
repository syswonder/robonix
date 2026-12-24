// SPDX-License-Identifier: MulanPSL-2.0
package com.robonix.minecraftmod;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNotSame;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;

import com.google.gson.JsonParser;
import com.mojang.brigadier.CommandDispatcher;
import com.mojang.brigadier.tree.CommandNode;
import net.minecraft.commands.CommandSourceStack;
import org.junit.Test;

/** Unit tests for dedicated-server elevator port parsing and command permission gating. */
public final class ServerControllerLifecycleTest {
    @Test
    public void parsePortHandlesDefaultDisableValidAndInvalid() {
        assertEquals(ServerControllerLifecycle.DEFAULT_PORT, ServerControllerLifecycle.parsePort(null));
        assertEquals(0, ServerControllerLifecycle.parsePort("0"));
        assertEquals(25578, ServerControllerLifecycle.parsePort("25578"));
        assertEquals(1, ServerControllerLifecycle.parsePort(" 1 "));
        assertEquals(65535, ServerControllerLifecycle.parsePort("65535"));
        assertThrows(IllegalArgumentException.class, () -> ServerControllerLifecycle.parsePort("-1"));
        assertThrows(IllegalArgumentException.class, () -> ServerControllerLifecycle.parsePort("65536"));
        assertThrows(IllegalArgumentException.class, () -> ServerControllerLifecycle.parsePort("abc"));
        assertThrows(IllegalArgumentException.class, () -> ServerControllerLifecycle.parsePort(""));
    }

    @Test
    public void elevatorCommandsGateMutatingSubcommandsBehindOpLevel2() {
        CommandDispatcher<CommandSourceStack> dispatcher = new CommandDispatcher<>();
        ElevatorCommands.register(dispatcher);
        CommandNode<CommandSourceStack> root = dispatcher.getRoot().getChild("robonix_elevator");
        assertNotNull(root);
        assertEquals(2, ElevatorCommands.MUTATING_OP_LEVEL);

        CommandNode<CommandSourceStack> listNode = root.getChild("list");
        CommandNode<CommandSourceStack> callNode = root.getChild("call");
        CommandNode<CommandSourceStack> doorNode = root.getChild("door");
        CommandNode<CommandSourceStack> buildNode = root.getChild("build");
        CommandNode<CommandSourceStack> renameNode = root.getChild("rename_floor");
        CommandNode<CommandSourceStack> resizeNode = root.getChild("resize");

        for (CommandNode<CommandSourceStack> node : new CommandNode[] {
                listNode, callNode, doorNode, buildNode, renameNode, resizeNode}) {
            assertNotNull(node);
        }
        assertNotSame(listNode.getRequirement(), buildNode.getRequirement());
        assertNotSame(listNode.getRequirement(), renameNode.getRequirement());
        assertNotSame(listNode.getRequirement(), resizeNode.getRequirement());
    }

    @Test
    public void serverControllerEndpointParseOpenDoorRejectsNonBooleans() {
        assertTrue(ServerControllerEndpoint.parseOpenDoor(
                JsonParser.parseString("{}").getAsJsonObject()));
        assertTrue(ServerControllerEndpoint.parseOpenDoor(
                JsonParser.parseString("{\"open_door\":true}").getAsJsonObject()));
        assertFalse(ServerControllerEndpoint.parseOpenDoor(
                JsonParser.parseString("{\"open_door\":false}").getAsJsonObject()));
        assertThrows(IllegalArgumentException.class, () -> ServerControllerEndpoint.parseOpenDoor(
                JsonParser.parseString("{\"open_door\":\"true\"}").getAsJsonObject()));
        assertThrows(IllegalArgumentException.class, () -> ServerControllerEndpoint.parseOpenDoor(
                JsonParser.parseString("{\"open_door\":1}").getAsJsonObject()));
        assertThrows(IllegalArgumentException.class, () -> ServerControllerEndpoint.parseOpenDoor(
                JsonParser.parseString("{\"open_door\":null}").getAsJsonObject()));
    }
}
