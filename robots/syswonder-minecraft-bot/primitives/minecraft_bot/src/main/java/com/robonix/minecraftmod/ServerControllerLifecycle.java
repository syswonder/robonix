// SPDX-License-Identifier: MulanPSL-2.0
package com.robonix.minecraftmod;

import net.minecraftforge.event.server.ServerStartedEvent;
import net.minecraftforge.event.server.ServerStoppingEvent;

public final class ServerControllerLifecycle {
    static final int DEFAULT_PORT = 25577;
    private ServerControllerEndpoint endpoint;

    static int parsePort(String raw) {
        if (raw == null) {
            return DEFAULT_PORT;
        }
        String trimmed = raw.trim();
        int port;
        try {
            port = Integer.parseInt(trimmed);
        } catch (NumberFormatException exception) {
            throw new IllegalArgumentException("invalid elevator port: " + raw, exception);
        }
        if (port == 0) {
            return 0;
        }
        if (port < 1 || port > 65535) {
            throw new IllegalArgumentException("invalid elevator port: " + raw);
        }
        return port;
    }

    public void started(ServerStartedEvent event) {
        if (!event.getServer().isDedicatedServer()) return;
        try {
            int port = parsePort(System.getenv("RBNX_MINECRAFT_ELEVATOR_PORT"));
            if (port == 0) return;
            endpoint = new ServerControllerEndpoint(event.getServer(), port);
            endpoint.start();
        } catch (Exception exception) {
            RobonixMinecraftMod.LOGGER.error("Could not start server elevator endpoint", exception);
        }
    }

    public void stopping(ServerStoppingEvent event) {
        if (endpoint != null) { endpoint.close(); endpoint = null; }
    }
}
