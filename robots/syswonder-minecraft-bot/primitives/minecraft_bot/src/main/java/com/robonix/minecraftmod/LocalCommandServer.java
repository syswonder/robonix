// SPDX-License-Identifier: MulanPSL-2.0
package com.robonix.minecraftmod;

import com.google.gson.Gson;
import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import java.io.BufferedReader;
import java.io.BufferedWriter;
import java.io.IOException;
import java.io.InputStreamReader;
import java.io.OutputStreamWriter;
import java.net.InetSocketAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.nio.charset.StandardCharsets;
import java.util.Base64;
import java.util.List;
import java.util.concurrent.Callable;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.CompletionException;
import java.util.concurrent.ExecutionException;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.TimeoutException;
import java.util.function.Function;
import net.minecraft.client.Minecraft;
import net.minecraft.core.BlockPos;

/** Serves the confirmed loopback JSON-lines command interface. */
public final class LocalCommandServer implements AutoCloseable {
    static final int DEFAULT_PORT = 25576;
    private static final double DEFAULT_LIDAR_RANGE_MAX = 16.0;
    private static final Gson GSON = new Gson();
    private final SimulationClock simulationClock;
    private final FrameCapture frameCapture;
    private final DepthCapture depthCapture;
    private final MinecraftControl control;
    private final MinecraftActions actions;
    private final MinecraftChatBridge chatBridge;
    private final int port = envPort();
    private final ExecutorService connections = Executors.newFixedThreadPool(4, runnable -> {
        Thread thread = new Thread(runnable, "robonix-command-connection");
        thread.setDaemon(true);
        return thread;
    });
    private volatile ServerSocket serverSocket;

    public LocalCommandServer(
            SimulationClock simulationClock,
            FrameCapture frameCapture,
            DepthCapture depthCapture,
            MinecraftControl control,
            MinecraftActions actions,
            MinecraftChatBridge chatBridge
    ) {
        this.simulationClock = simulationClock;
        this.frameCapture = frameCapture;
        this.depthCapture = depthCapture;
        this.control = control;
        this.actions = actions;
        this.chatBridge = chatBridge;
    }

    /** Binds the loopback listener in a daemon thread without delaying client startup. */
    public void start() {
        Thread listener = new Thread(this::acceptLoop, "robonix-command-listener");
        listener.setDaemon(true);
        listener.start();
    }

    /** Accepts local connections until shutdown, delegating each request to a worker. */
    private void acceptLoop() {
        try (ServerSocket socket = new ServerSocket()) {
            socket.setReuseAddress(true);
            socket.bind(new InetSocketAddress("127.0.0.1", port));
            serverSocket = socket;
            RobonixMinecraftMod.LOGGER.info("Robonix Minecraft command interface listening on 127.0.0.1:{}", port);
            while (!socket.isClosed()) {
                Socket connection = socket.accept();
                connections.execute(() -> handle(connection));
            }
        } catch (IOException exception) {
            if (serverSocket == null || !serverSocket.isClosed()) {
                RobonixMinecraftMod.LOGGER.error("Minecraft command interface stopped", exception);
            }
        }
    }

    /** Reads one bounded request from a connection and writes exactly one response. */
    private void handle(Socket socket) {
        try (socket;
             BufferedReader reader = new BufferedReader(new InputStreamReader(
                     socket.getInputStream(), StandardCharsets.UTF_8));
             BufferedWriter writer = new BufferedWriter(new OutputStreamWriter(
                     socket.getOutputStream(), StandardCharsets.UTF_8))) {
            socket.setSoTimeout(35_000);
            JsonObject response;
            try {
                String line = readBoundedLine(reader, 65_536);
                if (line == null || line.isEmpty()) {
                    throw new IllegalArgumentException("empty command");
                }
                JsonObject request = JsonParser.parseString(line).getAsJsonObject();
                response = responseFor(request);
            } catch (Exception exception) {
                response = errorResponse("", exception);
            }
            writer.write(GSON.toJson(response));
            writer.newLine();
            writer.flush();
        } catch (Exception exception) {
            RobonixMinecraftMod.LOGGER.warn("Failed to handle local Minecraft command", exception);
        }
    }

    /** Executes a command and preserves the existing id/ok/result response shape. */
    private JsonObject responseFor(JsonObject request) {
        String id = request.has("id") ? request.get("id").getAsString() : "";
        CompletableFuture<JsonObject> future;
        try {
            future = dispatch(request);
        } catch (Exception exception) {
            return errorResponse(id, exception);
        }
        return awaitResponse(
                id,
                future,
                isUnboundedWait(request, PlayerCombatPolicy.chaseUntilDeath()),
                35_000L,
                2_000L,
                pending -> actions.cancel(pending, "command timed out after 35 seconds"));
    }

    /** Awaits one dispatched command and cancels/waits synchronously on timeout. */
    static JsonObject awaitResponse(
            String id,
            CompletableFuture<JsonObject> future,
            boolean unbounded,
            long timeoutMillis,
            long cancelWaitMillis,
            Function<CompletableFuture<JsonObject>, CompletableFuture<Void>> cancelFn
    ) {
        JsonObject response = new JsonObject();
        response.addProperty("type", "response");
        response.addProperty("id", id);
        try {
            JsonObject result = unbounded
                    ? future.get()
                    : future.get(timeoutMillis, TimeUnit.MILLISECONDS);
            response.addProperty("ok", true);
            response.add("result", result);
            return response;
        } catch (TimeoutException exception) {
            if (cancelFn != null) {
                try {
                    cancelFn.apply(future).get(cancelWaitMillis, TimeUnit.MILLISECONDS);
                } catch (Exception cancelError) {
                    RobonixMinecraftMod.LOGGER.warn(
                            "Timed out waiting for action cancellation cleanup", cancelError);
                }
            }
            return errorResponse(id, exception);
        } catch (Exception exception) {
            return errorResponse(id, exception);
        }
    }

    /** Allows opted-in until_death player pursuit to run without the 35s RPC cap. */
    static boolean isUnboundedWait(JsonObject request, boolean chaseUntilDeath) {
        return chaseUntilDeath
                && request.has("cmd")
                && request.get("cmd").isJsonPrimitive()
                && "attack_entity".equals(request.get("cmd").getAsString())
                && request.has("expected_entity")
                && request.get("expected_entity").isJsonPrimitive()
                && "minecraft:player".equals(request.get("expected_entity").getAsString());
    }

    /** Builds one structured protocol error while unwrapping asynchronous failures. */
    private static JsonObject errorResponse(String id, Exception exception) {
        Throwable cause = (exception instanceof CompletionException || exception instanceof ExecutionException)
                && exception.getCause() != null
                ? exception.getCause() : exception;
        JsonObject error = new JsonObject();
        error.addProperty("message", cause.getMessage() == null ? cause.toString() : cause.getMessage());
        JsonObject response = new JsonObject();
        response.addProperty("type", "response");
        response.addProperty("id", id);
        response.addProperty("ok", false);
        response.add("error", error);
        return response;
    }

    /** Routes client commands over the local JSON-lines protocol. */
    private CompletableFuture<JsonObject> dispatch(JsonObject request) {
        String command = requiredString(request, "cmd");
        return switch (command) {
            case "observe" -> observe();
            case "clock" -> minecraftCall(() -> simulationClock.describe(Minecraft.getInstance()));
            case "snapshot" -> CompletableFuture.completedFuture(snapshot());
            case "depth_snapshot" -> CompletableFuture.completedFuture(depthSnapshot());
            case "rgbd_snapshot" -> CompletableFuture.completedFuture(rgbdSnapshot());
            case "lidar_scan" -> lidarScan(
                    request.has("ray_count") ? requiredInt(request, "ray_count") : 180,
                    request.has("range_max") ? request.get("range_max").getAsDouble() : DEFAULT_LIDAR_RANGE_MAX);
            case "lidar_scan_rings" -> lidarScanRings(
                    request.has("ray_count") ? requiredInt(request, "ray_count") : 180,
                    request.has("range_max") ? request.get("range_max").getAsDouble() : DEFAULT_LIDAR_RANGE_MAX,
                    request.has("rings") && request.get("rings").isJsonArray()
                            ? request.getAsJsonArray("rings") : new JsonArray());
            case "rtk_fix" -> rtkFix(
                    request.has("max_range_m") ? request.get("max_range_m").getAsDouble() : 256.0,
                    !request.has("noise_enabled") || requiredBoolean(request, "noise_enabled"));
            case "move" -> request.has("distance")
                    ? control.moveDistance(
                            request.has("direction") ? request.get("direction").getAsString() : "forward",
                            request.get("distance").getAsDouble())
                    : request.has("linear_x") || request.has("linear_y")
                            || request.has("yaw_degrees") || request.has("pitch_degrees")
                    ? control.moveVelocity(
                            request.has("linear_x") ? request.get("linear_x").getAsDouble() : 0.0,
                            request.has("linear_y") ? request.get("linear_y").getAsDouble() : 0.0,
                            request.has("yaw_degrees") ? request.get("yaw_degrees").getAsDouble() : 0.0,
                            request.has("pitch_degrees") ? request.get("pitch_degrees").getAsDouble() : 0.0,
                            request.has("duration_ms") ? request.get("duration_ms").getAsLong() : 1000L,
                            !request.has("auto_step_jump") || requiredBoolean(request, "auto_step_jump"))
                    : control.move(
                            request.has("direction") ? request.get("direction").getAsString() : "forward",
                            request.has("duration_ms") ? request.get("duration_ms").getAsLong() : 500L);
            case "turn" -> control.turn(
                    request.has("degrees") ? request.get("degrees").getAsDouble() : 0.0,
                    request.has("pitch_degrees") ? request.get("pitch_degrees").getAsDouble() : 0.0);
            case "stop" -> control.stop();
            case "elevator_controller_get", "elevator_controller_set" -> ControllerClient.execute(
                    requiredString(request, "dimension"),
                    new BlockPos(requiredInt(request, "x"), requiredInt(request, "y"), requiredInt(request, "z")),
                    command.equals("elevator_controller_set") ? requiredBoolean(request, "powered") : null,
                    doorPositions(request),
                    request.has("door_region") ? DoorRegion.parse(request.getAsJsonObject("door_region")) : null);
            case "redstone_io_get", "redstone_io_set", "redstone_read" -> {
                String dimension = RedstoneIoProtocol.parseOptionalDimension(request);
                BlockPos pos = new BlockPos(
                        requiredInt(request, "x"), requiredInt(request, "y"), requiredInt(request, "z"));
                RedstoneIoProtocol.Op op = switch (command) {
                    case "redstone_io_get" -> RedstoneIoProtocol.Op.IO_GET;
                    case "redstone_io_set" -> RedstoneIoProtocol.Op.IO_SET;
                    case "redstone_read" -> RedstoneIoProtocol.Op.READ;
                    default -> throw new IllegalArgumentException("unsupported redstone command: " + command);
                };
                int power = op == RedstoneIoProtocol.Op.IO_SET
                        ? RedstoneIoProtocol.parsePowerRequest(request) : -1;
                yield RedstoneIoClient.execute(op, dimension, pos, power);
            }
            case "inventory" -> actions.inventory();
            case "select_inventory_item" -> actions.selectInventoryItem(
                    requiredString(request, "item"));
            case "aim_at_block" -> actions.aimAtBlock(
                    requiredInt(request, "x"),
                    requiredInt(request, "y"),
                    requiredInt(request, "z"),
                    requiredString(request, "expected_block"));
            case "interact_point" -> (request.has("relative") && requiredBoolean(request, "relative"))
                    ? actions.interactPointRelative(
                            request.get("forward").getAsDouble(),
                            request.get("left").getAsDouble(),
                            request.get("up").getAsDouble(),
                            request.has("max_reach") ? request.get("max_reach").getAsDouble() : 4.5)
                    : actions.interactPoint(
                            request.get("x").getAsDouble(),
                            request.get("y").getAsDouble(),
                            request.get("z").getAsDouble(),
                            request.has("max_reach") ? request.get("max_reach").getAsDouble() : 4.5);
            case "break_block" -> actions.breakBlock(
                    requiredString(request, "expected_block"),
                    requiredBoolean(request, "collect"));
            case "inspect_route_path" -> actions.inspectRoutePath(
                    requiredDoubleArray(request, "navigation_x"),
                    requiredDoubleArray(request, "navigation_y"),
                    request.has("half_width") ? request.get("half_width").getAsDouble() : 0.35,
                    request.has("sample_spacing") ? request.get("sample_spacing").getAsDouble() : 0.25,
                    request.has("max_blocks") ? requiredInt(request, "max_blocks") : 64);
            case "search_area_for_object" -> actions.searchAreaForObject(
                    requiredDoubleArray(request, "points_xy"),
                    requiredInt(request, "vertical_radius"),
                    requiredStringArray(request, "target_labels", 8),
                    request.get("max_distance_m").getAsDouble(),
                    request.get("timeout_s").getAsDouble(),
                    requiredInt(request, "max_results"),
                    requiredInt(request, "blocks_per_tick"),
                    requiredInt(request, "max_blocks"),
                    requiredInt(request, "los_per_tick"));
            case "attack_entity" -> actions.attackEntity(
                    requiredString(request, "entity_uuid"),
                    requiredString(request, "expected_entity"));
            case "deposit_item" -> actions.depositItem(
                    requiredInt(request, "x"),
                    requiredInt(request, "y"),
                    requiredInt(request, "z"),
                    requiredString(request, "item"),
                    requiredLong(request, "count"));
            case "withdraw_item" -> actions.withdrawItem(
                    requiredInt(request, "x"),
                    requiredInt(request, "y"),
                    requiredInt(request, "z"),
                    requiredString(request, "item"),
                    requiredLong(request, "count"));
            case "inspect_container" -> actions.inspectContainer(
                    requiredInt(request, "x"),
                    requiredInt(request, "y"),
                    requiredInt(request, "z"));
            case "fill_water_bottles" -> actions.fillWaterBottles(
                    requiredInt(request, "x"),
                    requiredInt(request, "y"),
                    requiredInt(request, "z"),
                    requiredLong(request, "count"));
            case "poll_chat" -> chatBridge.poll(
                    request.has("limit") ? requiredInt(request, "limit") : 16);
            case "send_chat" -> chatBridge.send(requiredString(request, "message"));
            default -> CompletableFuture.failedFuture(
                    new IllegalArgumentException("unsupported command: " + command));
        };
    }

    private static List<BlockPos> doorPositions(JsonObject request) {
        if (!request.has("doors")) return List.of();
        var values = request.getAsJsonArray("doors");
        if (values.size() > 16) throw new IllegalArgumentException("at most 16 door blocks may be observed");
        var positions = new java.util.ArrayList<BlockPos>();
        for (var value : values) {
            var position = value.getAsJsonObject();
            positions.add(new BlockPos(requiredInt(position, "x"), requiredInt(position, "y"), requiredInt(position, "z")));
        }
        return List.copyOf(positions);
    }

    /** Run one small world query on the client thread. */
    private static CompletableFuture<JsonObject> minecraftCall(Callable<JsonObject> call) {
        CompletableFuture<JsonObject> result = new CompletableFuture<>();
        Minecraft.getInstance().execute(() -> {
            try {
                result.complete(call.call());
            } catch (Exception exception) {
                result.completeExceptionally(exception);
            }
        });
        return result;
    }

    /** Computes the simulated onboard RTK GNSS fix for the local rover client. */
    private CompletableFuture<JsonObject> rtkFix(double maxRangeM, boolean noiseEnabled) {
        if (!Double.isFinite(maxRangeM) || maxRangeM <= 0.0 || maxRangeM > 4096.0) {
            return CompletableFuture.failedFuture(
                    new IllegalArgumentException("max_range_m must be finite and within (0, 4096]"));
        }
        return minecraftCall(() -> {
            Minecraft minecraft = Minecraft.getInstance();
            if (minecraft.level == null || minecraft.player == null) {
                throw new IllegalStateException("Minecraft client is not in a world");
            }
            String dim = minecraft.level.dimension().location().toString();
            var stations = RtkClientCache.stationsFor(dim);
            long captureNanos = simulationClock.capture(minecraft).simTimeNanos();
            var fix = RtkPhysics.computeFix(
                    minecraft.level, minecraft.player, stations, maxRangeM, noiseEnabled,
                    captureNanos / 1_000_000_000.0);
            JsonObject result = new JsonObject();
            result.add("rtkFix", fix.toJson());
            result.addProperty("simTimeNanos", captureNanos);
            result.addProperty("dimension", dim);
            return result;
        });
    }

    /** Schedules observation creation on the Minecraft client thread. */
    private CompletableFuture<JsonObject> observe() {
        return minecraftCall(() -> ObservationFactory.create(Minecraft.getInstance(), simulationClock));
    }

    /** Schedules single-scan collision raycasts on the Minecraft client thread. */
    private CompletableFuture<JsonObject> lidarScan(int rayCount, double rangeMax) {
        return minecraftCall(() -> LidarScan.capture(
                Minecraft.getInstance(), simulationClock, rayCount, rangeMax));
    }

    /** Schedules per-ring collision raycasts on the Minecraft client thread. */
    private CompletableFuture<JsonObject> lidarScanRings(
            int rayCount, double rangeMax, JsonArray rawRings
    ) {
        var rings = new java.util.ArrayList<LidarScan.Ring>();
        for (var element : rawRings) {
            if (!element.isJsonObject()) {
                throw new IllegalArgumentException("each lidar ring must be an object");
            }
            JsonObject ring = element.getAsJsonObject();
            if (!ring.has("height_m")) {
                throw new IllegalArgumentException("each lidar ring needs height_m");
            }
            rings.add(new LidarScan.Ring(
                    requiredString(ring, "name"),
                    ring.get("height_m").getAsDouble()));
        }
        return minecraftCall(() -> LidarScan.captureRings(
                Minecraft.getInstance(), simulationClock, rayCount, rangeMax, rings));
    }

    /** Returns the latest encoded framebuffer using the existing rendered-view shape. */
    private JsonObject snapshot() {
        FrameCapture.Frame frame = frameCapture.latest();
        if (frame == null) {
            throw new IllegalStateException("no rendered frame is available yet");
        }
        JsonObject result = new JsonObject();
        result.add("renderedView", renderedView(frame));
        return result;
    }

    /** Returns the latest linearized little-endian 32FC1 depth image. */
    private JsonObject depthSnapshot() {
        DepthCapture.Frame frame = depthCapture.latest();
        if (frame == null) {
            throw new IllegalStateException("no rendered depth frame is available yet");
        }
        JsonObject result = new JsonObject();
        result.add("depthView", depthView(frame));
        return result;
    }

    /** Return only a capture-time-matched RGB/depth pair. */
    private JsonObject rgbdSnapshot() {
        MatchedRgbd matched = selectMatchedRgbd(frameCapture.recent(), depthCapture.recent());
        if (matched == null) {
            throw new IllegalStateException(
                    "latest RGB and depth frames do not share a render frame");
        }
        JsonObject result = new JsonObject();
        result.add("renderedView", renderedView(matched.rgb()));
        result.add("depthView", depthView(matched.depth()));
        return result;
    }

    /** Selects the newest pair sharing a non-zero renderFrameId (testable without Minecraft). */
    static MatchedRgbd selectMatchedRgbd(
            List<FrameCapture.Frame> rgbFrames,
            List<DepthCapture.Frame> depthFrames
    ) {
        FrameCapture.Frame rgbFrame = null;
        DepthCapture.Frame depthFrame = null;
        for (FrameCapture.Frame candidateRgb : rgbFrames) {
            for (DepthCapture.Frame candidateDepth : depthFrames) {
                if (candidateRgb.renderFrameId() != 0L
                        && candidateRgb.renderFrameId() == candidateDepth.renderFrameId()
                        && (rgbFrame == null
                        || candidateRgb.renderFrameId() > rgbFrame.renderFrameId())) {
                    rgbFrame = candidateRgb;
                    depthFrame = candidateDepth;
                }
            }
        }
        return (rgbFrame == null || depthFrame == null) ? null : new MatchedRgbd(rgbFrame, depthFrame);
    }

    record MatchedRgbd(FrameCapture.Frame rgb, DepthCapture.Frame depth) {}

    private static JsonObject renderedView(FrameCapture.Frame frame) {
        JsonObject image = new JsonObject();
        image.addProperty("mimeType", "image/jpeg");
        image.addProperty("dataUrl", "data:image/jpeg;base64,"
                + Base64.getEncoder().encodeToString(frame.data()));
        JsonObject view = new JsonObject();
        view.addProperty("schemaVersion", 1);
        view.addProperty("type", "first_person_rendered");
        view.addProperty("width", frame.width());
        view.addProperty("height", frame.height());
        view.addProperty("renderFrameId", frame.renderFrameId());
        view.addProperty("tickId", frame.tickId());
        view.addProperty("partialTick", frame.partialTick());
        view.addProperty("simTimeNanos", frame.simTimeNanos());
        view.addProperty("captureSequence", frame.captureSequence());
        view.addProperty("timestampMs", frame.timestampMs());
        addCaptureClock(view, frame.hostClock());
        view.add("image", image);
        return view;
    }

    private static JsonObject depthView(DepthCapture.Frame frame) {
        JsonObject image = new JsonObject();
        image.addProperty("encoding", "32FC1");
        image.addProperty("dataUrl", "data:application/octet-stream;base64,"
                + Base64.getEncoder().encodeToString(frame.data()));
        JsonObject view = new JsonObject();
        view.addProperty("schemaVersion", 1);
        view.addProperty("type", "first_person_depth");
        view.addProperty("width", frame.width());
        view.addProperty("height", frame.height());
        view.addProperty("renderFrameId", frame.renderFrameId());
        view.addProperty("tickId", frame.tickId());
        view.addProperty("partialTick", frame.partialTick());
        view.addProperty("simTimeNanos", frame.simTimeNanos());
        view.addProperty("captureSequence", frame.captureSequence());
        view.addProperty("timestampMs", frame.timestampMs());
        addCaptureClock(view, frame.hostClock());
        view.addProperty("verticalFovDeg", frame.verticalFovDeg());
        view.addProperty("unit", "metre");
        view.add("image", image);
        return view;
    }

    /** Keep the shared capture marker separate from each encoder's wall timestamp. */
    private static void addCaptureClock(JsonObject view, CaptureClock.Sample clock) {
        view.addProperty("captureSessionId", clock.sessionId());
        view.addProperty("captureElapsedNanos", clock.elapsedNanos());
        view.addProperty("captureReferenceMs", clock.referenceMs());
        view.addProperty("captureReferenceUncertaintyNanos", clock.uncertaintyNanos());
    }

    /** Reads a required string property from an incoming request. */
    private static String requiredString(JsonObject request, String name) {
        if (!request.has(name)
                || !request.get(name).isJsonPrimitive()
                || !request.getAsJsonPrimitive(name).isString()) {
            throw new IllegalArgumentException("missing string field: " + name);
        }
        return request.get(name).getAsString();
    }

    /** Reads a required exact integer property without accepting fractional coordinates. */
    private static int requiredInt(JsonObject request, String name) {
        long value = requiredLong(request, name);
        if (value < Integer.MIN_VALUE || value > Integer.MAX_VALUE) {
            throw new IllegalArgumentException("integer field is outside int32 range: " + name);
        }
        return (int) value;
    }

    /** Reads a required integral JSON number without silently rounding it. */
    private static long requiredLong(JsonObject request, String name) {
        if (!request.has(name)
                || !request.get(name).isJsonPrimitive()
                || !request.getAsJsonPrimitive(name).isNumber()) {
            throw new IllegalArgumentException("missing integer field: " + name);
        }
        try {
            return request.get(name).getAsBigDecimal().longValueExact();
        } catch (ArithmeticException exception) {
            throw new IllegalArgumentException("field must be an exact integer: " + name, exception);
        }
    }

    /** Reads a finite JSON number array without accepting strings or nulls. */
    private static double[] requiredDoubleArray(JsonObject request, String name) {
        if (!request.has(name) || !request.get(name).isJsonArray()) {
            throw new IllegalArgumentException("missing number array field: " + name);
        }
        JsonArray array = request.getAsJsonArray(name);
        double[] values = new double[array.size()];
        for (int index = 0; index < array.size(); index++) {
            if (!array.get(index).isJsonPrimitive() || !array.get(index).getAsJsonPrimitive().isNumber()) {
                throw new IllegalArgumentException("array must contain only numbers: " + name);
            }
            double value = array.get(index).getAsDouble();
            if (!Double.isFinite(value)) {
                throw new IllegalArgumentException("array contains a non-finite number: " + name);
            }
            values[index] = value;
        }
        return values;
    }

    /** Reads a required array of non-empty strings within a maximum length. */
    private static String[] requiredStringArray(JsonObject request, String name, int maxLength) {
        if (!request.has(name) || !request.get(name).isJsonArray()) {
            throw new IllegalArgumentException("missing string array field: " + name);
        }
        JsonArray array = request.getAsJsonArray(name);
        if (array.size() > maxLength) {
            throw new IllegalArgumentException("string array field has too many entries: " + name);
        }
        String[] values = new String[array.size()];
        for (int index = 0; index < array.size(); index++) {
            if (!array.get(index).isJsonPrimitive()
                    || !array.get(index).getAsJsonPrimitive().isString()
                    || array.get(index).getAsString().isEmpty()) {
                throw new IllegalArgumentException(
                        "array must contain only non-empty strings: " + name);
            }
            values[index] = array.get(index).getAsString();
        }
        return values;
    }

    /** Reads a required JSON boolean without accepting strings or numbers. */
    private static boolean requiredBoolean(JsonObject request, String name) {
        if (!request.has(name)
                || !request.get(name).isJsonPrimitive()
                || !request.getAsJsonPrimitive(name).isBoolean()) {
            throw new IllegalArgumentException("missing boolean field: " + name);
        }
        return request.get(name).getAsBoolean();
    }

    /** Reads one line without allowing BufferedReader to allocate beyond the limit. */
    static String readBoundedLine(BufferedReader reader, int limit) throws IOException {
        StringBuilder line = new StringBuilder(Math.min(limit, 1024));
        while (line.length() <= limit) {
            int value = reader.read();
            if (value == -1) {
                return line.isEmpty() ? null : line.toString();
            }
            if (value == '\n') {
                int length = line.length();
                if (length > 0 && line.charAt(length - 1) == '\r') {
                    line.setLength(length - 1);
                }
                return line.toString();
            }
            line.append((char) value);
        }
        throw new IllegalArgumentException("command exceeds " + limit + " characters");
    }

    /** Parses the command port, falling back to DEFAULT_PORT if invalid. */
    static int parsePort(String raw) {
        try {
            int value = Integer.parseInt(raw);
            if (value < 1 || value > 65_535) {
                RobonixMinecraftMod.LOGGER.error(
                        "Invalid RBNX_MINECRAFT_MOD_PORT={} (outside 1..65535); falling back to {}",
                        raw, DEFAULT_PORT);
                return DEFAULT_PORT;
            }
            return value;
        } catch (NumberFormatException exception) {
            RobonixMinecraftMod.LOGGER.error(
                    "Invalid RBNX_MINECRAFT_MOD_PORT={} (not an integer); falling back to {}",
                    raw, DEFAULT_PORT, exception);
            return DEFAULT_PORT;
        }
    }

    /** Reads the local command port, falling back to DEFAULT_PORT if invalid. */
    private static int envPort() {
        return parsePort(System.getenv().getOrDefault(
                "RBNX_MINECRAFT_MOD_PORT", String.valueOf(DEFAULT_PORT)));
    }

    /** Closes the listener and interrupts outstanding connection workers. */
    @Override
    public void close() {
        ServerSocket socket = serverSocket;
        if (socket != null) {
            try {
                socket.close();
            } catch (IOException exception) {
                RobonixMinecraftMod.LOGGER.debug("Command listener was already closed", exception);
            }
        }
        connections.shutdownNow();
    }
}
