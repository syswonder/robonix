// SPDX-License-Identifier: MulanPSL-2.0
package com.robonix.minecraftmod;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;

import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import java.util.List;
import net.minecraft.core.BlockPos;
import net.minecraft.core.Direction;
import net.minecraft.nbt.CompoundTag;
import org.junit.Test;

/** Unit tests for RTK simulation, caches, persistence, indoor mapper, fiducials, and elevator survey JSON. */
public final class RtkAndFiducialTest {
    @Test
    public void solveFixClassifiesFixedFloatSingleAndNoFix() {
        var station = new RtkStationSavedData.Station("rtk_1", 0, 64, 0);
        var stations = List.of(station);

        var fixed = RtkPhysics.solveFix(10.5, 64.0, -5.5, 0.0, 0.85, stations, 256.0, false, 1L, 12.0);
        assertTrue(fixed.valid());
        assertEquals("RTK_FIXED", fixed.fixType());
        assertEquals(RtkPhysics.FIX_RTK_FIXED, fixed.fixCode());
        assertEquals(10.5, fixed.east(), 1e-9);
        assertEquals(5.5, fixed.north(), 1e-9);
        assertEquals("rtk_1", fixed.baseId());

        var flt = RtkPhysics.solveFix(10.5, 64.0, -5.5, 0.0, 0.40, stations, 256.0, false, 1L, 12.0);
        assertTrue(flt.valid());
        assertEquals("RTK_FLOAT", flt.fixType());

        var single = RtkPhysics.solveFix(10.5, 64.0, -5.5, 0.0, 0.80, List.of(), 256.0, false, 1L, 12.0);
        assertTrue(single.valid());
        assertEquals("SINGLE_GNSS", single.fixType());

        var noFix = RtkPhysics.solveFix(10.5, 64.0, -5.5, 0.0, 0.05, stations, 256.0, false, 1L, 12.0);
        assertFalse(noFix.valid());
        assertEquals("NO_FIX", noFix.fixType());

        var losFixed = RtkPhysics.solveFix(
                10.5, 64.0, -5.5, 0.0, 0.05, true, 12.0, "rtk_1", stations, 256.0, false, 1L, 12.0);
        assertTrue(losFixed.valid());
        assertEquals("RTK_FIXED", losFixed.fixType());
        assertEquals("rtk_1", losFixed.baseId());

        var noisy = RtkPhysics.solveFix(10.5, 64.0, -5.5, 0.0, 0.85, stations, 256.0, true, 42L, 12.0);
        assertTrue(Math.abs(noisy.east() - 10.5) <= 2.5 * noisy.sigmaXY() + 1e-9);
        assertTrue(Math.abs(noisy.north() - 5.5) <= 2.5 * noisy.sigmaXY() + 1e-9);
        assertTrue(Math.abs(noisy.up() - 64.0) <= 2.5 * noisy.sigmaZ() + 1e-9);
    }

    @Test
    public void minecraftYawToEnuRadMatchesCardinals() {
        assertEquals(-Math.PI / 2.0, RtkPhysics.minecraftYawToEnuRad(0.0f), 1e-6);
        assertEquals(0.0, RtkPhysics.minecraftYawToEnuRad(-90.0f), 1e-6);
        assertEquals(Math.PI / 2.0, RtkPhysics.minecraftYawToEnuRad(180.0f), 1e-6);
        assertEquals(Math.PI, Math.abs(RtkPhysics.minecraftYawToEnuRad(90.0f)), 1e-6);
    }

    @Test
    public void rtkClientCacheUpdateAndClear() {
        RtkClientCache.clear();
        var station = new RtkStationSavedData.Station("rtk_1", 1, 64, 2);
        RtkClientCache.update("minecraft:overworld", List.of(station));
        assertEquals(1, RtkClientCache.stationsFor("minecraft:overworld").size());
        assertTrue(RtkClientCache.stationsFor("minecraft:the_nether").isEmpty());
        assertThrows(UnsupportedOperationException.class,
                () -> RtkClientCache.stationsFor("minecraft:overworld").add(station));
        RtkClientCache.clear();
        assertTrue(RtkClientCache.stationsFor("minecraft:overworld").isEmpty());
    }

    @Test
    public void rtkStationSavedDataAddRemoveAndNbtRoundTrip() {
        RtkStationSavedData data = new RtkStationSavedData();
        String first = data.addStation(new BlockPos(10, 64, -20));
        String second = data.addStation(new BlockPos(30, 65, -40));
        assertEquals("rtk_1", first);
        assertEquals("rtk_2", second);
        assertEquals("rtk_1", data.addStation(new BlockPos(10, 64, -20)));

        assertTrue(data.removeStation(new BlockPos(10, 64, -20)));
        assertEquals("rtk_1", data.addStation(new BlockPos(15, 64, -25)));

        CompoundTag saved = data.save(new CompoundTag());
        RtkStationSavedData reloaded = RtkStationSavedData.load(saved);
        assertEquals(2, reloaded.listStations().size());
    }

    @Test
    public void indoorMapperTrackerComputesRelativePoseAndClears() {
        IndoorMapperTracker.clear();
        assertNull(IndoorMapperTracker.latestMark());
        var anchor = new IndoorMapperTracker.Anchor("minecraft:overworld", 100.0, 200.0, 64.0, 10.0, 64.0, -20.0, 1L);

        var anchored = IndoorMapperTracker.computeRelativePose(
                anchor, "minecraft:overworld", 13.0, 68.0, -24.0, -90.0f, 5.0);
        assertTrue(anchored.anchored());
        assertEquals(103.0, anchored.east(), 1e-9);
        assertEquals(204.0, anchored.north(), 1e-9);
        assertEquals(68.0, anchored.up(), 1e-9);
        assertEquals(3.0, anchored.odomDx(), 1e-9);
        assertEquals(4.0, anchored.odomDy(), 1e-9);

        var mismatch = IndoorMapperTracker.computeRelativePose(
                anchor, "minecraft:the_nether", 13.0, 68.0, -24.0, -90.0f, 5.0);
        assertFalse(mismatch.anchored());
        assertEquals(13.0, mismatch.east(), 1e-9);
        assertEquals(24.0, mismatch.north(), 1e-9);
    }

    @Test
    public void fiducialPlaqueCenterEnuAndFacingYaw() {
        BlockPos pos = new BlockPos(4, 65, 8);
        assertEquals(0.0, FiducialGeometry.facingToEnuYaw(Direction.EAST), 1e-9);
        assertEquals(Math.PI / 2.0, FiducialGeometry.facingToEnuYaw(Direction.NORTH), 1e-9);
        assertEquals(-Math.PI / 2.0, FiducialGeometry.facingToEnuYaw(Direction.SOUTH), 1e-9);
        assertEquals(Math.PI, FiducialGeometry.facingToEnuYaw(Direction.WEST), 1e-9);

        double[] northCenter = FiducialGeometry.plaqueCenterEnu(pos, Direction.NORTH);
        assertEquals(4.5, northCenter[0], 1e-9);
        assertEquals(-(8.0 + 15.0 / 16.0), northCenter[1], 1e-9);
        assertEquals(65.5, northCenter[2], 1e-9);
    }

    @Test
    public void elevatorFloorSurveyExtraJsonComputesEnuBoxes() {
        ElevatorSavedData data = new ElevatorSavedData();
        ElevatorSavedData.ElevatorRecord rec = data.registerStation(new BlockPos(0, 63, 0), Direction.EAST);
        data.registerStation(new BlockPos(0, 71, 0), Direction.EAST);

        JsonObject extra = rec.floorSurveyExtraJson(rec.floors.get(0));
        assertEquals(rec.id, extra.get("elevator_id").getAsString());
        assertEquals("1F", extra.get("floor_label").getAsString());
        assertEquals(64, extra.get("elevation_y").getAsInt());
        JsonArray cabin = extra.getAsJsonArray("cabin_bounds_enu");
        assertEquals(4, cabin.size());
        assertEquals(2.0, cabin.get(0).getAsDouble(), 1e-6);
        assertEquals(5.0, cabin.get(1).getAsDouble(), 1e-6);
        assertEquals(2, extra.getAsJsonArray("floors").size());
    }
}
