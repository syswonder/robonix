// SPDX-License-Identifier: MulanPSL-2.0
package com.robonix.minecraftmod;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import net.minecraft.core.BlockPos;
import net.minecraft.core.Direction;
import net.minecraft.nbt.CompoundTag;
import org.junit.Test;

/** Unit tests for ElevatorSavedData grouping, floor resolution, reload recovery, and removal reconciliation. */
public final class ElevatorSavedDataTest {
    @Test
    public void registerStationGroupsColumnAndSortsFloors() {
        ElevatorSavedData data = new ElevatorSavedData();
        data.registerStation(new BlockPos(10, 71, -4), Direction.EAST);
        data.registerStation(new BlockPos(10, 63, -4), Direction.EAST);
        ElevatorSavedData.ElevatorRecord rec = data.registerStation(new BlockPos(10, 79, -4), Direction.EAST);

        assertEquals(1, data.listElevators().size());
        assertEquals("elev_10_-4", rec.id);
        assertEquals(3, rec.floors.size());
        assertEquals("1F", rec.floors.get(0).label);
        assertEquals(64, rec.floors.get(0).floorY());
        assertEquals("2F", rec.floors.get(1).label);
        assertEquals(72, rec.floors.get(1).floorY());
        assertEquals("3F", rec.floors.get(2).label);
        assertEquals(80, rec.floors.get(2).floorY());

        data.removeStation(new BlockPos(10, 71, -4));
        assertEquals(2, data.getById(rec.id).floors.size());
        assertEquals("2F", data.getById(rec.id).floors.get(1).label);

        data.removeStation(new BlockPos(10, 63, -4));
        data.removeStation(new BlockPos(10, 79, -4));
        assertTrue(data.listElevators().isEmpty());
    }

    @Test
    public void resolveFloorPrioritizesExactMatchOverSuffixAndSupportsAliases() {
        ElevatorSavedData data = new ElevatorSavedData();
        ElevatorSavedData.ElevatorRecord rec = null;
        for (int i = 0; i < 12; i++) {
            rec = data.registerStation(new BlockPos(0, 60 + i * 4, 0), Direction.NORTH);
        }
        assertNotNull(rec);
        assertEquals("12F", rec.resolveFloor("12F").label);
        assertEquals("12F", rec.resolveFloor("12").label);
        assertEquals("2F", rec.resolveFloor("2").label);
        assertEquals("2F", rec.resolveFloor("2楼").label); // i18n-ok: Chinese floor alias
        assertEquals("2F", rec.resolveFloor("2层").label); // i18n-ok: Chinese floor alias
        assertEquals("2F", rec.resolveFloor("floor2").label);
        assertEquals("2F", rec.resolveFloor("f2").label);
        assertNull(rec.resolveFloor(""));
        assertNull(rec.resolveFloor("99F"));
        assertNull(rec.resolveFloor("unknown_2f"));
    }

    @Test
    public void saveAndLoadSettlesInFlightRideAndMarksResync() {
        ElevatorSavedData data = new ElevatorSavedData();
        data.registerStation(new BlockPos(5, 63, 5), Direction.SOUTH);
        ElevatorSavedData.ElevatorRecord rec = data.registerStation(new BlockPos(5, 71, 5), Direction.SOUTH);
        rec.currentY = 69;
        rec.targetY = 72;
        rec.moving = true;
        rec.doorOpen = true;
        rec.openOnArrival = true;
        rec.stepCooldownTicks = 3;

        CompoundTag saved = data.save(new CompoundTag());
        ElevatorSavedData reloaded = ElevatorSavedData.load(saved);
        ElevatorSavedData.ElevatorRecord after = reloaded.getById(rec.id);

        assertNotNull(after);
        assertFalse(after.moving);
        assertFalse(after.doorOpen);
        assertFalse(after.openOnArrival);
        assertEquals(0, after.stepCooldownTicks);
        assertEquals(72, after.currentY);
        assertEquals(72, after.targetY);
        assertTrue(after.needsResync);
        assertEquals(69, after.resyncClearY);

        ElevatorSavedData idleReload = ElevatorSavedData.load(reloaded.save(new CompoundTag()));
        ElevatorSavedData.ElevatorRecord idleAfter = idleReload.getById(rec.id);
        assertFalse(idleAfter.needsResync);
        assertEquals(Integer.MIN_VALUE, idleAfter.resyncClearY);
    }

    @Test
    public void removeStationWhileMovingRedirectsTargetToNearestRemainingFloor() {
        ElevatorSavedData data = new ElevatorSavedData();
        data.registerStation(new BlockPos(2, 63, 2), Direction.EAST);
        data.registerStation(new BlockPos(2, 71, 2), Direction.EAST);
        ElevatorSavedData.ElevatorRecord rec = data.registerStation(new BlockPos(2, 79, 2), Direction.EAST);
        rec.currentY = 70;
        rec.targetY = 80;
        rec.moving = true;

        data.removeStation(new BlockPos(2, 79, 2));
        assertTrue(rec.moving);
        assertEquals(72, rec.targetY);
    }

    @Test
    public void removeCurrentStationWhenIdleSchedulesResync() {
        ElevatorSavedData data = new ElevatorSavedData();
        data.registerStation(new BlockPos(3, 63, 3), Direction.WEST);
        ElevatorSavedData.ElevatorRecord rec = data.registerStation(new BlockPos(3, 71, 3), Direction.WEST);
        rec.currentY = 72;
        rec.targetY = 72;
        rec.doorOpen = true;
        rec.moving = false;

        data.removeStation(new BlockPos(3, 71, 3));
        assertEquals(64, rec.currentY);
        assertEquals(64, rec.targetY);
        assertFalse(rec.doorOpen);
        assertTrue(rec.needsResync);
        assertEquals(72, rec.resyncClearY);
    }

    @Test
    public void localPosRespectsAllHorizontalFacings() {
        ElevatorSavedData data = new ElevatorSavedData();
        ElevatorSavedData.ElevatorRecord east = data.registerStation(new BlockPos(0, 63, 0), Direction.EAST);
        ElevatorSavedData.ElevatorRecord north = data.registerStation(new BlockPos(10, 63, 10), Direction.NORTH);
        ElevatorSavedData.ElevatorRecord south = data.registerStation(new BlockPos(20, 63, 20), Direction.SOUTH);
        ElevatorSavedData.ElevatorRecord west = data.registerStation(new BlockPos(30, 63, 30), Direction.WEST);

        assertEquals(new BlockPos(2, 64, 1), east.localPos(2, 1, 64));
        assertEquals(new BlockPos(11, 64, 8), north.localPos(2, 1, 64));
        assertEquals(new BlockPos(19, 64, 22), south.localPos(2, 1, 64));
        assertEquals(new BlockPos(28, 64, 29), west.localPos(2, 1, 64));
    }
}
