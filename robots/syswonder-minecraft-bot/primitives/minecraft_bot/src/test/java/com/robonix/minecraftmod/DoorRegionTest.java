// SPDX-License-Identifier: MulanPSL-2.0
package com.robonix.minecraftmod;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertThrows;

import com.google.gson.JsonParser;
import net.minecraft.core.BlockPos;
import org.junit.Test;

/** Unit tests for DoorRegion JSON parsing and bounds validation. */
public final class DoorRegionTest {
    @Test
    public void parseValidRegionAndComputeBounds() {
        DoorRegion region = DoorRegion.parse(JsonParser.parseString(
                "{\"dimension\":\"minecraft:overworld\",\"min\":[10,64,20],\"max\":[11,66,20],\"closed_block\":\"minecraft:glass\"}")
                .getAsJsonObject());
        assertEquals("minecraft:overworld", region.dimension());
        assertEquals(new BlockPos(10, 64, 20), region.min());
        assertEquals(new BlockPos(11, 66, 20), region.max());
        assertEquals("minecraft:glass", region.closedBlock());
    }

    @Test
    public void rejectsInvalidBoundsVolumeAndNonIntegers() {
        assertThrows(IllegalArgumentException.class, () -> DoorRegion.parse(JsonParser.parseString(
                "{\"dimension\":\"minecraft:overworld\",\"min\":[12,64,20],\"max\":[11,66,20],\"closed_block\":\"minecraft:glass\"}")
                .getAsJsonObject()));
        assertThrows(IllegalArgumentException.class, () -> DoorRegion.parse(JsonParser.parseString(
                "{\"dimension\":\"minecraft:overworld\",\"min\":[0,0,0],\"max\":[16,16,16],\"closed_block\":\"minecraft:glass\"}")
                .getAsJsonObject()));
        assertThrows(IllegalArgumentException.class, () -> DoorRegion.parse(JsonParser.parseString(
                "{\"dimension\":\"minecraft:overworld\",\"min\":[0,3000,0],\"max\":[0,3000,0],\"closed_block\":\"minecraft:glass\"}")
                .getAsJsonObject()));
        assertThrows(IllegalArgumentException.class, () -> DoorRegion.parse(JsonParser.parseString(
                "{\"dimension\":\"minecraft:overworld\",\"min\":[1.5,64,20],\"max\":[2,66,20],\"closed_block\":\"minecraft:glass\"}")
                .getAsJsonObject()));
        assertThrows(IllegalArgumentException.class, () -> DoorRegion.parse(JsonParser.parseString(
                "{\"min\":[10,64,20],\"max\":[11,66,20],\"closed_block\":\"minecraft:glass\"}")
                .getAsJsonObject()));
    }
}
