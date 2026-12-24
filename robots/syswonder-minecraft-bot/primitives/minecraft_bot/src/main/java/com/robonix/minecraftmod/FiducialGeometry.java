// SPDX-License-Identifier: MulanPSL-2.0
package com.robonix.minecraftmod;

import net.minecraft.core.BlockPos;
import net.minecraft.core.Direction;

/** Pure ENU geometry helpers for wall-mounted fiducial markers (testable without MC bootstrap). */
final class FiducialGeometry {
    private FiducialGeometry() {}

    /** Exact ENU coordinates (east=mcX, north=-mcZ, up=mcY) of the plaque's visible front surface center. */
    static double[] plaqueCenterEnu(BlockPos pos, Direction facing) {
        double mcX = pos.getX() + 0.5;
        double mcY = pos.getY() + 0.5;
        double mcZ = pos.getZ() + 0.5;
        switch (facing) {
            case NORTH -> mcZ = pos.getZ() + 15.0 / 16.0;
            case SOUTH -> mcZ = pos.getZ() + 1.0 / 16.0;
            case EAST -> mcX = pos.getX() + 1.0 / 16.0;
            case WEST -> mcX = pos.getX() + 15.0 / 16.0;
            default -> {}
        }
        return new double[] {mcX, -mcZ, mcY};
    }

    /** Outward wall normal yaw in ENU (0=+East, +pi/2=+North, -pi/2=-North, pi=-East). */
    static double facingToEnuYaw(Direction facing) {
        return switch (facing) {
            case EAST -> 0.0;
            case NORTH -> Math.PI / 2.0;
            case SOUTH -> -Math.PI / 2.0;
            case WEST -> Math.PI;
            default -> 0.0;
        };
    }
}
