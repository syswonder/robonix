// SPDX-License-Identifier: MulanPSL-2.0
package com.robonix.minecraftmod;

import net.minecraft.world.item.BlockItem;
import net.minecraft.world.item.CreativeModeTabs;
import net.minecraft.world.item.Item;
import net.minecraft.world.level.block.Block;
import net.minecraft.world.level.block.state.BlockBehaviour;
import net.minecraftforge.event.BuildCreativeModeTabContentsEvent;
import net.minecraftforge.registries.DeferredRegister;
import net.minecraftforge.registries.ForgeRegistries;
import net.minecraftforge.registries.RegistryObject;

/** Registers the generic Robonix redstone I/O block and item. */
public final class RedstoneIoRegistry {
    public static final DeferredRegister<Block> BLOCKS = DeferredRegister.create(
            ForgeRegistries.BLOCKS, RobonixMinecraftMod.MOD_ID);
    public static final DeferredRegister<Item> ITEMS = DeferredRegister.create(
            ForgeRegistries.ITEMS, RobonixMinecraftMod.MOD_ID);

    public static final RegistryObject<RedstoneIoBlock> REDSTONE_IO = BLOCKS.register(
            "redstone_io", () -> new RedstoneIoBlock(
                    BlockBehaviour.Properties.of().strength(3.5F)
                            .isRedstoneConductor((state, level, pos) -> false)));

    public static final RegistryObject<Item> REDSTONE_IO_ITEM = ITEMS.register(
            "redstone_io", () -> new BlockItem(REDSTONE_IO.get(), new Item.Properties()));

    private RedstoneIoRegistry() {}

    public static void addCreative(BuildCreativeModeTabContentsEvent event) {
        if (event.getTabKey() == CreativeModeTabs.REDSTONE_BLOCKS) {
            event.accept(REDSTONE_IO_ITEM);
        }
    }
}
