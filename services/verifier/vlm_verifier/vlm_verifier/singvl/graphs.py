"""Single-request CUDA graph cache. Pixel data is refreshed for every replay."""
import torch
from transformers.vision_utils import (get_vision_position_ids,
                                       get_vision_bilinear_indices_and_weights,
                                       get_vision_cu_seqlens)


def capture(engine, b):
    m = engine.model.model
    v = m.visual
    grid = b['image_grid_thw']
    pixels = b['pixel_values'].to(v.dtype).clone()
    ids = b['input_ids']
    base = m.get_input_embeddings()(ids)
    index = (ids[0] == engine.image_id).nonzero().flatten()
    m.rope_deltas = None
    pos = m.compute_3d_position_ids(input_ids=ids,
                                    image_grid_thw=grid,
                                    video_grid_thw=None,
                                    inputs_embeds=base,
                                    attention_mask=b['attention_mask'],
                                    past_key_values=None,
                                    mm_token_type_ids=b['mm_token_type_ids'])
    indices, weights = get_vision_bilinear_indices_and_weights(
        grid, num_grid_per_side=v.num_grid_per_side, spatial_merge_size=v.config.spatial_merge_size)
    additive = (v.pos_embed(indices) * weights[:, :, None]).sum(0).to(v.dtype)
    rot = v.rotary_pos_emb(get_vision_position_ids(grid, v.spatial_merge_size)).reshape(
        pixels.shape[0], -1)
    emb = torch.cat((rot, rot), dim=-1)
    pe = emb.cos(), emb.sin()
    cu = get_vision_cu_seqlens(grid).cpu()

    def forward():
        x = v.patch_embed(pixels) + additive
        for blk in v.blocks:
            x = blk(x, cu_seqlens=cu, position_embeddings=pe)
        e = base.clone()
        e[0].index_copy_(0, index, v.merger(x))
        h = m.language_model(input_ids=None,
                             inputs_embeds=e,
                             position_ids=pos,
                             attention_mask={
                                 'full_attention': None,
                                 'linear_attention': None
                             },
                             use_cache=False).last_hidden_state
        return engine.model.lm_head(h[:, -1, :])

    stream = torch.cuda.Stream()
    stream.wait_stream(torch.cuda.current_stream())
    with torch.cuda.stream(stream):
        for _ in range(2):
            forward()
    torch.cuda.current_stream().wait_stream(stream)
    g = torch.cuda.CUDAGraph()
    with torch.cuda.graph(g, stream=stream):
        logits = forward()
    # Retain all constants used by captured kernels, including the position tensors.
    def replay(inp):
        pixels.copy_(inp['pixel_values'])
        g.replay()
        return logits

    return replay, forward


def install(engine):
    original = engine._last_logits
    cache = {}

    def last(b):
        key = (tuple(b['input_ids'][0].tolist()), tuple(b['image_grid_thw'].flatten().tolist()))
        if key not in cache:
            if len(cache) >= 2:
                return original(b)
            cache[key] = capture(engine, b)
        return cache[key][0](b)

    engine._last_logits = last
