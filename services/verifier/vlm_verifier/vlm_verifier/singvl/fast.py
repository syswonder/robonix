import ctypes as ct
import torch
from pathlib import Path
from transformers.models.qwen3_5.modeling_qwen3_5 import l2norm

lib = ct.CDLL(str(Path(__file__).resolve().parents[2] / 'rbnx-build/singvl/delta.so'))
for op, n in [(lib.recurrent, 6), (lib.causal, 3)]:
    op.argtypes = [ct.c_void_p] * n + [ct.c_int, ct.c_int, ct.c_void_p]
    op.restype = ct.c_int


def launch(op, inputs, t, h):
    out = torch.empty_like(inputs[0], memory_format=torch.contiguous_format)
    buffers = [a.contiguous() for a in inputs] + [out]
    expected = [torch.bfloat16] * len(buffers)
    if op is lib.recurrent:
        expected[3] = torch.float32
    if not all(a.device == out.device and a.is_cuda and a.dtype == dtype
               for a, dtype in zip(buffers, expected)):
        raise ValueError('BF16 on CUDA inputs required')
    code = op(*(a.data_ptr() for a in buffers), t, h, torch.cuda.current_stream().cuda_stream)
    if code:
        raise RuntimeError(f'CUDA error {code}')
    return out


def delta(query,
          key,
          value,
          g,
          beta,
          initial_state=None,
          output_final_state=False,
          use_qk_l2norm_in_kernel=False,
          **kw):
    batch, t, h, d = query.shape
    if not (batch == 1 and d == 128 and 0 < t <= 10000 and 0 < h <= 64 and
            query.shape == key.shape == value.shape and g.shape == beta.shape == query.shape[:-1]
            and g.dtype == torch.float and g.device == query.device and initial_state is None
            and not output_final_state and kw.get('cu_seqlens') is None):
        raise ValueError('Unsupported GDN input')
    if use_qk_l2norm_in_kernel:
        query, key = l2norm(query), l2norm(key)
    return launch(lib.recurrent, [query, key, value, g, beta], t, h), None


def conv(x, weight, bias=None, activation=None, seq_idx=None, **kw):
    batch, c, t = x.shape
    if not (batch == 1 and weight.shape == (c, 4) and bias is None
            and activation in ('silu', 'swish') and seq_idx is None):
        raise ValueError('Unsupported convolution')
    return launch(lib.causal, [x.transpose(1, 2), weight], t, c).transpose(1, 2)


def patch(engine):
    for layer in engine.model.model.language_model.layers:
        if hasattr(layer, "linear_attn"):
            layer.linear_attn.chunk_gated_delta_rule = delta
            layer.linear_attn.causal_conv1d_fn = conv

    # The reader scores just these 256 tokens. Keep the shared input embedding intact.
    w = engine.model.lm_head.weight.detach()[engine.choice_ids].contiguous()
    new = torch.nn.Linear(w.shape[1], w.shape[0], bias=False, device="meta")
    new.weight = torch.nn.Parameter(w, requires_grad=False)
    engine.model.lm_head = new
    engine.choice_ids = list(range(len(w)))
