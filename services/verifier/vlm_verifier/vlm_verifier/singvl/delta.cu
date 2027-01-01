// Batch-one, BF16, 128-wide gated delta rule for Qwen3.5 prefill on sm_87.
#include <cuda_bf16.h>
#include <cuda_runtime.h>
using bf = __nv_bfloat16;
__device__ __forceinline__ float sumwarp(float x) {
#pragma unroll
    for (int j = 16; j >= 1; j >>= 1)
        x += __shfl_xor_sync(0xffffffffu, x, j);
    return x;
}
template <int V>
__global__ void delta(const bf *__restrict__ Q, const bf *__restrict__ K,
                      const bf *__restrict__ values, const float *__restrict__ g,
                      const bf *__restrict__ beta, bf *__restrict__ out, int T, int H) {
    const int i = threadIdx.x % 32;
    const int warp = (blockIdx.x * blockDim.x + threadIdx.x) >> 5;
    const int h = warp / (128 / V);
    const int off = warp % (128 / V) * V;
    float state[V][4] = {};
    if (h >= H)
        return;
    for (int t = 0; t < T; t++) {
        const int r = t * H + h;
        const int pos = 128 * r;
        float gt = expf(g[r]), bt = __bfloat162float(beta[r]);
        float q[4], k[4];
#pragma unroll
        for (int a = 0; a < 4; a++) {
            q[a] = __bfloat162float(Q[pos + i + 32 * a]) * 0.08838834764831845f;
            k[a] = __bfloat162float(K[pos + i + 32 * a]);
        }
#pragma unroll
        for (int b = 0; b < V; b++) {
            float u = 0;
#pragma unroll
            for (int a = 0; a < 4; a++) {
                state[b][a] *= gt;
                u = fmaf(state[b][a], k[a], u);
            }
            float diff = (__bfloat162float(values[pos + off + b]) - sumwarp(u)) * bt;
            float y = 0;
#pragma unroll
            for (int a = 0; a < 4; a++) {
                state[b][a] = fmaf(k[a], diff, state[b][a]);
                y = fmaf(q[a], state[b][a], y);
            }
            y = sumwarp(y);
            if (i == 0)
                out[pos + off + b] = __float2bfloat16(y);
        }
    }
}
extern "C" int recurrent(const bf *q, const bf *k, const bf *v, const float *g, const bf *b,
                         bf *out, int T, int H, cudaStream_t s) {
    delta<4><<<H * 8, 128, 0, s>>>(q, k, v, g, b, out, T, H);
    return cudaGetLastError();
}
__global__ void conv(const bf *x, const bf *w, bf *out, int T, int C) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= T * C)
        return;
    int c = i % C;
    float y = 0;
#pragma unroll
    for (int k = 0; k < 4; k++) {
        int j = i - (3 - k) * C;
        if (j >= 0)
            y = fmaf(__bfloat162float(x[j]), __bfloat162float(w[c * 4 + k]), y);
    }
    y = __bfloat162float(__float2bfloat16(y));
    out[i] = __float2bfloat16(y / (1.f + expf(-y)));
}
extern "C" int causal(const bf *x, const bf *w, bf *out, int T, int C, cudaStream_t s) {
    conv<<<(T * C + 255) / 256, 256, 0, s>>>(x, w, out, T, C);
    return cudaGetLastError();
}
