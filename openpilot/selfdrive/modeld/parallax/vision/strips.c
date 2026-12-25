#include <math.h>
#include <stddef.h>
#include <stdint.h>

// One pixel of the halved image: each luma value goes to full range, then the 2x2 mean is rounded.
static inline int mean(const uint8_t *top, const uint8_t *bottom, const uint8_t *lut) {
  return (lut[top[0]] + lut[top[1]] + lut[bottom[0]] + lut[bottom[1]] + 2) >> 2;
}

static inline int block(const uint8_t *src, size_t stride, int w, int h, int x, int y, const uint8_t *lut) {
  if (x < 0 || x >= w || y < 0 || y >= h) return 0;
  const uint8_t *p = src + (2U * (size_t)y) * stride + 2U * (size_t)x;
  return mean(p, p + stride, lut);
}

// The pictures of training bit for bit, as SideStrips' NumPy path: bilinear at 1/32 pixel with integer weights.
// Read only the 2x2 blocks touched by the calibration grid.
#ifdef _WIN32
__declspec(dllexport)
#endif
void sample_strips(const uint8_t *src, size_t stride, int w, int h, const double *grid,
                   const uint8_t *lut, uint8_t *out, size_t count) {
  for (size_t i = 0; i < count; i++) {
    const double u = rint(grid[2*i] * 32.), v = rint(grid[2*i + 1] * 32.);
    if (!(u > -32. && u < 32. * w && v > -32. && v < 32. * h)) {
      out[i] = 0;
      continue;
    }
    // Both are above -32, so the shifted values are not negative.
    const int64_t a = (int64_t)u + 32, b = (int64_t)v + 32;
    const int x = (int)(a >> 5) - 1, y = (int)(b >> 5) - 1;
    const int fx = (int)(a & 31), fy = (int)(b & 31);
    int p00, p01, p10, p11;
    if (x >= 0 && x + 1 < w && y >= 0 && y + 1 < h) {
      const uint8_t *r = src + 2U * (size_t)y * stride + 2U * (size_t)x;
      p00 = mean(r, r + stride, lut);
      p01 = mean(r + 2, r + stride + 2, lut);
      r += 2U * stride;
      p10 = mean(r, r + stride, lut);
      p11 = mean(r + 2, r + stride + 2, lut);
    } else {
      p00 = block(src, stride, w, h, x,     y,     lut);
      p01 = block(src, stride, w, h, x + 1, y,     lut);
      p10 = block(src, stride, w, h, x,     y + 1, lut);
      p11 = block(src, stride, w, h, x + 1, y + 1, lut);
    }
    out[i] = (uint8_t)(((p00 * (32 - fx) + p01 * fx) * (32 - fy) + (p10 * (32 - fx) + p11 * fx) * fy + 512) >> 10);
  }
}
