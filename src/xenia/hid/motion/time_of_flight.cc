/**
 ******************************************************************************
 * Xenia : Xbox 360 Emulator Research Project                                 *
 ******************************************************************************
 * Copyright 2026 Xenia Canary. All rights reserved.                          *
 * Released under the BSD license - see LICENSE in the root for more details. *
 ******************************************************************************
 */

#include "xenia/hid/motion/time_of_flight.h"

#include <algorithm>
#include <cstdlib>

#include "xenia/base/platform.h"

#if XE_ARCH_AMD64
#include <smmintrin.h>
#endif

namespace xe {
namespace hid {
namespace motion {

namespace {

// These run for every pixel of every frame, so on x64 eight pixels are done
// at a time. The plain code does the rest of each row, and everything
// elsewhere; both give the same numbers.

// How much two readings of one surface may differ: wider than the sensor's
// noise, narrower than a limb in front of the body. A 75th of the distance.
constexpr uint32_t kSmoothSlope = 65536 / 75 + 1;
constexpr uint32_t kSmoothLeast = 15;
// How much the readings around a kept one may differ: a 25th.
constexpr uint32_t kEdgeSlope = 65536 / 25 + 1;
constexpr uint32_t kEdgeLeast = 60;

uint16_t Smoothed(const uint16_t* above, const uint16_t* here,
                  const uint16_t* below) {
  const int32_t centre = *here;
  if (!centre) {
    return 0;
  }
  const int32_t tolerance =
      int32_t(std::max(kSmoothLeast, (uint32_t(centre) * kSmoothSlope) >> 16));
  // The differences from the centre, so the centre needs no adding.
  int32_t sum = 0, weights = 4;
  auto add = [&](int32_t other, int32_t weight) {
    if (std::abs(other - centre) <= tolerance) {
      sum += (other - centre) * weight;
      weights += weight;
    }
  };
  for (const uint16_t* row : {above, below}) {
    add(row[-1], 1);
    add(row[0], 2);
    add(row[1], 1);
  }
  add(here[-1], 2);
  add(here[1], 2);
  const float mean = float(centre) + float(sum) / float(weights);
  return uint16_t(int32_t(mean + 0.5f));
}

uint16_t Cleaned(uint16_t value, uint16_t low, uint16_t high) {
  const uint32_t limit =
      std::max(kEdgeLeast, (uint32_t(value) * kEdgeSlope) >> 16);
  return uint32_t(high - low) <= limit && value >= kV1NearestMillimetres &&
                 value <= kV1FarthestMillimetres
             ? value
             : uint16_t(0);
}

#if XE_ARCH_AMD64
__m128i Load(const uint16_t* from) {
  return _mm_loadu_si128(reinterpret_cast<const __m128i*>(from));
}

void Store(uint16_t* to, __m128i value) {
  _mm_storeu_si128(reinterpret_cast<__m128i*>(to), value);
}

// All ones where a <= b, unsigned.
__m128i AtMost(__m128i a, __m128i b) {
  return _mm_cmpeq_epi16(_mm_subs_epu16(a, b), _mm_setzero_si128());
}

__m128i Smoothed8(const uint16_t* above, const uint16_t* here,
                  const uint16_t* below) {
  const __m128i centre = Load(here);
  const __m128i tolerance =
      _mm_max_epu16(_mm_set1_epi16(short(kSmoothLeast)),
                    _mm_mulhi_epu16(centre, _mm_set1_epi16(kSmoothSlope)));
  __m128i sum = _mm_setzero_si128(), weights = _mm_set1_epi16(4);
  auto add = [&](const uint16_t* from, int doubled) {
    const __m128i other = Load(from);
    const __m128i apart = _mm_or_si128(_mm_subs_epu16(other, centre),
                                       _mm_subs_epu16(centre, other));
    const __m128i same = AtMost(apart, tolerance);
    const __m128i difference =
        _mm_and_si128(_mm_sub_epi16(other, centre), same);
    sum = _mm_add_epi16(sum, _mm_slli_epi16(difference, doubled));
    weights = _mm_add_epi16(
        weights, _mm_and_si128(same, _mm_set1_epi16(short(1 << doubled))));
  };
  for (const uint16_t* row : {above, below}) {
    add(row - 1, 0);
    add(row, 1);
    add(row + 1, 0);
  }
  add(here - 1, 1);
  add(here + 1, 1);
  auto mean = [](__m128i centre32, __m128i sum32, __m128i weights32) {
    const __m128 value =
        _mm_add_ps(_mm_cvtepi32_ps(centre32),
                   _mm_div_ps(_mm_cvtepi32_ps(sum32),
                              _mm_cvtepi32_ps(weights32)));
    return _mm_cvttps_epi32(_mm_add_ps(value, _mm_set1_ps(0.5f)));
  };
  const __m128i low = mean(_mm_cvtepu16_epi32(centre), _mm_cvtepi16_epi32(sum),
                           _mm_cvtepi16_epi32(weights));
  const __m128i high = mean(_mm_cvtepu16_epi32(_mm_srli_si128(centre, 8)),
                            _mm_cvtepi16_epi32(_mm_srli_si128(sum, 8)),
                            _mm_cvtepi16_epi32(_mm_srli_si128(weights, 8)));
  // A missing reading stays missing.
  return _mm_andnot_si128(_mm_cmpeq_epi16(centre, _mm_setzero_si128()),
                          _mm_packus_epi32(low, high));
}

__m128i Cleaned8(__m128i value, __m128i low, __m128i high) {
  const __m128i limit =
      _mm_max_epu16(_mm_set1_epi16(short(kEdgeLeast)),
                    _mm_mulhi_epu16(value, _mm_set1_epi16(kEdgeSlope)));
  const __m128i in_range = _mm_and_si128(
      AtMost(_mm_set1_epi16(short(kV1NearestMillimetres)), value),
      AtMost(value, _mm_set1_epi16(short(kV1FarthestMillimetres))));
  return _mm_and_si128(
      value,
      _mm_and_si128(in_range, AtMost(_mm_sub_epi16(high, low), limit)));
}
#endif  // XE_ARCH_AMD64

}  // namespace

void DepthSmoother::Apply(DepthImage& depth) {
  const size_t width = depth.width, height = depth.height;
  if (width < 3 || height < 3 || depth.millimetres.size() != width * height) {
    return;
  }
  // The picture's border is left as it is.
  smoothed_ = depth.millimetres;
  for (size_t y = 1; y + 1 < height; ++y) {
    const uint16_t* above = &depth.millimetres[(y - 1) * width];
    const uint16_t* here = above + width;
    const uint16_t* below = here + width;
    uint16_t* out = &smoothed_[y * width];
    size_t x = 1;
#if XE_ARCH_AMD64
    for (; x + 9 <= width; x += 8) {
      Store(out + x, Smoothed8(above + x, here + x, below + x));
    }
#endif
    for (; x + 1 < width; ++x) {
      out[x] = Smoothed(above + x, here + x, below + x);
    }
  }
  depth.millimetres.swap(smoothed_);
}

void DepthEdgeCleaner::Apply(DepthImage& depth) {
  const size_t width = depth.width, height = depth.height;
  if (width < 3 || height < 3 || depth.millimetres.size() != width * height) {
    return;
  }
  row_low_.resize(width * height);
  row_high_.resize(width * height);
  for (size_t y = 0; y < height; ++y) {
    const uint16_t* in = &depth.millimetres[y * width];
    uint16_t* low = &row_low_[y * width];
    uint16_t* high = &row_high_[y * width];
    low[0] = std::min(in[0], in[1]);
    high[0] = std::max(in[0], in[1]);
    size_t x = 1;
#if XE_ARCH_AMD64
    for (; x + 9 <= width; x += 8) {
      const __m128i left = Load(in + x - 1), here = Load(in + x),
                    right = Load(in + x + 1);
      Store(low + x, _mm_min_epu16(_mm_min_epu16(left, here), right));
      Store(high + x, _mm_max_epu16(_mm_max_epu16(left, here), right));
    }
#endif
    for (; x + 1 < width; ++x) {
      low[x] = std::min({in[x - 1], in[x], in[x + 1]});
      high[x] = std::max({in[x - 1], in[x], in[x + 1]});
    }
    low[width - 1] = std::min(in[width - 2], in[width - 1]);
    high[width - 1] = std::max(in[width - 2], in[width - 1]);
  }
  for (size_t y = 0; y < height; ++y) {
    // The rows above and below, or this one at the picture's border.
    const size_t here = y * width;
    const size_t above = y ? here - width : here;
    const size_t below = y + 1 < height ? here + width : here;
    const uint16_t* lows[3] = {&row_low_[above], &row_low_[here],
                               &row_low_[below]};
    const uint16_t* highs[3] = {&row_high_[above], &row_high_[here],
                                &row_high_[below]};
    uint16_t* mm = &depth.millimetres[here];
    size_t x = 0;
#if XE_ARCH_AMD64
    for (; x + 8 <= width; x += 8) {
      const __m128i low =
          _mm_min_epu16(_mm_min_epu16(Load(lows[0] + x), Load(lows[1] + x)),
                        Load(lows[2] + x));
      const __m128i high =
          _mm_max_epu16(_mm_max_epu16(Load(highs[0] + x), Load(highs[1] + x)),
                        Load(highs[2] + x));
      Store(mm + x, Cleaned8(Load(mm + x), low, high));
    }
#endif
    for (; x < width; ++x) {
      mm[x] = Cleaned(mm[x], std::min({lows[0][x], lows[1][x], lows[2][x]}),
                      std::max({highs[0][x], highs[1][x], highs[2][x]}));
    }
  }
}

}  // namespace motion
}  // namespace hid
}  // namespace xe
