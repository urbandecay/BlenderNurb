/* SPDX-FileCopyrightText: 2023 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 */

#include "DNA_curve_types.h"

#include "BLI_heap.h"
#include "BLI_math_vector.h"
#include "MEM_guardedalloc.h"

#include "BKE_curve.hh"

#include <cmath>

namespace blender {

extern "C" {
#include "curve_fit_nd.h"
}

#include <cstring>

#include "BLI_strict_flags.h" /* IWYU pragma: keep. Keep last. */

struct Knot {
  Knot *next, *prev;
  uint point_index; /* Index in point array. */
  float tan[2][3];
  float handles[2];
  float removal_handles[2];

  HeapNode *heap_node;
  uint can_remove : 1;
  uint is_removed : 1;

#ifndef NDEBUG
  const float *co;
#endif
};

static float knot_remove_error_value(const float tan_l[3],
                                     const float tan_r[3],
                                     const double (*points)[3],
                                     const double *points_length_cache,
                                     const uint points_len,
                                     /* avoid having to re-calculate again */
                                     float r_handle_factors[2])
{
  double tan_l_db[3], tan_r_db[3], handle_l_db[3], handle_r_db[3];
  double error_sq_db;
  uint error_sq_index;
  for (int axis = 0; axis < 3; axis++) {
    tan_l_db[axis] = double(tan_l[axis]);
    tan_r_db[axis] = double(tan_r[axis]);
  }

  /* The float wrapper performs these same conversions for every candidate fit. The sampled
   * points do not change during decimation, so keep their double representation and pass it
   * directly to the single-fit implementation instead of allocating and converting it again. */
  curve_fit_cubic_to_points_single_db(&points[0][0],
                                      points_len,
                                      points_length_cache,
                                      3,
                                      0.0,
                                      tan_l_db,
                                      tan_r_db,
                                      handle_l_db,
                                      handle_r_db,
                                      &error_sq_db,
                                      &error_sq_index);

  float handle_factors[2][3];
  for (int axis = 0; axis < 3; axis++) {
    handle_factors[0][axis] = float(handle_l_db[axis]);
    handle_factors[1][axis] = float(handle_r_db[axis]);
  }

  float point_start[3], point_end[3];
  for (int axis = 0; axis < 3; axis++) {
    point_start[axis] = float(points[0][axis]);
    point_end[axis] = float(points[points_len - 1][axis]);
  }

  sub_v3_v3(handle_factors[0], point_start);
  r_handle_factors[0] = dot_v3v3(tan_l, handle_factors[0]);

  sub_v3_v3(handle_factors[1], point_end);
  r_handle_factors[1] = dot_v3v3(tan_r, handle_factors[1]);

  return float(error_sq_db);
}

static void knot_remove_error_recalculate(Heap *heap,
                                          const double (*points)[3],
                                          const double *points_length_cache,
                                          const uint points_len,
                                          Knot *k,
                                          const float error_sq_max)
{
  BLI_assert(k->can_remove);

#ifndef NDEBUG
  float prev_co[3], next_co[3];
  for (int axis = 0; axis < 3; axis++) {
    prev_co[axis] = float(points[k->prev->point_index][axis]);
    next_co[axis] = float(points[k->next->point_index][axis]);
  }
  BLI_assert(equals_v3v3(prev_co, k->prev->co));
  BLI_assert(equals_v3v3(next_co, k->next->co));
#endif

  const double (*points_offset)[3];
  uint points_offset_len;

  if (k->prev->point_index < k->next->point_index) {
    points_offset = &points[k->prev->point_index];
    points_offset_len = (k->next->point_index - k->prev->point_index) + 1;
  }
  else {
    points_offset = &points[k->prev->point_index];
    points_offset_len = ((k->next->point_index + points_len) - k->prev->point_index) + 1;
  }

  const float cost_sq = knot_remove_error_value(k->prev->tan[1],
                                               k->next->tan[0],
                                               points_offset,
                                               &points_length_cache[k->prev->point_index],
                                               points_offset_len,
                                               k->removal_handles);

  if (cost_sq < error_sq_max) {
    BLI_heap_insert_or_update(heap, &k->heap_node, cost_sq, k);
  }
  else {
    if (k->heap_node) {
      BLI_heap_remove(heap, k->heap_node);
      k->heap_node = nullptr;
    }
  }
}

static void curve_decimate(const double (*points)[3],
                           const double *points_length_cache,
                           const uint points_len,
                           Knot *knots,
                           const uint knots_len,
                           float error_sq_max,
                           const uint error_target_len)
{
  Heap *heap = BLI_heap_new_ex(knots_len);
  for (uint i = 0; i < knots_len; i++) {
    Knot *k = &knots[i];
    if (k->can_remove) {
      knot_remove_error_recalculate(
          heap, points, points_length_cache, points_len, k, error_sq_max);
    }
  }

  uint knots_len_remaining = knots_len;

  while ((knots_len_remaining > error_target_len) && (BLI_heap_is_empty(heap) == false)) {
    Knot *k;

    {
      k = static_cast<Knot *>(BLI_heap_pop_min(heap));
      k->heap_node = nullptr;
      k->prev->handles[1] = k->removal_handles[0];
      k->next->handles[0] = k->removal_handles[1];
    }

    Knot *k_prev = k->prev;
    Knot *k_next = k->next;

    /* remove ourselves */
    k_next->prev = k_prev;
    k_prev->next = k_next;

    k->next = nullptr;
    k->prev = nullptr;
    k->is_removed = true;

    if (k_prev->can_remove) {
      knot_remove_error_recalculate(
          heap, points, points_length_cache, points_len, k_prev, error_sq_max);
    }

    if (k_next->can_remove) {
      knot_remove_error_recalculate(
          heap, points, points_length_cache, points_len, k_next, error_sq_max);
    }

    knots_len_remaining -= 1;
  }

  BLI_heap_free(heap, nullptr);
}

uint BKE_curve_decimate_bezt_array(BezTriple *bezt_array,
                                   const uint bezt_array_len,
                                   const uint resolu,
                                   const bool is_cyclic,
                                   const eBezTriple_Flag flag_test,
                                   const eBezTriple_Flag flag_set,
                                   const float error_sq_max,
                                   const uint error_target_len)
{
  const uint bezt_array_last = bezt_array_len - 1;
  const uint points_len = BKE_curve_calc_coords_axis_len(bezt_array_len, resolu, is_cyclic, true);

  float (*points)[3] = MEM_new_array_uninitialized<float[3]>(points_len, __func__);

  BKE_curve_calc_coords_axis(
      bezt_array, bezt_array_len, resolu, is_cyclic, false, 0, sizeof(float[3]), &points[0][0]);
  BKE_curve_calc_coords_axis(
      bezt_array, bezt_array_len, resolu, is_cyclic, false, 1, sizeof(float[3]), &points[0][1]);
  BKE_curve_calc_coords_axis(
      bezt_array, bezt_array_len, resolu, is_cyclic, false, 2, sizeof(float[3]), &points[0][2]);

  const uint knots_len = bezt_array_len;
  Knot *knots = MEM_new_array_uninitialized<Knot>(bezt_array_len, __func__);

  const uint points_alloc_len = points_len * (is_cyclic ? 2 : 1);
  double (*points_db)[3] = MEM_new_array_uninitialized<double[3]>(points_alloc_len, __func__);
  for (uint i = 0; i < points_len; i++) {
    for (int axis = 0; axis < 3; axis++) {
      points_db[i][axis] = double(points[i][axis]);
    }
  }
  if (is_cyclic) {
    memcpy(points_db[points_len], points_db[0], sizeof(double[3]) * points_len);
  }
  MEM_delete(points);

  /* The fitter uses chord lengths for each candidate span. Samples are fixed across decimation,
   * and every candidate span is a contiguous slice of this cache, so calculate the lengths once
   * per curve. */
  double *points_length_cache = MEM_new_array_uninitialized<double>(points_alloc_len, __func__);
  points_length_cache[0] = 0.0;
  for (uint i = 1; i < points_len + uint(is_cyclic); i++) {
    double length_squared = 0.0;
    for (int axis = 0; axis < 3; axis++) {
      const double delta = points_db[i][axis] - points_db[i - 1][axis];
      length_squared += delta * delta;
    }
    points_length_cache[i] = std::sqrt(length_squared);
  }

  if (is_cyclic && points_len > 1) {
    /* The second lap repeats all lengths except the closing segment. */
    memcpy(points_length_cache + points_len + 1,
           points_length_cache + 1,
           sizeof(double) * (points_len - 1));
  }

  for (uint i = 0; i < bezt_array_len; i++) {
    knots[i].heap_node = nullptr;
    knots[i].can_remove = (bezt_array[i].f2 & flag_test) != 0;
    knots[i].is_removed = false;
    knots[i].next = &knots[i + 1];
    knots[i].prev = &knots[i - 1];
    knots[i].point_index = i * resolu;

    sub_v3_v3v3(knots[i].tan[0], bezt_array[i].vec[0], bezt_array[i].vec[1]);
    knots[i].handles[0] = normalize_v3(knots[i].tan[0]);

    sub_v3_v3v3(knots[i].tan[1], bezt_array[i].vec[1], bezt_array[i].vec[2]);
    knots[i].handles[1] = -normalize_v3(knots[i].tan[1]);

#ifndef NDEBUG
    knots[i].co = bezt_array[i].vec[1];
    float point_co[3];
    for (int axis = 0; axis < 3; axis++) {
      point_co[axis] = float(points_db[knots[i].point_index][axis]);
    }
    BLI_assert(equals_v3v3(knots[i].co, point_co));
#endif
  }

  if (is_cyclic) {
    knots[0].prev = &knots[bezt_array_last];
    knots[bezt_array_last].next = &knots[0];
  }
  else {
    knots[0].prev = nullptr;
    knots[bezt_array_last].next = nullptr;

    /* always keep end-points */
    knots[0].can_remove = false;
    knots[bezt_array_last].can_remove = false;
  }

  curve_decimate(points_db,
                 points_length_cache,
                 points_len,
                 knots,
                 knots_len,
                 error_sq_max,
                 error_target_len);

  MEM_delete(points_length_cache);
  MEM_delete(points_db);

  uint knots_len_decimated = knots_len;

/* Update handle type on modifications. */
#define HANDLE_UPDATE(a, b) \
  { \
    if (a == HD_VECT) { \
      a = HD_FREE; \
    } \
    else if (ELEM(a, HD_AUTO, HD_AUTO_ANIM)) { \
      a = HD_ALIGN; \
    } \
    /* opposite handle */ \
    if (ELEM(b, HD_AUTO, HD_AUTO_ANIM)) { \
      b = HD_ALIGN; \
    } \
  } \
  ((void)0)

  for (uint i = 0; i < bezt_array_len; i++) {
    if (knots[i].is_removed) {
      /* caller must remove */
      bezt_array[i].f2 |= flag_set;
      knots_len_decimated--;
    }
    else {
      bezt_array[i].f2 &= ~flag_set;
      if (is_cyclic || i != 0) {
        uint i_prev = (i != 0) ? i - 1 : bezt_array_last;
        if (knots[i_prev].is_removed) {
          madd_v3_v3v3fl(
              bezt_array[i].vec[0], bezt_array[i].vec[1], knots[i].tan[0], knots[i].handles[0]);
          HANDLE_UPDATE(bezt_array[i].h1, bezt_array[i].h2);
        }
      }
      if (is_cyclic || i != bezt_array_last) {
        uint i_next = (i != bezt_array_last) ? i + 1 : 0;
        if (knots[i_next].is_removed) {
          madd_v3_v3v3fl(
              bezt_array[i].vec[2], bezt_array[i].vec[1], knots[i].tan[1], knots[i].handles[1]);
          HANDLE_UPDATE(bezt_array[i].h2, bezt_array[i].h1);
        }
      }
    }
  }

#undef HANDLE_UPDATE

  MEM_delete(knots);

  return knots_len_decimated;
}
#define SELECT 1

void BKE_curve_decimate_nurb(Nurb *nu,
                             const uint resolu,
                             const float error_sq_max,
                             const uint error_target_len)
{
  constexpr eBezTriple_Flag flag_test = BEZT_FLAG_TEMP_TAG;

  const uint pntsu_dst = BKE_curve_decimate_bezt_array(nu->bezt,
                                                       uint(nu->pntsu),
                                                       resolu,
                                                       (nu->flagu & CU_NURB_CYCLIC) != 0,
                                                       BEZT_FLAG_SELECT,
                                                       flag_test,
                                                       error_sq_max,
                                                       error_target_len);

  if (pntsu_dst == uint(nu->pntsu)) {
    return;
  }

  BezTriple *bezt_src = nu->bezt;
  BezTriple *bezt_dst = MEM_new_array_uninitialized<BezTriple>(pntsu_dst, __func__);

  int i_src = 0, i_dst = 0;

  while (i_src < nu->pntsu) {
    if ((bezt_src[i_src].f2 & flag_test) == 0) {
      bezt_dst[i_dst] = bezt_src[i_src];
      i_dst++;
    }
    i_src++;
  }

  MEM_delete(bezt_src);

  nu->bezt = bezt_dst;
  nu->pntsu = i_dst;
}

}  // namespace blender
