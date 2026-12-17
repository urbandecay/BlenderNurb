/* SPDX-FileCopyrightText: 2017 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup draw
 *
 * \brief Curve API for render engines
 */

#include "MEM_guardedalloc.h"

#include "CLG_log.h"

#include "BLI_color_types.hh"
#include "BLI_listbase.h"
#include "BLI_math_rotation.h"
#include "BLI_math_vector.hh"
#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"
#include "BLI_utildefines.h"

#include "DNA_curve_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"

#include "BKE_curve.hh"
#include "BKE_curves.hh"
#include "BKE_geometry_set.hh"
#include "BKE_nurbs_legacy_edit.hh"
#include "BKE_nurbs_mesh.hh"
#include "BKE_nurbs_refine.hh"
#include "BKE_object_types.hh"
#include "BKE_vfont.hh"

#include "GPU_attribute_convert.hh"
#include "GPU_batch.hh"
#include "GPU_capabilities.hh"
#include "GPU_texture.hh"

#include "UI_resources.hh"

#include "DRW_render.hh"

#include "draw_cache_inline.hh"

#include "draw_cache_impl.hh" /* own include */

namespace blender::draw {

static CLG_LogRef LOG_NURBS = {"draw.nurbs"};

/* See: edit_curve_point_vert.glsl for duplicate includes. */
#define SELECT 1
#define ACTIVE_NURB (1 << 2)
#define BEZIER_HANDLE (1 << 3)
#define EVEN_U_BIT (1 << 4) /* Alternate this bit for every U vert. */
#define COLOR_SHIFT 5

/* Used as values of `color_id` in `edit_curve_overlay_handle_geom.glsl` */
enum {
  COLOR_NURB_ULINE_ID = TH_HANDLE_AUTOCLAMP - TH_HANDLE_FREE + 2,

  TOT_HANDLE_COL,
};

/**
 * TODO
 * - Ensure `CurveCache`, `SEQUENCER_DAG_WORKAROUND`.
 * - Check number of verts/edges to see if cache is valid.
 * - Check if 'overlay.edges' can use single attribute per edge, not 2 (for selection drawing).
 */

static void curve_batch_cache_clear(Curve *cu);

/* ---------------------------------------------------------------------- */
/* Curve Interface, direct access to basic data. */

static void curve_render_overlay_verts_edges_len_get(ListBaseT<Nurb> *lb,
                                                     int *r_vert_len,
                                                     int *r_edge_len)
{
  BLI_assert(r_vert_len || r_edge_len);
  int vert_len = 0;
  int edge_len = 0;
  for (Nurb &nu : *lb) {
    if (nu.bezt) {
      vert_len += nu.pntsu * 3;
      /* 2x handles per point. */
      edge_len += 2 * nu.pntsu;
    }
    else if (nu.bp) {
      vert_len += nu.pntsu * nu.pntsv;
      /* segments between points */
      edge_len += (nu.pntsu - 1) * nu.pntsv;
      edge_len += (nu.pntsv - 1) * nu.pntsu;
    }
  }
  if (r_vert_len) {
    *r_vert_len = vert_len;
  }
  if (r_edge_len) {
    *r_edge_len = edge_len;
  }
}

static void curve_eval_render_wire_verts_edges_len_get(const bke::CurvesGeometry &curves,
                                                       int *r_curve_len,
                                                       int *r_vert_len,
                                                       int *r_edge_len)
{
  const OffsetIndices points_by_curve = curves.evaluated_points_by_curve();
  const VArray<bool> cyclic = curves.cyclic();

  *r_curve_len = curves.curves_num();
  *r_vert_len = points_by_curve.total_size();
  *r_edge_len = 0;
  for (const int i : curves.curves_range()) {
    *r_edge_len += bke::curves::segments_num(points_by_curve[i].size(), cyclic[i]);
  }
}

static int curve_render_normal_len_get(const ListBaseT<Nurb> *lb, const CurveCache *ob_curve_cache)
{
  int normal_len = 0;
  const BevList *bl;
  const Nurb *nu;
  for (bl = static_cast<const BevList *>(ob_curve_cache->bev.first),
      nu = static_cast<const Nurb *>(lb->first);
       nu && bl;
       bl = bl->next, nu = nu->next)
  {
    int nr = bl->nr;
    int skip = nu->resolu / 16;
#if 0
    while (nr-- > 0) { /* accounts for empty bevel lists */
      normal_len += 1;
      nr -= skip;
    }
#else
    /* Same as loop above */
    normal_len += (nr / (skip + 1)) + ((nr % (skip + 1)) != 0);
#endif
  }
  return normal_len;
}

/* ---------------------------------------------------------------------- */
/* Curve Interface, indirect, partially cached access to complex data. */

struct CurveRenderData {
  int types;

  struct {
    int vert_len;
    int edge_len;
  } overlay;

  struct {
    int curve_len;
    int vert_len;
    int edge_len;
  } wire;

  /* edit mode normal's */
  struct {
    /* 'edge_len == len * 2'
     * 'vert_len == len * 3' */
    int len;
  } normal;

  struct {
    EditFont *edit_font;
  } text;

  /* borrow from 'Object' */
  CurveCache *ob_curve_cache;

  /* Owned by the evaluated object's geometry set (#geometry_set_eval). */
  const Curves *curve_eval;

  /* borrow from 'Curve' */
  ListBaseT<Nurb> *nurbs;

  /* edit, index in nurb list */
  int actnu;
  /* edit, index in active nurb (BPoint or BezTriple) */
  int actvert;
};

enum {
  /* Wire center-line */
  CU_DATATYPE_WIRE = 1 << 0,
  /* Edit-mode verts and optionally handles */
  CU_DATATYPE_OVERLAY = 1 << 1,
  /* Edit-mode normals */
  CU_DATATYPE_NORMAL = 1 << 2,
  /* Geometry */
  CU_DATATYPE_SURFACE = 1 << 3,
  /* Text */
  CU_DATATYPE_TEXT_SELECT = 1 << 4,
};

/**
 * \param ob_curve_cache: can be null.
 */
static CurveRenderData *curve_render_data_create(Curve *cu,
                                                 CurveCache *ob_curve_cache,
                                                 const int types)
{
  CurveRenderData *rdata = MEM_new_zeroed<CurveRenderData>(__func__);
  rdata->types = types;
  ListBaseT<Nurb> *nurbs;

  rdata->actnu = cu->actnu;
  rdata->actvert = cu->actvert;

  rdata->ob_curve_cache = ob_curve_cache;

  rdata->curve_eval = cu->curve_eval;

  if (types & CU_DATATYPE_WIRE) {
    if (rdata->curve_eval != nullptr) {
      curve_eval_render_wire_verts_edges_len_get(rdata->curve_eval->geometry.wrap(),
                                                 &rdata->wire.curve_len,
                                                 &rdata->wire.vert_len,
                                                 &rdata->wire.edge_len);
    }
  }

  if (cu->editnurb) {
    EditNurb *editnurb = cu->editnurb;
    nurbs = &editnurb->nurbs;

    if (types & CU_DATATYPE_OVERLAY) {
      curve_render_overlay_verts_edges_len_get(
          nurbs, &rdata->overlay.vert_len, &rdata->overlay.edge_len);

      rdata->actnu = cu->actnu;
      rdata->actvert = cu->actvert;
    }
    if (types & CU_DATATYPE_NORMAL) {
      rdata->normal.len = curve_render_normal_len_get(nurbs, rdata->ob_curve_cache);
    }
  }
  else {
    nurbs = &cu->nurb;
  }

  rdata->nurbs = nurbs;

  rdata->text.edit_font = cu->editfont;

  return rdata;
}

static void curve_render_data_free(CurveRenderData *rdata)
{
#if 0
  if (rdata->loose_verts) {
    MEM_delete(rdata->loose_verts);
  }
#endif
  MEM_delete(rdata);
}

static int curve_render_data_overlay_verts_len_get(const CurveRenderData *rdata)
{
  BLI_assert(rdata->types & CU_DATATYPE_OVERLAY);
  return rdata->overlay.vert_len;
}

static int curve_render_data_overlay_edges_len_get(const CurveRenderData *rdata)
{
  BLI_assert(rdata->types & CU_DATATYPE_OVERLAY);
  return rdata->overlay.edge_len;
}

static int curve_render_data_wire_verts_len_get(const CurveRenderData *rdata)
{
  BLI_assert(rdata->types & CU_DATATYPE_WIRE);
  return rdata->wire.vert_len;
}

static int curve_render_data_wire_edges_len_get(const CurveRenderData *rdata)
{
  BLI_assert(rdata->types & CU_DATATYPE_WIRE);
  return rdata->wire.edge_len;
}

static int curve_render_data_wire_curve_len_get(const CurveRenderData *rdata)
{
  BLI_assert(rdata->types & CU_DATATYPE_WIRE);
  return rdata->wire.curve_len;
}

static int curve_render_data_normal_len_get(const CurveRenderData *rdata)
{
  BLI_assert(rdata->types & CU_DATATYPE_NORMAL);
  return rdata->normal.len;
}

/* ---------------------------------------------------------------------- */
/* Curve gpu::Batch Cache */

struct CurveBatchCache {
  struct {
    gpu::VertBuf *curves_pos;
    gpu::VertBuf *attr_viewer;
  } ordered;

  struct {
    gpu::VertBuf *curves_nor;
    /* Edit points (beztriples and bpoints) */
    gpu::VertBuf *pos;
    gpu::VertBuf *data;
    gpu::VertBuf *face_pos;
    gpu::VertBuf *face_data;
    gpu::VertBuf *native_normals;
  } edit;

  struct {
    gpu::IndexBuf *curves_lines;
    /* Edit mode */
    gpu::IndexBuf *edit_verts;
    gpu::IndexBuf *edit_lines;
    gpu::IndexBuf *edit_facedots;
    gpu::IndexBuf *edit_faces;
  } ibo;

  struct {
    gpu::Batch *curves;
    gpu::Batch *curves_viewer_attribute;
    /* control handles and vertices */
    gpu::Batch *edit_edges;
    gpu::Batch *edit_verts;
    gpu::Batch *edit_normals;
    gpu::Batch *edit_faces;
    gpu::Batch *edit_facedots;
  } batch;

  /* settings to determine if cache is invalid */
  bool is_dirty;
  bool is_editmode;
  bool show_nurbs_control_points;
  /** Retain the exact source state used by native overlay buffers. */
  bke::nurbs::ReadSnapshot *native_source;
  /** Display adapter only; the compatibility splines remain the editable source. */
  bke::nurbs::MeshEvaluation *tagged_evaluation;
  bool tagged_source_checked;
};

/* gpu::Batch cache management. */

static bool curve_batch_cache_valid(Curve *cu)
{
  CurveBatchCache *cache = cu->batch_cache;

  if (cache == nullptr) {
    return false;
  }

  if (cache->is_dirty) {
    return false;
  }

  if (cache->show_nurbs_control_points != bool(cu->flag & CU_SHOW_NURBS_CONTROL_POINTS)) {
    return false;
  }

  const auto *source = cu->nurbs_eval_source;
  if (source != nullptr && source->snapshot) {
    if (cache->native_source == nullptr || *cache->native_source != *source->snapshot) {
      return false;
    }
  }
  else if (cache->native_source != nullptr && cache->tagged_evaluation == nullptr) {
    return false;
  }

  if (cache->is_editmode != ((cu->editnurb != nullptr) || (cu->editfont != nullptr))) {
    return false;
  }

  if (cache->is_editmode) {
    if (cu->editfont) {
      /* TODO */
    }
  }

  return true;
}

static void curve_batch_cache_init(Curve *cu)
{
  CurveBatchCache *cache = cu->batch_cache;

  if (!cache) {
    cache = MEM_new_zeroed<CurveBatchCache>(__func__);
    cu->batch_cache = cache;
  }
  else {
    memset(cache, 0, sizeof(*cache));
  }

#if 0
  ListBaseT<Nurb> *nurbs;
  if (cu->editnurb) {
    EditNurb *editnurb = cu->editnurb;
    nurbs = &editnurb->nurbs;
  }
  else {
    nurbs = &cu->nurb;
  }
#endif

  cache->is_editmode = (cu->editnurb != nullptr) || (cu->editfont != nullptr);
  cache->show_nurbs_control_points = (cu->flag & CU_SHOW_NURBS_CONTROL_POINTS) != 0;

  cache->is_dirty = false;
  if (cu->nurbs_eval_source != nullptr && cu->nurbs_eval_source->snapshot) {
    cache->native_source = MEM_new<bke::nurbs::ReadSnapshot>(__func__,
                                                             *cu->nurbs_eval_source->snapshot);
  }
}

void DRW_curve_batch_cache_validate(Curve *cu)
{
  if (!curve_batch_cache_valid(cu)) {
    curve_batch_cache_clear(cu);
    curve_batch_cache_init(cu);
  }
}

static CurveBatchCache *curve_batch_cache_get(Curve *cu)
{
  return cu->batch_cache;
}

void DRW_curve_batch_cache_dirty_tag(Curve *cu, int mode)
{
  CurveBatchCache *cache = cu->batch_cache;
  if (cache == nullptr) {
    return;
  }
  switch (mode) {
    case BKE_CURVE_BATCH_DIRTY_ALL:
      cache->is_dirty = true;
      break;
    case BKE_CURVE_BATCH_DIRTY_SELECT:
      if (cache->tagged_source_checked) {
        /* Legacy selection is stored on BPoints, rather than a versioned native snapshot. */
        cache->is_dirty = true;
        break;
      }
      GPU_VERTBUF_DISCARD_SAFE(cache->edit.data);

      GPU_BATCH_DISCARD_SAFE(cache->batch.edit_edges);
      GPU_BATCH_DISCARD_SAFE(cache->batch.edit_verts);
      GPU_BATCH_DISCARD_SAFE(cache->batch.edit_faces);
      GPU_BATCH_DISCARD_SAFE(cache->batch.edit_facedots);
      GPU_VERTBUF_DISCARD_SAFE(cache->edit.face_pos);
      GPU_VERTBUF_DISCARD_SAFE(cache->edit.face_data);
      GPU_INDEXBUF_DISCARD_SAFE(cache->ibo.edit_faces);
      GPU_VERTBUF_DISCARD_SAFE(cache->edit.native_normals);
      break;
    default:
      BLI_assert(0);
  }
}

static void curve_batch_cache_clear(Curve *cu)
{
  CurveBatchCache *cache = cu->batch_cache;
  if (!cache) {
    return;
  }
  MEM_SAFE_DELETE(cache->native_source);
  MEM_SAFE_DELETE(cache->tagged_evaluation);

  for (int i = 0; i < sizeof(cache->ordered) / sizeof(void *); i++) {
    gpu::VertBuf **vbo = reinterpret_cast<gpu::VertBuf **>(&cache->ordered);
    GPU_VERTBUF_DISCARD_SAFE(vbo[i]);
  }
  for (int i = 0; i < sizeof(cache->edit) / sizeof(void *); i++) {
    gpu::VertBuf **vbo = reinterpret_cast<gpu::VertBuf **>(&cache->edit);
    GPU_VERTBUF_DISCARD_SAFE(vbo[i]);
  }
  for (int i = 0; i < sizeof(cache->ibo) / sizeof(void *); i++) {
    gpu::IndexBuf **ibo = reinterpret_cast<gpu::IndexBuf **>(&cache->ibo);
    GPU_INDEXBUF_DISCARD_SAFE(ibo[i]);
  }
  for (int i = 0; i < sizeof(cache->batch) / sizeof(void *); i++) {
    gpu::Batch **batch = reinterpret_cast<gpu::Batch **>(&cache->batch);
    GPU_BATCH_DISCARD_SAFE(batch[i]);
  }
}

void DRW_curve_batch_cache_free(Curve *cu)
{
  curve_batch_cache_clear(cu);
  MEM_SAFE_DELETE(cu->batch_cache);
}

/* -------------------------------------------------------------------- */
/** \name Private Curve Cache API
 * \{ */

/* gpu::Batch cache usage. */
static void curve_create_curves_pos(CurveRenderData *rdata, gpu::VertBuf *vbo_curves_pos)
{
  if (rdata->curve_eval == nullptr) {
    return;
  }

  static struct {
    uint pos;
  } attr_id;

  static const GPUVertFormat format = [&]() {
    GPUVertFormat format{};
    attr_id.pos = GPU_vertformat_attr_add(&format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
    return format;
  }();

  const int vert_len = curve_render_data_wire_verts_len_get(rdata);
  GPU_vertbuf_init_with_format(*vbo_curves_pos, format);
  GPU_vertbuf_data_alloc(*vbo_curves_pos, vert_len);

  const bke::CurvesGeometry &curves = rdata->curve_eval->geometry.wrap();
  const Span<float3> positions = curves.evaluated_positions();
  GPU_vertbuf_attr_fill(vbo_curves_pos, attr_id.pos, positions.data());
}

static void curve_create_attribute(CurveRenderData *rdata, gpu::VertBuf &vbo_attr)
{
  if (rdata->curve_eval == nullptr) {
    return;
  }

  static const GPUVertFormat format = []() {
    GPUVertFormat format{};
    GPU_vertformat_attr_add(&format, "attribute_value", gpu::VertAttrType::SFLOAT_32_32_32_32);
    return format;
  }();

  const int vert_len = curve_render_data_wire_verts_len_get(rdata);
  GPU_vertbuf_init_with_format(vbo_attr, format);
  GPU_vertbuf_data_alloc(vbo_attr, vert_len);

  const bke::CurvesGeometry &curves = rdata->curve_eval->geometry.wrap();
  curves.ensure_can_interpolate_to_evaluated();
  const VArraySpan colors = *curves.attributes().lookup<ColorGeometry4f>(".viewer",
                                                                         bke::AttrDomain::Point);
  curves.interpolate_to_evaluated(colors, vbo_attr.data<ColorGeometry4f>());
}

static void curve_create_curves_lines(CurveRenderData *rdata, gpu::IndexBuf *ibo_curve_lines)
{
  if (rdata->curve_eval == nullptr) {
    return;
  }

  const int vert_len = curve_render_data_wire_verts_len_get(rdata);
  const int edge_len = curve_render_data_wire_edges_len_get(rdata);
  const int curve_len = curve_render_data_wire_curve_len_get(rdata);
  /* Count the last vertex or each strip and the primitive restart. */
  const int index_len = edge_len + curve_len * 2;

  GPUIndexBufBuilder elb;
  GPU_indexbuf_init_ex(&elb, GPU_PRIM_LINE_STRIP, index_len, vert_len);

  const bke::CurvesGeometry &curves = rdata->curve_eval->geometry.wrap();
  const OffsetIndices points_by_curve = curves.evaluated_points_by_curve();
  const VArray<bool> cyclic = curves.cyclic();

  for (const int i : curves.curves_range()) {
    const IndexRange points = points_by_curve[i];
    if (cyclic[i] && points.size() > 1) {
      GPU_indexbuf_add_generic_vert(&elb, points.last());
    }
    for (const int i_point : points) {
      GPU_indexbuf_add_generic_vert(&elb, i_point);
    }
    GPU_indexbuf_add_primitive_restart(&elb);
  }

  GPU_indexbuf_build_in_place(&elb, ibo_curve_lines);
}

static void curve_create_edit_curves_nor(CurveRenderData *rdata,
                                         gpu::VertBuf &vbo_curves_nor,
                                         const Scene *scene)
{
  const bool do_hq_normals = (scene->r.perf_flag & SCE_PERF_HQ_NORMALS) != 0 ||
                             GPU_use_hq_normals_workaround();

  static struct {
    uint pos, nor, tan, rad;
    uint pos_hq, nor_hq, tan_hq, rad_hq;
  } attr_id;

  static const GPUVertFormat format = [&]() {
    GPUVertFormat format{};
    attr_id.pos = GPU_vertformat_attr_add(&format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
    attr_id.rad = GPU_vertformat_attr_add(&format, "rad", gpu::VertAttrType::SFLOAT_32);
    attr_id.nor = GPU_vertformat_attr_add(&format, "nor", gpu::VertAttrType::SNORM_10_10_10_2);
    attr_id.tan = GPU_vertformat_attr_add(&format, "tangent", gpu::VertAttrType::SNORM_10_10_10_2);
    return format;
  }();

  static const GPUVertFormat format_hq = [&]() {
    GPUVertFormat format{};
    attr_id.pos_hq = GPU_vertformat_attr_add(&format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
    attr_id.rad_hq = GPU_vertformat_attr_add(&format, "rad", gpu::VertAttrType::SFLOAT_32);
    attr_id.nor_hq = GPU_vertformat_attr_add(&format, "nor", gpu::VertAttrType::SNORM_16_16_16_16);
    attr_id.tan_hq = GPU_vertformat_attr_add(
        &format, "tangent", gpu::VertAttrType::SNORM_16_16_16_16);
    return format;
  }();

  const GPUVertFormat &format_ptr = do_hq_normals ? format_hq : format;

  int verts_len_capacity = curve_render_data_normal_len_get(rdata) * 2;
  int vbo_len_used = 0;

  GPU_vertbuf_init_with_format(vbo_curves_nor, format_ptr);
  GPU_vertbuf_data_alloc(vbo_curves_nor, verts_len_capacity);

  const BevList *bl;
  const Nurb *nu;

  const uint pos_id = do_hq_normals ? attr_id.pos_hq : attr_id.pos;
  const uint nor_id = do_hq_normals ? attr_id.nor_hq : attr_id.nor;
  const uint tan_id = do_hq_normals ? attr_id.tan_hq : attr_id.tan;
  const uint rad_id = do_hq_normals ? attr_id.rad_hq : attr_id.rad;

  for (bl = static_cast<const BevList *>(rdata->ob_curve_cache->bev.first),
      nu = static_cast<const Nurb *>(rdata->nurbs->first);
       nu && bl;
       bl = bl->next, nu = nu->next)
  {
    const BevPoint *bevp = bl->bevpoints;
    int nr = bl->nr;
    int skip = nu->resolu / 16;

    while (nr-- > 0) { /* accounts for empty bevel lists */
      float nor[3] = {1.0f, 0.0f, 0.0f};
      mul_qt_v3(bevp->quat, nor);

      /* Only set attributes for one vertex. */
      GPU_vertbuf_attr_set(&vbo_curves_nor, pos_id, vbo_len_used, bevp->vec);
      GPU_vertbuf_attr_set(&vbo_curves_nor, rad_id, vbo_len_used, &bevp->radius);
      if (do_hq_normals) {
        const short4 pnor = gpu::convert_normal<short4>(nor);
        const short4 ptan = gpu::convert_normal<short4>(bevp->dir);
        GPU_vertbuf_attr_set(&vbo_curves_nor, nor_id, vbo_len_used, &pnor);
        GPU_vertbuf_attr_set(&vbo_curves_nor, tan_id, vbo_len_used, &ptan);
      }
      else {
        const gpu::PackedNormal pnor = gpu::convert_normal<gpu::PackedNormal>(nor);
        const gpu::PackedNormal ptan = gpu::convert_normal<gpu::PackedNormal>(bevp->dir);
        GPU_vertbuf_attr_set(&vbo_curves_nor, nor_id, vbo_len_used, &pnor);
        GPU_vertbuf_attr_set(&vbo_curves_nor, tan_id, vbo_len_used, &ptan);
      }
      vbo_len_used++;

      /* Skip the other vertex (it does not need to be offset). */
      GPU_vertbuf_attr_set(&vbo_curves_nor, attr_id.pos, vbo_len_used, bevp->vec);
      vbo_len_used++;

      bevp += skip + 1;
      nr -= skip;
    }
  }
  BLI_assert(vbo_len_used == verts_len_capacity);
}

static uint8_t beztriple_vflag_get(CurveRenderData *rdata,
                                   uint8_t flag,
                                   uint8_t col_id,
                                   int v_idx,
                                   int nu_id,
                                   bool handle_point,
                                   const bool handle_selected)
{
  uint8_t vflag = 0;
  SET_FLAG_FROM_TEST(vflag, (flag & SELECT), VFLAG_VERT_SELECTED);
  SET_FLAG_FROM_TEST(vflag, (v_idx == rdata->actvert && nu_id == rdata->actnu), VFLAG_VERT_ACTIVE);
  SET_FLAG_FROM_TEST(vflag, (nu_id == rdata->actnu), ACTIVE_NURB);
  SET_FLAG_FROM_TEST(vflag, handle_point, BEZIER_HANDLE);
  SET_FLAG_FROM_TEST(vflag, handle_selected, VFLAG_VERT_SELECTED_BEZT_HANDLE);
  /* Setting flags that overlap with will cause the color id not to work properly. */
  BLI_assert((vflag >> COLOR_SHIFT) == 0);
  /* handle color id */
  vflag |= col_id << COLOR_SHIFT;
  return vflag;
}

static uint8_t bpoint_vflag_get(CurveRenderData *rdata, uint8_t flag, int v_idx, int nu_id, int u)
{
  uint8_t vflag = 0;
  SET_FLAG_FROM_TEST(vflag, (flag & SELECT), VFLAG_VERT_SELECTED);
  SET_FLAG_FROM_TEST(vflag, (v_idx == rdata->actvert && nu_id == rdata->actnu), VFLAG_VERT_ACTIVE);
  SET_FLAG_FROM_TEST(vflag, (nu_id == rdata->actnu), ACTIVE_NURB);
  SET_FLAG_FROM_TEST(vflag, ((u % 2) == 0), EVEN_U_BIT);
  /* Setting flags that overlap with will cause the color id not to work properly. */
  BLI_assert((vflag >> COLOR_SHIFT) == 0);
  vflag |= COLOR_NURB_ULINE_ID << COLOR_SHIFT;
  return vflag;
}

static void curve_create_edit_data_and_handles(CurveRenderData *rdata,
                                               gpu::VertBuf *vbo_pos,
                                               gpu::VertBuf *vbo_data,
                                               gpu::IndexBuf *ibo_edit_verts_points,
                                               gpu::IndexBuf *ibo_edit_lines)
{
  static struct {
    uint pos, data;
  } attr_id;

  static const GPUVertFormat format_pos = [&]() {
    GPUVertFormat format{};
    attr_id.pos = GPU_vertformat_attr_add(&format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
    return format;
  }();

  static const GPUVertFormat format_data = [&]() {
    GPUVertFormat format{};
    attr_id.data = GPU_vertformat_attr_add(&format, "data", gpu::VertAttrType::UINT_32);
    return format;
  }();

  int verts_len_capacity = curve_render_data_overlay_verts_len_get(rdata);
  int edges_len_capacity = curve_render_data_overlay_edges_len_get(rdata) * 2;
  int vbo_len_used = 0;

#define DRW_TEST_ASSIGN_VBO(v) (v = (DRW_vbo_requested(v) ? (v) : nullptr))
#define DRW_TEST_ASSIGN_IBO(v) (v = (DRW_ibo_requested(v) ? (v) : nullptr))

  if (DRW_TEST_ASSIGN_VBO(vbo_pos)) {
    GPU_vertbuf_init_with_format(*vbo_pos, format_pos);
    GPU_vertbuf_data_alloc(*vbo_pos, verts_len_capacity);
  }
  if (DRW_TEST_ASSIGN_VBO(vbo_data)) {
    GPU_vertbuf_init_with_format(*vbo_data, format_data);
    GPU_vertbuf_data_alloc(*vbo_data, verts_len_capacity);
  }

  GPUIndexBufBuilder elb_verts, *elbp_verts = nullptr;
  GPUIndexBufBuilder elb_lines, *elbp_lines = nullptr;
  if (DRW_TEST_ASSIGN_IBO(ibo_edit_verts_points)) {
    elbp_verts = &elb_verts;
    GPU_indexbuf_init(elbp_verts, GPU_PRIM_POINTS, verts_len_capacity, verts_len_capacity);
  }
  if (DRW_TEST_ASSIGN_IBO(ibo_edit_lines)) {
    elbp_lines = &elb_lines;
    GPU_indexbuf_init(elbp_lines, GPU_PRIM_LINES, edges_len_capacity, verts_len_capacity);
  }

#undef DRW_TEST_ASSIGN_VBO
#undef DRW_TEST_ASSIGN_IBO

  int nu_id = 0;
  for (Nurb *nu = static_cast<Nurb *>(rdata->nurbs->first); nu; nu = nu->next, nu_id++) {
    const BezTriple *bezt = nu->bezt;
    const BPoint *bp = nu->bp;

    if (bezt) {
      for (int a = 0; a < nu->pntsu; a++, bezt++) {
        if (bezt->hide != 0) {
          continue;
        }
        const bool handle_selected = BEZT_ISSEL_ANY(bezt);

        if (elbp_verts) {
          GPU_indexbuf_add_point_vert(elbp_verts, vbo_len_used + 0);
          GPU_indexbuf_add_point_vert(elbp_verts, vbo_len_used + 1);
          GPU_indexbuf_add_point_vert(elbp_verts, vbo_len_used + 2);
        }
        if (elbp_lines) {
          GPU_indexbuf_add_line_verts(elbp_lines, vbo_len_used + 1, vbo_len_used + 0);
          GPU_indexbuf_add_line_verts(elbp_lines, vbo_len_used + 1, vbo_len_used + 2);
        }
        if (vbo_data) {
          const uint32_t vflag[3] = {
              beztriple_vflag_get(rdata, bezt->f1, bezt->h1, a, nu_id, true, handle_selected),
              beztriple_vflag_get(rdata, bezt->f2, bezt->h1, a, nu_id, false, handle_selected),
              beztriple_vflag_get(rdata, bezt->f3, bezt->h2, a, nu_id, true, handle_selected),
          };
          for (int j = 0; j < 3; j++) {
            GPU_vertbuf_attr_set(vbo_data, attr_id.data, vbo_len_used + j, &vflag[j]);
          }
        }
        if (vbo_pos) {
          for (int j = 0; j < 3; j++) {
            GPU_vertbuf_attr_set(vbo_pos, attr_id.pos, vbo_len_used + j, bezt->vec[j]);
          }
        }
        vbo_len_used += 3;
      }
    }
    else if (bp) {
      int pt_len = nu->pntsu * nu->pntsv;
      for (int a = 0; a < pt_len; a++, bp++, vbo_len_used += 1) {
        if (bp->hide != 0) {
          continue;
        }
        int u = (a % nu->pntsu);
        int v = (a / nu->pntsu);
        /* Use indexed rendering for bezier.
         * Specify all points and use indices to hide/show. */
        if (elbp_verts) {
          GPU_indexbuf_add_point_vert(elbp_verts, vbo_len_used);
        }
        if (elbp_lines) {
          const BPoint *bp_next_u = (u < (nu->pntsu - 1)) ? &nu->bp[a + 1] : nullptr;
          const BPoint *bp_next_v = (v < (nu->pntsv - 1)) ? &nu->bp[a + nu->pntsu] : nullptr;
          if (bp_next_u && (bp_next_u->hide == false)) {
            GPU_indexbuf_add_line_verts(elbp_lines, vbo_len_used, vbo_len_used + 1);
          }
          if (bp_next_v && (bp_next_v->hide == false)) {
            GPU_indexbuf_add_line_verts(elbp_lines, vbo_len_used, vbo_len_used + nu->pntsu);
          }
        }
        if (vbo_data) {
          uint32_t vflag = bpoint_vflag_get(rdata, bp->f1, a, nu_id, u);
          GPU_vertbuf_attr_set(vbo_data, attr_id.data, vbo_len_used, &vflag);
        }
        if (vbo_pos) {
          GPU_vertbuf_attr_set(vbo_pos, attr_id.pos, vbo_len_used, bp->vec);
        }
      }
    }
  }

  /* Resize & Finish */
  if (elbp_verts != nullptr) {
    GPU_indexbuf_build_in_place(elbp_verts, ibo_edit_verts_points);
  }
  if (elbp_lines != nullptr) {
    GPU_indexbuf_build_in_place(elbp_lines, ibo_edit_lines);
  }
  if (vbo_len_used != verts_len_capacity) {
    if (vbo_pos != nullptr) {
      GPU_vertbuf_data_resize(*vbo_pos, vbo_len_used);
    }
    if (vbo_data != nullptr) {
      GPU_vertbuf_data_resize(*vbo_data, vbo_len_used);
    }
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Public Object/Curve API
 * \{ */

gpu::Batch *DRW_curve_batch_cache_get_wire_edge(Curve *cu)
{
  CurveBatchCache *cache = curve_batch_cache_get(cu);
  return DRW_batch_request(&cache->batch.curves);
}

gpu::Batch *DRW_curve_batch_cache_get_wire_edge_viewer_attribute(Curve *cu)
{
  CurveBatchCache *cache = curve_batch_cache_get(cu);
  return DRW_batch_request(&cache->batch.curves_viewer_attribute);
}

gpu::Batch *DRW_curve_batch_cache_get_normal_edge(Curve *cu)
{
  CurveBatchCache *cache = curve_batch_cache_get(cu);
  return DRW_batch_request(&cache->batch.edit_normals);
}

gpu::Batch *DRW_curve_batch_cache_get_edit_edges(Curve *cu)
{
  CurveBatchCache *cache = curve_batch_cache_get(cu);
  return DRW_batch_request(&cache->batch.edit_edges);
}

gpu::Batch *DRW_curve_batch_cache_get_edit_verts(Curve *cu)
{
  CurveBatchCache *cache = curve_batch_cache_get(cu);
  return DRW_batch_request(&cache->batch.edit_verts);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Grouped batch generation
 * \{ */

gpu::Batch *DRW_curve_batch_cache_get_edit_faces(Curve *cu)
{
  CurveBatchCache *cache = curve_batch_cache_get(cu);
  return DRW_batch_request(&cache->batch.edit_faces);
}

gpu::Batch *DRW_curve_batch_cache_get_edit_facedots(Curve *cu)
{
  return DRW_batch_request(&curve_batch_cache_get(cu)->batch.edit_facedots);
}

const bke::nurbs::ReadSnapshot *DRW_curve_batch_cache_get_edit_source(Curve *cu)
{
  CurveBatchCache &cache = *curve_batch_cache_get(cu);
  if (cu->nurbs_eval_source || cache.tagged_source_checked) {
    return cache.native_source;
  }
  if (!cu->editnurb || !bke::nurbs::legacy_topology_source_check(cu->editnurb->nurbs)) {
    return nullptr;
  }
  cache.tagged_source_checked = true;
  std::string error;
  /* Reuse the exact source-entry preflight without committing it. The original splines, undo
   * ownership and legacy editing API are untouched. Only display buffers use this snapshot. */
  auto prepared = bke::nurbs::curve_edit_prepare_tagged(
      *cu, bke::nurbs::SelectionMode::Vertex, &error);
  if (!prepared) {
    CLOG_WARN(&LOG_NURBS, "Compatibility overlay for '%s': %s", cu->id.name + 2, error.c_str());
    return nullptr;
  }
  const auto source = prepared->edit->read_snapshot();
  const auto options = bke::nurbs::curve_preview_options(*cu);
  auto evaluation = bke::nurbs::evaluate_mesh(source, options, &error);
  if (!evaluation) {
    CLOG_ERROR(&LOG_NURBS, "Compatibility overlay for '%s': %s", cu->id.name + 2, error.c_str());
    return nullptr;
  }
  cache.native_source = MEM_new<bke::nurbs::ReadSnapshot>(__func__, source);
  cache.tagged_evaluation = MEM_new<bke::nurbs::MeshEvaluation>(__func__, std::move(*evaluation));
  return cache.native_source;
}

/** Source boundary samples are display geometry. Only topology vertices become point handles. */
static void native_curve_create_edit_data(const Object &object, CurveBatchCache &cache)
{
  Vector<float3> positions;
  Vector<uchar4> flags;
  Vector<float4> normals;
  Vector<uint32_t> points;
  Vector<uint32_t> face_points;
  Vector<uint2> lines;
  const auto &object_evaluation = object.runtime->nurbs_evaluation;
  const Curve &curve_data = *id_cast<const Curve *>(object.data);
  const bool show_control_points = (curve_data.flag & CU_SHOW_NURBS_CONTROL_POINTS) != 0;
  const bke::nurbs::MeshEvaluation *evaluation = cache.tagged_evaluation;
  if (!evaluation && object_evaluation && object_evaluation->result) {
    evaluation = &*object_evaluation->result;
  }
  const bool valid = evaluation && cache.native_source && evaluation->source == *cache.native_source;
  const int64_t corners_num = valid ? 3 * evaluation->preview->triangles.size() : 0;
  /* Both buffers have a single tightly packed attribute. Write the overlay straight
   * into requested buffers instead of constructing and copying two temporary arrays. */
  MutableSpan<float3> triangles;
  MutableSpan<uchar4> triangle_flags;
  if (DRW_vbo_requested(cache.edit.face_pos)) {
    GPUVertFormat format{};
    GPU_vertformat_attr_add(&format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
    GPU_vertbuf_init_with_format(*cache.edit.face_pos, format);
    GPU_vertbuf_data_alloc(*cache.edit.face_pos, corners_num);
    if (corners_num) {
      triangles = cache.edit.face_pos->data<float3>();
    }
  }
  if (DRW_vbo_requested(cache.edit.face_data)) {
    GPUVertFormat format{};
    GPU_vertformat_attr_add(&format, "data", gpu::VertAttrType::UINT_8_8_8_8);
    GPU_vertbuf_init_with_format(*cache.edit.face_data, format);
    GPU_vertbuf_data_alloc(*cache.edit.face_data, corners_num);
    if (corners_num) {
      triangle_flags = cache.edit.face_data->data<uchar4>();
    }
  }
  const bool build_faces = DRW_ibo_requested(cache.ibo.edit_faces);
  GPUIndexBufBuilder face_indices;
  MutableSpan<uint3> face_tris;
  int64_t face_tri = 0;
  if (build_faces) {
    GPU_indexbuf_init(&face_indices, GPU_PRIM_TRIS, corners_num / 3, corners_num);
    face_tris = GPU_indexbuf_get_data(&face_indices).cast<uint3>();
  }
  int face_vertices = 0;
  if (valid) {
    const auto &boundary = evaluation->preview->boundary;
    const auto &preview = *evaluation->preview;
    const auto &selection = cache.native_source->selection();
    const auto source_index = bke::nurbs::TopologyIndex::build(cache.native_source->geometry());
    const auto groups = bke::nurbs::face_patch_groups(cache.native_source->geometry(),
                                                      *source_index);
    const auto edges = selection.mode == bke::nurbs::SelectionMode::Face ?
                           bke::nurbs::EdgePatchGroups{} :
                           bke::nurbs::edge_patch_groups(
                               cache.native_source->geometry(), *source_index, groups);
    const int64_t active_face = selection.active && selection.active->domain ==
                                                        bke::nurbs::ElementDomain::Face ?
                                    groups.face_id(selection.active->id) :
                                    0;
    const int64_t active_edge = selection.active && selection.active->domain ==
                                                        bke::nurbs::ElementDomain::Edge ?
                                    edges.edge_id(selection.active->id) :
                                    0;
    auto control_cages = show_control_points ? bke::nurbs::curve_control_cages(
                                                   cache.native_source->geometry(), 1e-9) :
                                               std::nullopt;
    /* An endpoint belongs to every incident control cage. All of its display
     * copies must carry the same selection flags, otherwise a later unselected
     * copy can cover the selected point. Use topology identity, not proximity. */
    Map<int64_t, uchar> control_vertex_flags;
    if (control_cages) {
      for (const auto &cage : *control_cages) {
        if (!cage.uses_source_points) {
          continue;
        }
        const auto &edge = *source_index->edge(cage.edges[0]);
        for (int end = 0; end < 2; end++) {
          const bke::nurbs::CurveControlPointRef ref{cage.source_curve_id,
                                                     end == 0 ? 0 : cage.curve->points_num - 1};
          const uchar flag = (selection.control_points.contains(ref) ? VFLAG_VERT_SELECTED : 0) |
                             (selection.active_control_point == ref ? VFLAG_VERT_ACTIVE : 0);
          control_vertex_flags.lookup_or_add(edge.vertex_ids[end], 0) |= flag;
        }
      }
    }
    Vector<double3> boundary_normals(boundary.positions.size(), double3(0));
    Map<int64_t, double3> face_normals;
    const bool face_mode = flag_is_set(selection.mode, bke::nurbs::SelectionMode::Face);
    int64_t last_face = 0;
    double3 *face_normal = nullptr;
    uchar face_flag = 0;
    /* The input index already distinguishes seams and duplicate points.
     * A shared point needs a separate slot when incident faces have different
     * selection flags. Preserve triangle order and all three corner flags. */
    Array<int> last_slot(build_faces ? preview.points_num() : 0, -1);
    for (const auto &triangle : preview.triangles) {
      if (last_face != triangle.face_id) {
        last_face = triangle.face_id;
        if (face_mode) {
          face_normal = &face_normals.lookup_or_add(last_face, double3(0));
        }
        face_flag = (selection.faces.contains(last_face) ? VFLAG_FACE_SELECTED : 0) |
                    (groups.face_id(last_face) == active_face ? VFLAG_FACE_ACTIVE : 0);
      }
      const bool on_boundary = triangle.points.x < boundary_normals.size() ||
                               triangle.points.y < boundary_normals.size() ||
                               triangle.points.z < boundary_normals.size();
      if (build_faces) {
        uint3 &indices = face_tris[face_tri++];
        for (const int corner : IndexRange(3)) {
          const int point = triangle.points[corner];
          int &slot = last_slot[point];
          if (slot < 0 || triangle_flags[slot].x != face_flag) {
            slot = face_vertices++;
            triangle_flags[slot] = uchar4(face_flag, 0, 0, 0);
            triangles[slot] = float3(preview.position_ref(point));
          }
          indices[corner] = slot;
        }
        BLI_assert(indices.x != indices.y && indices.x != indices.z && indices.y != indices.z);
      }
      if (!face_mode && !on_boundary) {
        continue;
      }
      const double3 points[3] = {preview.position_ref(triangle.points.x),
                                 preview.position_ref(triangle.points.y),
                                 preview.position_ref(triangle.points.z)};
      const double3 normal = math::cross(points[1] - points[0], points[2] - points[0]);
      if (face_normal) {
        *face_normal += normal;
      }
      if (on_boundary) {
        for (const int corner : IndexRange(3)) {
          const int index = triangle.points[corner];
          if (index < boundary_normals.size()) {
            boundary_normals[index] += normal;
          }
        }
      }
    }
    for (double3 &normal : boundary_normals) {
      normal = math::normalize(normal);
    }
    auto vertex_flag = [&](const int64_t id) -> uchar {
      return control_vertex_flags.lookup_default(id, 0) |
             (selection.vertices.contains(id) ? VFLAG_VERT_SELECTED : 0) |
             (selection.active == bke::nurbs::ElementRef{bke::nurbs::ElementDomain::Vertex, id} ?
                  VFLAG_VERT_ACTIVE :
                  0);
    };
    for (const int i : boundary.positions.index_range()) {
      positions.append(float3(boundary.positions[i]));
      const int64_t id = boundary.vertex_ids[i];
      flags.append(uchar4(0, vertex_flag(id), 0, 0));
      normals.append(float4(float3(boundary_normals[i]), 0));
      if (id != 0 && flag_is_set(selection.mode, bke::nurbs::SelectionMode::Vertex) &&
          !edges.hidden_vertex(id))
      {
        points.append(i);
      }
    }
    if (flag_is_set(selection.mode, bke::nurbs::SelectionMode::Face)) {
      const auto centers = bke::nurbs::face_display_centers(
          cache.native_source->geometry(), *evaluation->preview, groups);
      for (const NurbsTopologyFace &face : cache.native_source->geometry().faces) {
        if (groups.face_id(face.id) != face.id) {
          continue;
        }
        const auto *center = centers.lookup_ptr(face.id);
        if (center == nullptr) {
          continue;
        }
        face_points.append(positions.size());
        positions.append(float3(*center));
        const bool active = active_face == face.id;
        flags.append(uchar4(0));
        normals.append(
            float4(float3(math::normalize(face_normals.lookup_default(face.id, double3(0)))),
                   active                            ? -1 :
                   selection.faces.contains(face.id) ? 1 :
                                                       0));
      }
    }

    Map<int64_t, const NurbsCurveGeometry *> source_curves;
    for (const auto &curve : cache.native_source->geometry().curves) {
      source_curves.add_new(curve.id, &curve);
    }
    Set<int64_t> active_face_edges;
    if (selection.mode == bke::nurbs::SelectionMode::Face && active_face) {
      for (const NurbsTopologyFace &face : cache.native_source->geometry().faces) {
        if (groups.face_id(face.id) == active_face) {
          for (const auto &loop : face.loops) {
            for (const auto &use : loop.edge_uses) {
              active_face_edges.add(use.edge_id);
            }
          }
        }
      }
    }
    if (control_cages) {
      for (const auto &cage : *control_cages) {
        const uint32_t control_start = positions.size();
        for (const int i : IndexRange(cage.curve->points_num)) {
          const bke::nurbs::CurveControlPointRef ref{cage.source_curve_id, i};
          uchar flag = !cage.uses_source_points ?
                           0 :
                           (selection.control_points.contains(ref) ? VFLAG_VERT_SELECTED : 0) |
                               (selection.active_control_point == ref ? VFLAG_VERT_ACTIVE : 0);
          if (i == 0 || i == cage.curve->points_num - 1) {
            const auto &edge = *source_index->edge(cage.edges[0]);
            flag |= vertex_flag(edge.vertex_ids[i == 0 ? 0 : 1]);
          }
          points.append(positions.size());
          positions.append(float3(double3(cage.curve->points[i].position)));
          flags.append(uchar4(0, flag, 0, 0));
          normals.append(float4(0));
        }
        for (const int i : IndexRange(cage.curve->points_num - 1)) {
          lines.append({control_start + uint32_t(i), control_start + uint32_t(i + 1)});
        }
      }
    }
    for (const auto &edge : boundary.edges) {
      if (groups.seams.contains(edge.edge_id)) {
        continue;
      }
      const uchar data = (selection.edges.contains(edge.edge_id) ? VFLAG_EDGE_SELECTED : 0) |
                         (active_face_edges.contains(edge.edge_id) ||
                                  edges.edge_id(edge.edge_id) == active_edge ?
                              VFLAG_EDGE_ACTIVE :
                              0);
      const auto *source_edge = source_index->edge(edge.edge_id);
      const NurbsCurveGeometry *curve = source_curves.lookup(source_edge->curve_id);
      const uint32_t start = positions.size();
      const bool straight = curve && curve->order == 2 && curve->points_num == 2;
      int segments = 0;
      for (const int i : edge.samples.index_range()) {
        if (straight && i != 0 && i != edge.samples.size() - 1) {
          continue;
        }
        const auto &sample = edge.samples[i];
        positions.append(float3(boundary.positions[sample.point_index]));
        const int64_t endpoint = source_edge->vertex_ids[i * 2 < edge.samples.size() ? 0 : 1];
        flags.append(uchar4(0, data | vertex_flag(endpoint), 0, 0));
        normals.append(float4(float3(boundary_normals[sample.point_index]), 0));
        segments++;
      }
      for (const int i : IndexRange(segments - 1)) {
        lines.append({start + i, start + i + 1});
      }
    }
  }
  if (build_faces) {
    if (face_vertices < corners_num) {
      GPU_vertbuf_data_len_set(*cache.edit.face_pos, face_vertices);
      GPU_vertbuf_data_len_set(*cache.edit.face_data, face_vertices);
    }
    /* Slots are assigned consecutively on first use, so every emitted vertex
     * is referenced. Supply the range once instead of reducing it per index. */
    BLI_assert(face_tri == face_tris.size());
    if (face_vertices == 0) {
      GPU_indexbuf_build_in_place(&face_indices, cache.ibo.edit_faces);
    }
    else {
      GPU_indexbuf_build_in_place_ex(
          &face_indices, 0, face_vertices - 1, false, cache.ibo.edit_faces);
    }
  }
  if (DRW_vbo_requested(cache.edit.native_normals)) {
    GPUVertFormat format{};
    const uint attr = GPU_vertformat_attr_add(
        &format, "vnor", gpu::VertAttrType::SFLOAT_32_32_32_32);
    GPU_vertformat_alias_add(&format, "norAndFlag");
    GPU_vertbuf_init_with_format(*cache.edit.native_normals, format);
    GPU_vertbuf_data_alloc(*cache.edit.native_normals, normals.size());
    GPU_vertbuf_attr_fill(cache.edit.native_normals, attr, normals.data());
  }
  if (DRW_vbo_requested(cache.edit.pos)) {
    GPUVertFormat format{};
    const uint attr = GPU_vertformat_attr_add(&format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
    GPU_vertbuf_init_with_format(*cache.edit.pos, format);
    GPU_vertbuf_data_alloc(*cache.edit.pos, positions.size());
    GPU_vertbuf_attr_fill(cache.edit.pos, attr, positions.data());
  }
  if (DRW_vbo_requested(cache.edit.data)) {
    GPUVertFormat format{};
    const uint attr = GPU_vertformat_attr_add(&format, "data", gpu::VertAttrType::UINT_8_8_8_8);
    GPU_vertbuf_init_with_format(*cache.edit.data, format);
    GPU_vertbuf_data_alloc(*cache.edit.data, flags.size());
    GPU_vertbuf_attr_fill(cache.edit.data, attr, flags.data());
  }
  if (DRW_ibo_requested(cache.ibo.edit_facedots)) {
    GPUIndexBufBuilder builder;
    GPU_indexbuf_init(&builder, GPU_PRIM_POINTS, face_points.size(), positions.size());
    for (const uint32_t point : face_points) {
      GPU_indexbuf_add_point_vert(&builder, point);
    }
    GPU_indexbuf_build_in_place(&builder, cache.ibo.edit_facedots);
  }
  if (DRW_ibo_requested(cache.ibo.edit_verts)) {
    GPUIndexBufBuilder builder;
    GPU_indexbuf_init(&builder, GPU_PRIM_POINTS, points.size(), positions.size());
    for (const uint32_t point : points) {
      GPU_indexbuf_add_point_vert(&builder, point);
    }
    GPU_indexbuf_build_in_place(&builder, cache.ibo.edit_verts);
  }
  if (DRW_ibo_requested(cache.ibo.edit_lines)) {
    GPUIndexBufBuilder builder;
    GPU_indexbuf_init(&builder, GPU_PRIM_LINES, lines.size(), positions.size());
    for (const uint2 line : lines) {
      GPU_indexbuf_add_line_verts(&builder, line.x, line.y);
    }
    GPU_indexbuf_build_in_place(&builder, cache.ibo.edit_lines);
  }
  if (DRW_vbo_requested(cache.ordered.curves_pos)) {
    GPUVertFormat format{};
    const uint attr = GPU_vertformat_attr_add(&format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
    GPU_vertbuf_init_with_format(*cache.ordered.curves_pos, format);
    GPU_vertbuf_data_alloc(*cache.ordered.curves_pos, positions.size());
    GPU_vertbuf_attr_fill(cache.ordered.curves_pos, attr, positions.data());
  }
  if (DRW_ibo_requested(cache.ibo.curves_lines)) {
    GPUIndexBufBuilder builder;
    GPU_indexbuf_init_ex(&builder, GPU_PRIM_LINE_STRIP, lines.size() * 3, positions.size());
    for (const uint2 line : lines) {
      GPU_indexbuf_add_generic_vert(&builder, line.x);
      GPU_indexbuf_add_generic_vert(&builder, line.y);
      GPU_indexbuf_add_primitive_restart(&builder);
    }
    GPU_indexbuf_build_in_place(&builder, cache.ibo.curves_lines);
  }
}

void DRW_curve_batch_cache_create_requested(Object *ob, const Scene *scene)
{
  BLI_assert(ELEM(ob->type, OB_CURVES_LEGACY, OB_SURF, OB_FONT));

  Curve *cu = id_cast<Curve *>(ob->data);
  CurveBatchCache *cache = curve_batch_cache_get(cu);
  const bool component_overlay = cu->nurbs_eval_source || cache->tagged_evaluation;

  /* Init batches and request VBOs & IBOs */
  if (DRW_batch_requested(cache->batch.curves, GPU_PRIM_LINE_STRIP)) {
    DRW_ibo_request(cache->batch.curves, &cache->ibo.curves_lines);
    DRW_vbo_request(cache->batch.curves, &cache->ordered.curves_pos);
  }
  if (DRW_batch_requested(cache->batch.curves_viewer_attribute, GPU_PRIM_LINE_STRIP)) {
    DRW_ibo_request(cache->batch.curves_viewer_attribute, &cache->ibo.curves_lines);
    DRW_vbo_request(cache->batch.curves_viewer_attribute, &cache->ordered.curves_pos);
    DRW_vbo_request(cache->batch.curves_viewer_attribute, &cache->ordered.attr_viewer);
  }

  /* Edit mode */
  if (DRW_batch_requested(cache->batch.edit_edges, GPU_PRIM_LINES)) {
    DRW_ibo_request(cache->batch.edit_edges, &cache->ibo.edit_lines);
    DRW_vbo_request(cache->batch.edit_edges, &cache->edit.pos);
    DRW_vbo_request(cache->batch.edit_edges, &cache->edit.data);
    if (component_overlay) {
      DRW_vbo_request(cache->batch.edit_edges, &cache->edit.native_normals);
    }
  }
  if (DRW_batch_requested(cache->batch.edit_verts, GPU_PRIM_POINTS)) {
    DRW_ibo_request(cache->batch.edit_verts, &cache->ibo.edit_verts);
    DRW_vbo_request(cache->batch.edit_verts, &cache->edit.pos);
    DRW_vbo_request(cache->batch.edit_verts, &cache->edit.data);
    if (component_overlay) {
      DRW_vbo_request(cache->batch.edit_verts, &cache->edit.native_normals);
    }
  }
  if (DRW_batch_requested(cache->batch.edit_normals, GPU_PRIM_LINES)) {
    DRW_vbo_request(cache->batch.edit_normals, &cache->edit.curves_nor);
  }

  if (component_overlay) {
    if (DRW_batch_requested(cache->batch.edit_faces, GPU_PRIM_TRIS)) {
      DRW_ibo_request(cache->batch.edit_faces, &cache->ibo.edit_faces);
      DRW_vbo_request(cache->batch.edit_faces, &cache->edit.face_pos);
      DRW_vbo_request(cache->batch.edit_faces, &cache->edit.face_data);
    }
    if (DRW_batch_requested(cache->batch.edit_facedots, GPU_PRIM_POINTS)) {
      DRW_ibo_request(cache->batch.edit_facedots, &cache->ibo.edit_facedots);
      DRW_vbo_request(cache->batch.edit_facedots, &cache->edit.pos);
      DRW_vbo_request(cache->batch.edit_facedots, &cache->edit.data);
      DRW_vbo_request(cache->batch.edit_facedots, &cache->edit.native_normals);
    }
    native_curve_create_edit_data(*ob, *cache);
    if (!cache->tagged_evaluation) {
      return;
    }
    /* Compatibility objects still need their regular evaluated wire batches below. */
  }

#ifdef DRW_DEBUG_MESH_CACHE_REQUEST
  printf("-- %s %s --\n", __func__, ob->id.name + 2);
#endif

  /* Generate MeshRenderData flags */
  int mr_flag = 0;
  DRW_ADD_FLAG_FROM_VBO_REQUEST(mr_flag, cache->ordered.curves_pos, CU_DATATYPE_WIRE);
  DRW_ADD_FLAG_FROM_VBO_REQUEST(
      mr_flag, cache->ordered.attr_viewer, CU_DATATYPE_WIRE | CU_DATATYPE_OVERLAY);
  DRW_ADD_FLAG_FROM_IBO_REQUEST(mr_flag, cache->ibo.curves_lines, CU_DATATYPE_WIRE);

  DRW_ADD_FLAG_FROM_VBO_REQUEST(mr_flag, cache->edit.pos, CU_DATATYPE_OVERLAY);
  DRW_ADD_FLAG_FROM_VBO_REQUEST(mr_flag, cache->edit.data, CU_DATATYPE_OVERLAY);
  DRW_ADD_FLAG_FROM_VBO_REQUEST(mr_flag, cache->edit.curves_nor, CU_DATATYPE_NORMAL);
  DRW_ADD_FLAG_FROM_IBO_REQUEST(mr_flag, cache->ibo.edit_verts, CU_DATATYPE_OVERLAY);
  DRW_ADD_FLAG_FROM_IBO_REQUEST(mr_flag, cache->ibo.edit_lines, CU_DATATYPE_OVERLAY);

#ifdef DRW_DEBUG_MESH_CACHE_REQUEST
  printf("  mr_flag %d\n\n", mr_flag);
#endif

  /* The first normal buffer request for a plain wire needs the same deformed
   * splines and viewport resolution that produced the evaluated display.
   * Batch extraction owns this cache until the requested buffers are built. */
  CurveCache *curve_cache = ob->runtime->curve_cache;
  if ((mr_flag & CU_DATATYPE_NORMAL) && ob->type == OB_CURVES_LEGACY && cu->editnurb &&
      !component_overlay && curve_cache && curve_cache->bev.is_empty() &&
      !curve_cache->deformed_nurbs.is_empty())
  {
    BKE_curve_bevelList_make(ob, &curve_cache->deformed_nurbs, false);
  }
  CurveRenderData *rdata = curve_render_data_create(cu, ob->runtime->curve_cache, mr_flag);

  /* Generate VBOs */
  if (DRW_vbo_requested(cache->ordered.curves_pos)) {
    curve_create_curves_pos(rdata, cache->ordered.curves_pos);
  }
  if (DRW_vbo_requested(cache->ordered.attr_viewer)) {
    curve_create_attribute(rdata, *cache->ordered.attr_viewer);
  }
  if (DRW_ibo_requested(cache->ibo.curves_lines)) {
    curve_create_curves_lines(rdata, cache->ibo.curves_lines);
  }
  if (DRW_vbo_requested(cache->edit.pos) || DRW_vbo_requested(cache->edit.data) ||
      DRW_ibo_requested(cache->ibo.edit_verts) || DRW_ibo_requested(cache->ibo.edit_lines))
  {
    curve_create_edit_data_and_handles(
        rdata, cache->edit.pos, cache->edit.data, cache->ibo.edit_verts, cache->ibo.edit_lines);
  }
  if (DRW_vbo_requested(cache->edit.curves_nor)) {
    curve_create_edit_curves_nor(rdata, *cache->edit.curves_nor, scene);
  }

  curve_render_data_free(rdata);

#ifndef NDEBUG
  /* Make sure all requested batches have been setup. */
  for (int i = 0; i < sizeof(cache->batch) / sizeof(void *); i++) {
    BLI_assert(!DRW_batch_requested(((gpu::Batch **)&cache->batch)[i], (GPUPrimType)0));
  }
#endif
}

/** \} */

}  // namespace blender::draw
