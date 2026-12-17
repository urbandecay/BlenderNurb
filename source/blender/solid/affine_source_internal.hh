/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once
#include "SOL_geometry.hh"
#include <span>

namespace blender::solid {
/** Immutable, bounded common-frame construction reference. Never trust it
 * without replaying its transforms and matching the COMPLETE flat source. */
struct AffineSource {
  std::vector<uint8_t> original;
  std::vector<Affine> transforms;
  // Runtime-only full flat payload (excluding storage checksum). Only used to extend a matching
  // history. Consumers still independently replay and verify the reference.
  std::vector<uint8_t> last_output;
};
namespace detail {
double maximum_trim_stretch(const Affine &matrix);
constexpr size_t max_affine_source_bytes = 16 << 20;
constexpr size_t max_affine_steps = 64;
constexpr size_t max_affine_work = 1048576;
std::vector<uint8_t> encode_flat_source(const Model &model);
std::vector<uint8_t> affine_history_key(const Model &model, size_t expected_bytes = 0);
std::optional<Model> transform_complete_geometry(const Model &model,const Affine &matrix,
                                                 std::string *error = nullptr);
/** Derive an exactly reversible local frame for two spline bodies.
 * Prefer this frame when the distance from the origin is large relative to the body. */
std::optional<AffineSourceFrame> center_spline_boolean_operands(
    const Model &model, std::span<const Id> first, std::span<const Id> second,
    bool &r_prefer_centered);
/** Use the same exact temporary translation for a spline body and its finite
 * cutter sheet when the world-space sheet partition is unresolved. */
std::optional<AffineSourceFrame> center_spline_sheet_operands(
    const Model &model, std::span<const Id> target, std::span<const Id> cutter);
void remember_affine_source(const Model &before,Model &after,const Affine &matrix);
/** Optional preservation for isolated complete components. Declines unproved
 * pullbacks, shared supports, deformations and numerically lost world motion. */
std::optional<EditResult> translate_affine_components(
    const Model &model,const Selection &normalized,Vec3 world_delta);
/** Transform whole connected pieces, retaining their UV charts and other pieces' supports. */
std::optional<EditResult> transform_source_components(const Model &model,
                                                      Selection selection,
                                                      const Affine &matrix,
                                                      std::string *error);

std::optional<EditResult> translate_source_components(const Model &model,
                                                      Selection selection,
                                                      Vec3 delta,
                                                      std::string *error);
/** Refit just the straight planar faces touched by a partial transform. */
std::optional<EditResult> deform_planar_subset(const Model &model,
                                               const Selection &selection,
                                               const Affine &matrix,
                                               std::string *error,
                                               bool &handled);
/** Preserve a verified frame while sweeping vertices/edges by a proved vector. */
std::optional<EditResult> extrude_affine_elements(
    const Model &model,const Selection &normalized,Vec3 offset);
/** Attach a fresh reference only when authored face extrusion reproduces the
 * COMPLETE ordinary result, including geometry, incidence and selection. */
void remember_affine_face_extrusion(const Model &model,const Selection &normalized,
                                    Vec3 offset,EditResult &result);
/** Preserve the frame when a sketch loop gains a planar face. */
void remember_affine_profile_fill(const Model &source, Profile &profile);
std::optional<Vec3> pullback_affine_vector(std::span<const Affine> transforms, Vec3 vector);
/** Attach history only if the authored extrusion replays to the ordinary edit. */
void remember_replayed_extrusion(const AffineSourceFrame &frame,
                                 Id first_new_id,
                                 EditResult local,
                                 EditResult &result);
std::shared_ptr<const AffineSource> restore_affine_source(
    const Model &current,std::vector<uint8_t> original,std::vector<Affine> transforms);
}  // namespace detail
}  // namespace blender::solid
