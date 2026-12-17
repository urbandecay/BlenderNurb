/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include <memory>
#include <optional>
#include <string>

#include "BLI_function_ref.hh"
#include "BLI_math_matrix_types.hh"
#include "SOL_geometry.hh"

namespace blender {
struct Mesh;
struct SolidStorage;
struct BlendWriter;
struct BlendDataReader;
}  // namespace blender

namespace blender::bke::solid_host {

std::shared_ptr<const solid::DisplayMesh> budget_samples(
    const Mesh &mesh, const solid::ValidatedModel &model, int percent, int target,
    bool adaptive, bool analytic, int reference);

/** Copy immutable samples for a rigid move, recycling retired vector capacity. */
std::shared_ptr<solid::DisplayMesh> copy_display_for_transform(
    const Mesh &mesh, const solid::DisplayMesh &source, bool budget);

/** Transfer the last viewport sampling layout only after a validated rigid component edit. */
void transport_budget_samples(
    const Mesh &mesh,
    const std::shared_ptr<const solid::Model> &original,
    FunctionRef<std::shared_ptr<const solid::DisplayMesh>(
        const std::shared_ptr<const solid::DisplayMesh> &)> transport);

/** Update the active budget display only for a certified append. */
void append_budget_samples(const Mesh &mesh, const std::shared_ptr<const solid::Model> &original);

struct Snapshot {
  std::shared_ptr<const solid::Model> model;
  solid::Selection selection;
  uint64_t revision = 0;
  /** Derived double-precision samples belonging to this immutable model (64 segments). */
  std::shared_ptr<const solid::DisplayMesh> display_samples;
  std::optional<solid::ValidatedModel> validation;
};

SolidStorage *storage_create(solid::Model model,
                             solid::Selection selection,
                             std::string *error = nullptr);
SolidStorage *storage_copy(const SolidStorage *source);
void storage_free(SolidStorage *storage);
void storage_write(BlendWriter *writer, const SolidStorage &storage);
void storage_read(BlendDataReader *reader, SolidStorage &storage);
std::optional<Snapshot> read(const Mesh &mesh, std::string *error = nullptr);
/** Select the viewport normal source without changing analytic geometry. */
bool set_display_shading(Mesh &mesh,
                         bool smooth,
                         std::string *error = nullptr,
                         bool analytic = true);
bool display_uses_analytic_normals(const Mesh &mesh);
bool display_is_flat(const Mesh &mesh);
/** Read only source identities from the edit selection; never import display coordinates. */
std::optional<Snapshot> read_edit(const Mesh &mesh, std::string *error = nullptr);
void sync_edit_selection(Mesh &mesh);
std::shared_ptr<const solid::SplineDisplayCache> read_spline_display_cache(const Mesh &mesh);

/** Only source snapshots may be published. Display edits cannot be imported as source.
 * Selection-only updates retain the immutable model and its display sampling cache. */
bool publish(Mesh &mesh,
             Snapshot candidate,
             uint64_t expected_revision,
             std::string *error = nullptr);
bool publish(Mesh &mesh,
             Snapshot candidate,
             uint64_t expected_revision,
             std::shared_ptr<const solid::SplineDisplayCache> spline_cache,
             std::string *error);

/** Apply a datablock transform to the independent source, then regenerate its display. */
bool transform_mesh(Mesh &mesh, const float4x4 &matrix, std::string *error = nullptr);

struct MeshDeleter {
  void operator()(Mesh *mesh) const;
};
using OwnedMesh = std::unique_ptr<Mesh, MeshDeleter>;
OwnedMesh display_mesh(const Snapshot &source,
                       int circle_segments = 64,
                       std::string *error = nullptr,
                       bool analytic_normals = true);
/** Build a material-free viewport mesh from the selected budget samples. */
OwnedMesh budget_display_mesh(const Mesh &mesh, const Snapshot &source);
/** Rebuild the saved display and retain its spline samples for the next edit. */
OwnedMesh display_mesh_after_read(Mesh &mesh, Snapshot source, std::string *error);

}  // namespace blender::bke::solid_host
