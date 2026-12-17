/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include <unordered_map>

#include "BKE_solid_host.hh"
#include "BLI_function_ref.hh"

namespace blender {
struct bContext;
struct Object;
struct BMPartialUpdate;
}  // namespace blender

namespace blender::ed::solid_editor {

using FaceOrigins = std::unordered_map<solid::Id, solid::Id>;
struct AppearanceBackup;

bool edit_poll(bContext *C);

/** Pick an eligible native face through the current evaluated Solid display mesh. */
std::optional<solid::Id> preview_face_under_cursor(bContext *C,
                                                   Object &object,
                                                   FunctionRef<bool(solid::Id)> eligible,
                                                   const int mval[2],
                                                   std::string &error);

/** Independent-source edit session. Display geometry is replaceable output, never input. */
class Session {
  Object *object_;
  bke::solid_host::Snapshot source_;
  uint64_t revision_;
  bool rigid_selection_ = false;
  bool shared_translation_only_ = false;
  bool extrusion_cap_translation_ = false;
  /** A face translation with only straight planar neighbors can deform the display exactly. */
  struct PlanarPoint {
    solid::Vec3 position;
    bool moving;
  };
  std::vector<std::vector<PlanarPoint>> planar_faces_;
  std::vector<bool> display_position_mask_, display_normal_mask_;
  BMPartialUpdate *partial_cache_ = nullptr;
  std::vector<bool> partial_mask_;
  std::vector<solid::Vec3> display_positions_, display_normals_;
  std::unique_ptr<AppearanceBackup> appearance_backup_;
  solid::Affine display_matrix_;
  bool display_preview_ = false;
  bool display_restored_ = false;
  bool reuse_spline_display_ = false;
  bool local_extrusion_display_ = false;
  std::shared_ptr<const solid::SplineDisplayCache> source_spline_display_cache_;
  std::shared_ptr<const solid::SplineDisplayCache> spline_display_cache_;
  Session(Object &object, bke::solid_host::Snapshot source);

 public:
  ~Session();
  Session(const Session &) = delete;
  Session &operator=(const Session &) = delete;
  static std::unique_ptr<Session> begin(bContext *C, std::string *error = nullptr);
  static std::unique_ptr<Session> begin(Object &object, std::string *error);
  Object &object() const
  {
    return *object_;
  }
  const bke::solid_host::Snapshot &source() const
  {
    return source_;
  }
  void reuse_spline_display();
  std::shared_ptr<const solid::SplineDisplayCache> *spline_display_cache()
  {
    return reuse_spline_display_ ? &spline_display_cache_ : nullptr;
  }
  bool apply(bContext *C,
             solid::EditResult candidate,
             std::string *error = nullptr,
             bool reuse_topology = false,
             const solid::Affine *affine = nullptr,
             std::shared_ptr<const solid::DisplayMesh> samples = nullptr,
             const FaceOrigins *face_origins = nullptr,
             bool try_append = false);
  const solid::ValidatedModel *validate_source(std::string *error);
  /** Publish a preview that already owns the exact immutable model certificate and samples. */
  bool apply(bContext *C,
             bke::solid_host::Snapshot candidate,
             std::string *error = nullptr,
             bool reuse_topology = false,
             std::span<const solid::EditedFaceSource> face_sources = {});
  bool apply_extrusion(bContext *C,
                       bke::solid_host::Snapshot candidate,
                       std::string &error,
                       bool reuse_topology,
                       std::span<const solid::EditedFaceSource> face_sources);
  bool has_local_extrusion_display() const
  {
    return local_extrusion_display_;
  }
  bool restore(bContext *C, std::string *error = nullptr);
  bool can_preview_affine(const solid::Affine &matrix) const;
  bool has_affine_preview() const
  {
    return display_preview_;
  }
  bool preview_affine(bContext *C,
                      const solid::Affine &matrix,
                      std::string *error,
                      bool use_source_samples = false);
  /** Apply a source transform without modifying the snapshot or its validation. */
  std::optional<solid::EditResult> transformed(const solid::Affine &matrix, std::string *error) const;
  bool commit_affine(bContext *C, std::string *error);
};

}  // namespace blender::ed::solid_editor
