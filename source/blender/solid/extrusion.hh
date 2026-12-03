/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once
#include "SOL_geometry.hh"

namespace blender::solid {
namespace detail {
Curve translated_extrusion_curve(const Curve &curve, Id id, Vec3 offset);
bool set_spline_extrusion_rim_parameters(Face &wall, const Edge &edge, std::string *error);
}

/** Own a checked, immutable input throughout a modal extrusion. */
class PreparedExtrusion {
  Profile profile_;
  std::shared_ptr<const std::vector<double>> source_spline_bounds_;
  std::shared_ptr<const DisplayMesh> display_cache_;
  std::vector<int> cap_points_;
  double sampled_distance_ = 0;
  uint8_t validated_distance_signs_ = 0;
  explicit PreparedExtrusion(Profile profile) : profile_(std::move(profile)) {}
 public:
  static std::optional<PreparedExtrusion> create(Profile profile, std::string *error = nullptr);
  static std::optional<PreparedExtrusion> create(Profile profile,
                                                const ValidatedModel &source,
                                                std::string *error = nullptr);
  struct Preview {
    std::shared_ptr<const Model> model;
    Selection selection;
    std::optional<ValidatedModel> validation;
    std::shared_ptr<const DisplayMesh> samples;
    std::vector<EditedFaceSource> face_sources;
  };
  std::optional<Preview> preview(
      double distance,
      bool analytic,
      std::string *error = nullptr,
      std::shared_ptr<const SplineDisplayCache> *spline_cache = nullptr);
  /** Final geometry with verified construction history and a publication certificate. */
  std::optional<Preview> execute(double distance, std::string *error = nullptr) const;
  Vec3 normal() const { return profile_.normal; }
  bool has_source_frame() const { return bool(profile_.model.affine_source); }
  std::optional<EditResult> evaluate(double distance, std::string *error = nullptr) const;
};

/** Cache the topology and display samples for a face-region extrusion modal preview. */
class PreparedFaceRegionExtrusion {
  struct Impl;
  std::unique_ptr<Impl> impl_;
  explicit PreparedFaceRegionExtrusion(std::unique_ptr<Impl> impl);

 public:
  struct Preview {
    std::shared_ptr<const Model> model;
    Selection selection;
    std::optional<ValidatedModel> validation;
    std::shared_ptr<const DisplayMesh> samples;
    std::vector<EditedFaceSource> face_sources;
  };

  PreparedFaceRegionExtrusion(PreparedFaceRegionExtrusion &&) noexcept;
  PreparedFaceRegionExtrusion &operator=(PreparedFaceRegionExtrusion &&) noexcept;
  ~PreparedFaceRegionExtrusion();

  static std::optional<PreparedFaceRegionExtrusion> create(
      std::shared_ptr<const Model> model,
      Selection selection,
      std::string *error = nullptr,
      const ValidatedModel *validation = nullptr);
  std::optional<Preview> preview(
      Vec3 offset,
      bool analytic,
      std::string *error = nullptr,
      std::shared_ptr<const SplineDisplayCache> *spline_cache = nullptr);
};
}  // namespace blender::solid
