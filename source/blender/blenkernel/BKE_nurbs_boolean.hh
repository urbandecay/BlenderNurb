/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "BKE_nurbs_topology_edit.hh"

namespace blender::solid {
enum class BooleanOperation;
struct BooleanReplay;
struct Model;
}

namespace blender::bke::nurbs {

struct LinkedComponents;

struct BooleanShellOwner {
  int index;
  std::optional<int> orientation;
};

/** Return the owning shell index and any verified orientation for each selected shell.
 * A cavity must be strictly inside its unique owner and have the opposite orientation.
 * The first fixed_roots shells remain operands when searching for additional cavities. */
std::optional<Vector<BooleanShellOwner>> boolean_cavity_shell_owners(
    const NurbsGeometry &source,
    Span<LinkedComponents> shells,
    size_t fixed_roots,
    std::string *r_error = nullptr);

struct BooleanOperand {
  Span<int64_t> faces;
  std::optional<int> orientation;
};

/** Solve two closed native face groups through the Solid kernel. A successful
 * candidate retains the Curve owner, its unrelated components and exact
 * NURBS coefficients. Supported result carriers are written as NURBS source. */
std::optional<TopologyEditResult> boolean_solid_components(const NurbsGeometry &source,
                                                            BooleanOperand target,
                                                            BooleanOperand cutter,
                                                            solid::BooleanOperation operation,
                                                            bool keep_cutter,
                                                            std::string *r_error = nullptr,
                                                            solid::BooleanReplay *r_failure = nullptr,
                                                            bool prefer_alternate_chart = false);

/** Keep both the inside and outside of target as independently editable pieces. */
std::optional<TopologyEditResult> split_solid_components(const NurbsGeometry &source,
                                                       BooleanOperand target,
                                                       BooleanOperand cutter,
                                                       bool keep_cutter,
                                                       std::string *r_error = nullptr,
                                                       solid::BooleanReplay *r_failure = nullptr);

/** Divide one open target sheet along its finite intersection with a cutter. */
std::optional<TopologyEditResult> split_sheet_components(const NurbsGeometry &source,
                                                       BooleanOperand target,
                                                       BooleanOperand cutter,
                                                       bool keep_cutter,
                                                       std::string *r_error = nullptr);

/** Divide a closed solid with a bounded sheet and cap both sides from the cutter. */
std::optional<TopologyEditResult> split_solid_with_sheet(const NurbsGeometry &source,
                                                        BooleanOperand target,
                                                        BooleanOperand cutter,
                                                        bool keep_cutter,
                                                        std::string *r_error = nullptr);

/** Append editable section curves from two bounded surface components. */
std::optional<TopologyEditResult> section_components(const NurbsGeometry &source,
                                                    BooleanOperand first,
                                                    BooleanOperand second,
                                                    std::string *r_error = nullptr);

/** Weld compatible selected sheet borders into one closed outward-oriented body. */
std::optional<TopologyEditResult> stitch_solid(const NurbsGeometry &source,
                                              Span<int64_t> faces,
                                              double tolerance,
                                              std::string *r_error = nullptr);

/** Prepare a private Solid Boolean retry with verified alternate charts for legacy rounded
 * patches. Only the recognized face supports and their parameter curves change. */
bool rechart_legacy_solid_round_corners(const solid::Model &model, solid::Model &repaired);

}  // namespace blender::bke::nurbs
