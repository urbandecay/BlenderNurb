/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once
#include "SOL_face_regions.hh"

#include <map>
#include <set>

namespace blender::solid::detail {
struct SharedFaceDecision { Id face = 0; bool keep = false; };
/** Complete automatic discovery supplies separately PROVED shared-region
 * decisions. These do not invent Inside/Outside states. Public ordinary face
 * selection and supplied-graph classification retain their strict contracts. */
std::optional<BooleanFaceSelection> select_resolved_boolean_faces(
    const Model &source,std::span<const ClassifiedFaceRegion> regions,BooleanOperation operation,
    std::span<const SharedFaceDecision> shared,std::string *error);

/** Separate closed contact sectors. A rounded endpoint is eligible only when
 * complete discovery certified the specific edge and native vertex together. */
std::optional<NativeFaceAssembly> assemble_complete_boolean_faces(
    const Model &source,
    std::span<const Id> faces,
    std::string *error,
    const std::set<std::pair<Id, Id>> &certified_endpoints = {},
    const FaceMaterialWalks &material_walks = {});

struct OperandEndpointOrigin {
  Id edge;
  Id vertex;
  int end;
};
using OperandEndpointOrigins = std::map<Id, std::vector<OperandEndpointOrigin>>;

/** Check a reconstructed operand using the already proved chart walks and original corner fans. */
std::optional<NativeFaceAssembly> assemble_reconstructed_operand_faces(
    const Model &source,
    std::span<const Id> faces,
    const FaceMaterialWalks &material_walks,
    const OperandEndpointOrigins &endpoint_origins,
    std::string *error);
}  // namespace blender::solid::detail
