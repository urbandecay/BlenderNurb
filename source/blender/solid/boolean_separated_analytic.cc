/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_face_regions.hh"

#include <set>
#include <stdexcept>

namespace blender::solid {
std::optional<NativeFaceAssembly> boolean_separated_analytic_face_groups(
    const Model &source,std::span<const AnalyticFaceRegion> first,
    std::span<const AnalyticFaceRegion> second,BooleanOperation operation,
    SeparatedAnalyticBooleanOptions options,std::string *error) try
{
  if (operation != BooleanOperation::Union && operation != BooleanOperation::Intersect &&
      operation != BooleanOperation::Subtract)
    throw std::runtime_error("Invalid separated analytic Boolean operation");
  if (first.empty() || second.empty() || first.size() > 4096 || second.size() > 4096 ||
      first.size()+second.size() > 4096)
    throw std::runtime_error("Separated analytic Boolean requires two nonempty bounded face groups");
  if (options.classification.allow_boundary_contact)
    throw std::runtime_error("Separated analytic Boolean requires strict boundary separation");
  std::set<Id> owned;
  std::array<std::vector<Id>,2> operands;
  const std::array groups{first,second};
  for (size_t i = 0; i < groups.size(); ++i)
    for (const auto &request : groups[i]) {
      if (!face(source,request.face) || !owned.insert(request.face).second)
        throw std::runtime_error("Separated analytic Boolean has missing, repeated or shared face IDs");
      operands[i].push_back(request.face);
    }
  std::string message;
  for (const auto &operand : operands)
    if (!assemble_native_faces(source,operand,true,&message))
      throw std::runtime_error("Separated analytic Boolean input closure: "+message);
  std::vector<ClassifiedFaceRegion> classified;
  for (size_t i = 0; i < groups.size(); ++i) {
    const auto states = classify_separated_analytic_regions(source,groups[i],groups[1-i],
        i == 0 ? BooleanOperand::First : BooleanOperand::Second,options.classification,&message);
    if (!states) throw std::runtime_error("Separated analytic Boolean classification: "+message);
    for (const auto &state : *states) {
      if (state.membership == FaceRegionMembership::Unresolved)
        throw std::runtime_error("Separated analytic Boolean has unresolved boundary membership");
      classified.push_back(state);
    }
  }
  const auto selected = select_boolean_face_regions(source,classified,operation,&message);
  if (!selected) throw std::runtime_error("Separated analytic Boolean selection: "+message);
  const auto assembled = assemble_native_faces(selected->model,selected->kept,true,&message);
  if (!assembled) throw std::runtime_error("Separated analytic Boolean assembly: "+message);
  return assembled;
}
catch (const std::exception &failure) {
  if (error) *error = failure.what();
  return {};
}
}  // namespace blender::solid
