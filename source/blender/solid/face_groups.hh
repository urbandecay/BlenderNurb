/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once
#include "SOL_geometry.hh"
#include <algorithm>
#include <map>
#include <set>

namespace blender::solid::detail {
/** Retain a logical patch's anchor if present, otherwise use its lowest surviving ID. */
inline void rebase_face_groups(Model &model)
{
  std::set<Id> retained;
  std::map<Id,Id> groups;
  for (const Face &f : model.faces) {
    retained.insert(f.id);
    if (f.group) {
      auto [entry,inserted] = groups.emplace(f.group,f.id);
      if (!inserted) entry->second = std::min(entry->second,f.id);
    }
  }
  for (Face &f : model.faces)
    if (f.group && !retained.contains(f.group)) f.group = groups.at(f.group);
}
}  // namespace blender::solid::detail
