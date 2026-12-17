/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include <cstdlib>

/** \file
 * \ingroup bke
 */

namespace blender::bke::nurbs {

/** Return whether diagnostics were enabled through BLENDER_NURBS_DEBUG_LOG at first use. */
inline bool debug_log_enabled()
{
  static const bool enabled = [] {
    const char *path = std::getenv("BLENDER_NURBS_DEBUG_LOG");
    return path != nullptr && path[0] != '\0';
  }();
  return enabled;
}

/** Append one diagnostic line to the path set in BLENDER_NURBS_DEBUG_LOG. */
void debug_log(const char *file, int line, const char *format, ...);

}  // namespace blender::bke::nurbs

#define NURBS_DEBUG_LOG(...) \
  do { \
    if (::blender::bke::nurbs::debug_log_enabled()) { \
      ::blender::bke::nurbs::debug_log(__FILE__, __LINE__, __VA_ARGS__); \
    } \
  } while (false)
