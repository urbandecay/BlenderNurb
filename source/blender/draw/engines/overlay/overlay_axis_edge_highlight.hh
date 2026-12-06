/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup overlay
 */

#pragma once

namespace blender::draw {

class View;

namespace overlay {

struct Resources;
struct State;

void draw_axis_edge_highlight(Resources &resources, const State &state, const View &view);

}  // namespace overlay
}  // namespace blender::draw
