/* SPDX-FileCopyrightText: 2023 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup bmesh
 */

#include "BLI_span.hh"

#include "bmesh_class.hh"

namespace blender {

/**
 * Geometry must be completely isolated.
 */
void BM_mesh_copy_arrays(BMesh *bm_src,
                         BMesh *bm_dst,
                         BMVert **verts_src,
                         uint verts_src_len,
                         BMEdge **edges_src,
                         uint edges_src_len,
                         BMFace **faces_src,
                         uint faces_src_len);

/** Append disjoint copies of complete components and replace the input pointers with their
 * copies. The caller supplies each vertex and edge used by the faces and ensures that
 * vertex and edge indices are current. Normals and custom data are copied with the geometry. */
void BM_mesh_duplicate_components(BMesh &bm,
                                  MutableSpan<BMVert *> vertices,
                                  MutableSpan<BMEdge *> edges,
                                  MutableSpan<BMFace *> faces);

}  // namespace blender
