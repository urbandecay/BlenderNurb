# SPDX-FileCopyrightText: 2023 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

set(INC
  ../include
  ../../makesrna
  # RNA_prototypes.hh
  ${CMAKE_BINARY_DIR}/source/blender/makesrna
)

set(INC_SYS
)

set(SRC
  curve_ops.cc
  editcurve.cc
  editcurve_add.cc
  editcurve_paint.cc
  editcurve_pen.cc
  editcurve_query.cc
  editcurve_select.cc
  editcurve_undo.cc
  editfont.cc
  editfont_undo.cc
  editnurbs.cc
  editsolid.cc
  edit_solid_boolean.cc
  solid_cylinder_boolean.hh
  exact_drawing.cc
  exact_drawing.hh
  editnurbs_ops.cc
  editnurbs_cut.cc
  editnurbs_draw.cc
  mesh_sketch_annotations.cc
  mesh_sketch_annotations.hh
  mesh_sketch_preferences.cc
  mesh_sketch_preferences.hh
  editnurbs_bevel.cc

  curve_intern.hh
  ../include/ED_nurbs.hh
  ../include/ED_solid.hh
)

set(LIB
  PRIVATE bf::blenkernel
  PRIVATE bf::bmesh
  PRIVATE bf::animrig
  PRIVATE bf::blenlib
  PRIVATE bf::blentranslation
  PRIVATE bf::depsgraph
  PRIVATE bf::dna
  PRIVATE bf::extern::curve_fit_nd
  PRIVATE bf::geometry
  PRIVATE bf::gpu
  PRIVATE bf::intern::clog
  PRIVATE bf::intern::guardedalloc
  PRIVATE bf::windowmanager
)

blender_add_lib(bf_editor_curve "${SRC}" "${INC}" "${INC_SYS}" "${LIB}")

# RNA_prototypes.hh
add_dependencies(bf_editor_curve bf_rna)
