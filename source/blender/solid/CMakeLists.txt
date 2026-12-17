# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

# Deliberately independent: no curve, surface, BMesh, NURBS or Blender kernel libraries.
add_library(bf_solid_analytic STATIC
  geometry.cc
  affine_source.cc
  affine_source_internal.hh
  intersections.cc
  spline_plane.cc
  spline_plane_face.cc
  spline_plane_face.hh
  spline_sweep.cc
  spline_sweep.hh
  parametric.cc
  surface_bounds.cc
  surface_search.cc
  regular_surface_cuts.cc
  regular_surface_cuts.hh
  uv_arrangement.cc
  uv_regions.cc
  face_regions.cc
  parameter_curves.cc
  parameter_correspondence.cc
  parameter_fit.cc
  intersection_maps.cc
  edge_partition.cc
  intersection_graph.cc
  intersection_partition.cc
  planar_cut_crossings.cc
  planar_line_conic_crossings.cc
  planar_mixed_crossings.cc
  analytic_cut_faces.cc
  analytic_operand_regions.cc
  analytic_region_classification.cc
  affine_rim_recovery.cc
  affine_rim_recovery.hh
  boolean_separated_analytic.cc
  boolean_analytic_graph.cc
  boolean_editor_analytic.cc
  boolean_mapped_seams.cc
  spherical_cut_crossings.cc
  boundary_plane.cc
  planar_section.cc
  planar_pair.cc
  coplanar_overlay.cc
  quadric.cc
  conic_intersections.cc
  boolean.cc
  boolean_selection.cc
  boolean_native_assembly.cc
  boolean_sheet_split.cc
  boolean_split_rejoin.cc
  boolean_shell_volume.cc
  boolean_replay.cc
  boolean_pave.cc
  boolean_face.cc
  boolean_sew.cc
  boolean_rounded_box.cc
  boolean_rounded_box.hh
  boolean_periodic.cc
  boolean_clip.cc
  boolean_partition.cc
  boolean_convex.cc
  boolean_cells.cc
  boolean_unify.cc
  boolean_planar_clip.cc
  boolean_planar_region.cc
  boolean_cylinder_unify.cc
  classify.cc
  spline.cc
  editing.cc
  dissolve.cc
  fillet.cc
  fillet_wire.cc
  fillet_vertices.cc
  fillet_trimmed.cc
  display.cc
  storage.cc
  SOL_geometry.hh
  SOL_intersections.hh
  SOL_parametric.hh
  SOL_surface_search.hh
  SOL_uv_arrangement.hh
  SOL_parameter_curves.hh
  SOL_face_regions.hh
  SOL_edge_partition.hh
  SOL_intersection_graph.hh
  SOL_quadric.hh
  SOL_coplanar.hh
  SOL_boolean.hh
  SOL_sheet_split.hh
  SOL_boolean_replay.hh
  SOL_classify.hh
  SOL_clip.hh
  SOL_partition.hh
  SOL_cells.hh
  SOL_unify.hh
  SOL_planar_clip.hh
  SOL_planar_region.hh
  SOL_cylinder_unify.hh
  SOL_spline.hh
  boolean_pave.hh
  fillet_corner_grid.hh
  fillet_intern.hh
  id_index.hh
  exact_predicates.hh
  native_endpoint_jet.hh
  planar_projection.hh
  spline_chart_boundary.hh
  spline_identity.hh
  spline_plane_internal.hh
  spline_sampling.hh
  generator_identity.hh
  line_plane_root.hh
  boundary_interface.hh
  reused_boundary_roots.hh
  boundary_root_identity.hh
  shared_planar_regions.hh
  shared_spline_regions.hh
  shared_curve_trims.hh
  boolean_selection_internal.hh
  analytic_classification_policy.hh
  face_groups.hh
  sheet_groups.hh
  extrusion.hh
)
target_include_directories(bf_solid_analytic PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_features(bf_solid_analytic PUBLIC cxx_std_20)
find_package(Threads REQUIRED)
target_link_libraries(bf_solid_analytic PRIVATE Threads::Threads bf::blenlib bf::intern::guardedalloc)
if(WITH_SOLID_SMLIB)
  include(smlib.cmake)
endif()

# Diagnostic request replay works without loading Blender or the user's scene.
add_executable(solid_boolean_replay tools/boolean_replay_main.cc)
target_link_libraries(solid_boolean_replay PRIVATE bf_solid_analytic bf::blenlib bf::intern::guardedalloc)

if(WITH_GTESTS)
  add_executable(solid_coplanar_test tests/coplanar_test.cc)
  target_link_libraries(solid_coplanar_test PRIVATE bf_solid_analytic)
  add_test(NAME solid_coplanar_test COMMAND solid_coplanar_test)
  add_executable(solid_closed_analytic_test tests/closed_analytic_test.cc)
  target_link_libraries(solid_closed_analytic_test PRIVATE bf_solid_analytic)
  add_test(NAME solid_closed_analytic_test COMMAND solid_closed_analytic_test)
  add_executable(solid_conic_test tests/conic_test.cc)
  target_link_libraries(solid_conic_test PRIVATE bf_solid_analytic)
  add_test(NAME solid_conic_test COMMAND solid_conic_test)
  add_executable(solid_spline_plane_test tests/spline_plane_test.cc)
  target_link_libraries(solid_spline_plane_test PRIVATE bf_solid_analytic)
  add_test(NAME solid_spline_plane_test COMMAND solid_spline_plane_test)
  add_executable(solid_parameter_fit_test tests/parameter_fit_test.cc)
  target_link_libraries(solid_parameter_fit_test PRIVATE bf_solid_analytic)
  add_test(NAME solid_parameter_fit_test COMMAND solid_parameter_fit_test)
  add_executable(solid_face_selection_test tests/face_selection_test.cc)
  target_link_libraries(solid_face_selection_test PRIVATE bf_solid_analytic)
  add_test(NAME solid_face_selection_test COMMAND solid_face_selection_test)
  add_executable(solid_intersection_graph_test tests/intersection_graph_test.cc)
  target_link_libraries(solid_intersection_graph_test PRIVATE bf_solid_analytic)
  add_test(NAME solid_intersection_graph_test COMMAND solid_intersection_graph_test)
  add_executable(solid_parameter_correspondence_test tests/parameter_correspondence_test.cc)
  target_link_libraries(solid_parameter_correspondence_test PRIVATE bf_solid_analytic)
  add_test(NAME solid_parameter_correspondence_test COMMAND solid_parameter_correspondence_test)
  add_executable(solid_face_regions_test tests/face_regions_test.cc)
  target_link_libraries(solid_face_regions_test PRIVATE bf_solid_analytic)
  add_test(NAME solid_face_regions_test COMMAND solid_face_regions_test)
  add_executable(solid_quadric_test tests/quadric_test.cc)
  target_link_libraries(solid_quadric_test PRIVATE bf_solid_analytic)
  add_test(NAME solid_quadric_test COMMAND solid_quadric_test)
  add_executable(solid_edge_partition_test tests/edge_partition_test.cc)
  target_link_libraries(solid_edge_partition_test PRIVATE bf_solid_analytic)
  add_test(NAME solid_edge_partition_test COMMAND solid_edge_partition_test)
  add_executable(solid_uv_arrangement_test tests/uv_arrangement_test.cc)
  target_link_libraries(solid_uv_arrangement_test PRIVATE bf_solid_analytic)
  add_test(NAME solid_uv_arrangement_test COMMAND solid_uv_arrangement_test)
  add_executable(solid_source_spline_test tests/source_spline_test.cc)
  target_link_libraries(solid_source_spline_test PRIVATE bf_solid_analytic)
  add_test(NAME solid_source_spline_test COMMAND solid_source_spline_test)
  add_executable(solid_parametric_test tests/parametric_test.cc)
  target_link_libraries(solid_parametric_test PRIVATE bf_solid_analytic)
  add_test(NAME solid_parametric_test COMMAND solid_parametric_test)
  add_executable(solid_boolean_replay_test tests/boolean_replay_test.cc)
  target_link_libraries(solid_boolean_replay_test PRIVATE bf_solid_analytic)
  add_test(NAME solid_boolean_replay_test COMMAND solid_boolean_replay_test)
  add_executable(solid_affine_source_test tests/affine_source_test.cc)
  target_link_libraries(solid_affine_source_test PRIVATE bf_solid_analytic)
  add_test(NAME solid_affine_source_test COMMAND solid_affine_source_test)
  add_executable(solid_boolean_contract_test tests/boolean_contract_test.cc)
  target_link_libraries(solid_boolean_contract_test PRIVATE bf_solid_analytic)
  add_test(NAME solid_boolean_contract_test COMMAND solid_boolean_contract_test)
  add_executable(solid_planar_region_test tests/planar_region_test.cc)
  target_link_libraries(solid_planar_region_test PRIVATE bf_solid_analytic)
  add_test(NAME solid_planar_region_test COMMAND solid_planar_region_test)
  add_executable(solid_cylinder_unify_test tests/cylinder_unify_test.cc)
  target_link_libraries(solid_cylinder_unify_test PRIVATE bf_solid_analytic)
  add_test(NAME solid_cylinder_unify_test COMMAND solid_cylinder_unify_test)
  add_executable(solid_planar_clip_test tests/planar_clip_test.cc)
  target_link_libraries(solid_planar_clip_test PRIVATE bf_solid_analytic)
  add_test(NAME solid_planar_clip_test COMMAND solid_planar_clip_test)
  add_executable(solid_unify_test tests/unify_test.cc)
  target_link_libraries(solid_unify_test PRIVATE bf_solid_analytic)
  add_test(NAME solid_unify_test COMMAND solid_unify_test)
  add_executable(solid_cells_test tests/cells_test.cc)
  target_link_libraries(solid_cells_test PRIVATE bf_solid_analytic)
  add_test(NAME solid_cells_test COMMAND solid_cells_test)
  add_executable(solid_clip_test tests/clip_test.cc)
  target_link_libraries(solid_clip_test PRIVATE bf_solid_analytic)
  add_test(NAME solid_clip_test COMMAND solid_clip_test)
  add_executable(solid_classify_test tests/classify_test.cc)
  target_link_libraries(solid_classify_test PRIVATE bf_solid_analytic)
  add_test(NAME solid_classify_test COMMAND solid_classify_test)
  add_executable(solid_spline_test tests/spline_test.cc)
  target_link_libraries(solid_spline_test PRIVATE bf_solid_analytic)
  add_test(NAME solid_spline_test COMMAND solid_spline_test)
  add_executable(solid_boolean_face_test tests/boolean_face_test.cc)
  target_link_libraries(solid_boolean_face_test PRIVATE bf_solid_analytic)
  add_test(NAME solid_boolean_face_test COMMAND solid_boolean_face_test)
  add_executable(solid_analytic_test tests/geometry_test.cc)
  target_link_libraries(solid_analytic_test PRIVATE bf_solid_analytic)
  add_test(NAME solid_analytic_test COMMAND solid_analytic_test)
  add_executable(solid_editing_test tests/editing_test.cc)
  target_link_libraries(solid_editing_test PRIVATE bf_solid_analytic)
  add_test(NAME solid_editing_test COMMAND solid_editing_test)
  add_executable(solid_intersection_test tests/intersections_test.cc)
  target_link_libraries(solid_intersection_test PRIVATE bf_solid_analytic)
  add_test(NAME solid_intersection_test COMMAND solid_intersection_test)
  add_executable(solid_boolean_test tests/boolean_test.cc)
  target_link_libraries(solid_boolean_test PRIVATE bf_solid_analytic)
  add_test(NAME solid_boolean_test COMMAND solid_boolean_test)
endif()
