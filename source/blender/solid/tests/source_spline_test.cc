/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_geometry.hh"
#include "SOL_face_regions.hh"
#include "SOL_spline.hh"
#include "SOL_parameter_curves.hh"
#include "extrusion.hh"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <numbers>

using namespace blender::solid;
namespace {
void require(bool value, const char *message)
{
  if (!value) { std::cerr << message << '\n'; std::exit(1); }
}
void checksum(std::vector<uint8_t> &bytes)
{
  uint64_t h = 14695981039346656037ull;
  for (size_t i = 0; i < bytes.size() - 8; ++i) h = (h ^ bytes[i]) * 1099511628211ull;
  for (int i = 0; i < 8; ++i) bytes[bytes.size() - 8 + i] = uint8_t(h >> (8 * i));
}
Model fixture()
{
  RationalBSplineCurve spline{2, {0,0,0,1,1,1}, {{0,0,0},{.5,.3,0},{1,0,0}}, {1,.7,1}};
  auto c = bspline_curve(spline);
  require(bool(c), "Spline snapshot failed");
  c->id = 4;
  spline.poles.clear();
  Model m;
  m.next_id = 12;
  m.vertices = {{1,{0,0,0}}, {2,{1,0,0}}, {3,{0,1,0}}};
  m.curves = {*c, {5,CurveKind::Line,{1,0,0},{-1,1,0},{}},
                  {6,CurveKind::Line,{0,1,0},{0,-1,0},{}}};
  m.edges = {{7,4,{1,2},0,1}, {8,5,{2,3},0,1}, {9,6,{3,1},0,1}};
  m.surfaces = {{10,SurfaceKind::Plane,{}, {1,0,0}, {0,1,0}, 0}};
  m.faces = {{11,10,{{7,false},{8,false},{9,false}},{},1}};
  m.faces[0].outer[0].parameter_curve = std::make_shared<const Curve>(m.curves[0]);
  return m;
}

void check_extruded_duplicate()
{
  const Model model = fixture();
  Selection selection;
  selection.mode = 4;
  selection.faces = {11};
  const auto copied = duplicate_elements(model, selection);
  require(bool(copied), "Could not duplicate the mapped planar face");
  const auto profile = prepare_profile(copied->model, copied->selection);
  require(profile && !profile->attached, "The duplicate is not an independent planar profile");
  const auto source = ValidatedModel::create(std::make_shared<const Model>(copied->model));
  require(bool(source), "Could not validate the duplicate's source");
  auto prepared = PreparedExtrusion::create(*profile, *source);
  require(bool(prepared), "Mapped planar extrusion could not be prepared");
  for (const double distance : {.25, .5, -.25, -.625, .125}) {
    const auto final = prepared->execute(distance);
    const auto full = extrude(*profile, distance);
    require(final && final->validation && final->validation->matches(final->model) && full &&
                encode(*final->model, final->selection) == encode(full->model, full->selection),
            "Prepared extrusion differs from full validation");
    const auto preview = prepared->preview(distance, true);
    require(preview && validate_source_body(*preview->model, preview->selection.active),
            "Extruding the duplicate did not form a closed source body");
    const Face *cap = face(*preview->model, preview->selection.active);
    require(cap && cap->outer[0].parameter_curve == model.faces[0].outer[0].parameter_curve,
            "Extrusion lost the duplicate's cap trim chart");
    const Curve *curve_copy = curve(*preview->model, edge(*preview->model, cap->outer[0].edge)->curve);
    require(curve_copy->spline && curve_copy->spline->knots == model.curves[0].spline->knots &&
                curve_copy->spline->weights == model.curves[0].spline->weights &&
                length(evaluate(*curve_copy, .5) -
                       (evaluate(model.curves[0], .5) + profile->normal * distance)) < 1e-12,
            "Extrusion changed the duplicate's exact boundary shape");
    const auto rebuilt = tessellate(*preview->model);
    require(rebuilt && preview->samples->positions.size() == rebuilt->positions.size() &&
                preview->samples->polygons == rebuilt->polygons,
            "Mapped planar drag changed the display topology");
    for (size_t i = 0; i < rebuilt->positions.size(); ++i) {
      require(length(preview->samples->positions[i] - rebuilt->positions[i]) < 1e-12,
              "Mapped planar drag differs from a full surface display rebuild");
    }
  }
}

void check_preview_display(const Model &model)
{
  std::shared_ptr<const SplineDisplayCache> cache;
  BudgetDisplayCache budget, low_budget;
  const auto check_samples = [&](const Model &source, bool normals) {
    const auto checked = ValidatedModel::create(std::make_shared<const Model>(source));
    require(bool(checked), "Spline preview fixture is invalid");
    const auto expected = tessellate(*checked, 64, nullptr, normals);
    const auto actual = tessellate_preview(*checked, cache, nullptr, normals);
    require(expected && actual && expected->positions == actual->positions &&
                expected->vertex_source == actual->vertex_source &&
                expected->edges == actual->edges && expected->edge_source == actual->edge_source &&
                expected->polygons == actual->polygons &&
                expected->face_source == actual->face_source &&
                expected->face_patch == actual->face_patch &&
                expected->corner_normals == actual->corner_normals &&
                expected->corner_parameters == actual->corner_parameters &&
                actual->has_analytic_normals == normals,
            "Spline preview differs from full tessellation");
    const auto low = tessellate_detail(*checked, 25, normals);
    const auto low_cached = tessellate_budget_preview(
        *checked, 25, 0, true, normals, 0, low_budget);
    require(low && low_cached && low->positions == low_cached->positions &&
                low->polygons == low_cached->polygons && low->edges == low_cached->edges &&
                low->vertex_source == low_cached->vertex_source &&
                low->edge_source == low_cached->edge_source &&
                low->face_source == low_cached->face_source &&
                low->face_patch == low_cached->face_patch &&
                low->corner_normals == low_cached->corner_normals &&
                low->corner_parameters == low_cached->corner_parameters,
            "Minimum-detail cached patches changed connectivity or appearance");
    for (const bool adaptive : {false, true}) {
      for (const int target : {97, 103, 819, 97}) {
        const int reference = int(expected->polygons.size()) * 2;
        const auto fresh = tessellate_budget(*checked, target, adaptive, normals, reference);
        const auto cached = tessellate_budget_preview(
            *checked, 0, target, adaptive, normals, reference, budget);
        require(fresh && cached && fresh->positions == cached->positions &&
                    fresh->vertex_source == cached->vertex_source &&
                    fresh->edges == cached->edges && fresh->edge_source == cached->edge_source &&
                    fresh->polygons == cached->polygons && fresh->face_patch == cached->face_patch &&
                    fresh->face_source == cached->face_source &&
                    fresh->corner_normals == cached->corner_normals &&
                    fresh->corner_parameters == cached->corner_parameters &&
                    cached->has_analytic_normals == normals,
                "Reusing a budget pass changed the display or surface parameters");
      }
    }
  };
  check_samples(model, true);

  Model changed = model;
  require(append_curve(changed, *line({-2, -2, 0}, {-1, -2, 0}), 0, 1, 0, 0, false, nullptr),
          "Could not append a wire to the spline preview fixture");
  std::rotate(changed.vertices.begin(), changed.vertices.end() - 2, changed.vertices.end());
  check_samples(changed, true);
  changed.faces.front().orientation *= -1;
  check_samples(changed, true);
  check_samples(changed, false);
}

void check_stored_surface()
{
  const double w = std::sqrt(.5);
  RationalBSplineSurface patch{2, 1, {0,0,0,1,1,1}, {0,0,1,1}, 3, 2,
      {{1,0,0},{1,1,0},{0,1,0},{1,0,2},{1,1,2},{0,1,2}}, {1,w,1,1,w,1}};
  auto support = bspline_surface(patch);
  require(bool(support), "Rational surface snapshot failed");
  support->id = 13;
  Model m;
  m.next_id = 15;
  m.vertices = {{1,{1,0,0}}, {2,{0,1,0}}, {3,{0,1,2}}, {4,{1,0,2}}};
  m.curves.resize(4);
  for (size_t i = 0; i < m.curves.size(); ++i) {
    m.curves[i].id = 5 + i;
  }
  for (size_t i : {0, 2}) {
    const double z = double(i);
    Curve &c = m.curves[i];
    c.kind = CurveKind::RationalQuadratic;
    c.origin = {1,0,z};
    c.u = {1,1,z};
    c.v = {0,1,z};
    c.w = {1,w,1};
  }
  m.curves[1].origin = {0,1,0};
  m.curves[3].origin = {1,0,0};
  m.curves[1].u = m.curves[3].u = {0,0,2};
  m.edges = {{9,5,{1,2},0,1}, {10,6,{2,3},0,1}, {11,7,{4,3},0,1}, {12,8,{1,4},0,1}};
  m.surfaces.push_back(*support);
  Face f;
  f.id = 14;
  f.surface = 13;
  const std::array<Vec3,4> uv_origins = {Vec3{},Vec3{1,0,0},Vec3{0,1,0},Vec3{}};
  for (size_t i = 0; i < uv_origins.size(); ++i) {
    Curve uv;
    uv.origin = uv_origins[i];
    uv.u = i % 2 ? Vec3{0,1,0} : Vec3{1,0,0};
    f.outer.push_back({9+i,i >= 2,std::make_shared<const Curve>(uv)});
  }
  m.faces.push_back(std::move(f));
  patch.poles.clear();
  require(validate_source(m), "Trimmed rational surface source failed validation");
  check_preview_display(m);
  require(!validate(m), "Legacy editor silently accepted a spline surface");
  Selection selected;
  selected.mode = 4;
  selected.faces.push_back(14);
  selected.active = 14;
  const auto bytes = encode(m, selected);
  require(bytes.size() > 16 && bytes[8] == 11, "Spline surface source did not use version 11");
  const auto loaded = decode(bytes.data(), bytes.size());
  require(loaded && loaded->selection.active == 14 &&
              encode(loaded->model, loaded->selection) == bytes,
          "Trimmed rational surface or selection changed on reload");

  const auto wire = delete_elements(loaded->model, loaded->selection, DeleteMode::OnlyFaces);
  require(wire && wire->model.faces.empty() && wire->model.surfaces.empty() &&
              wire->model.edges.size() == 4 && wire->model.vertices.size() == 4 &&
              wire->model.curves.size() == 4 && validate_source(wire->model),
          "Only Faces must retain the curved boundary of a stored spline patch");
  const auto removed = delete_elements(loaded->model, loaded->selection, DeleteMode::Faces);
  require(removed && removed->model.faces.empty() && removed->model.surfaces.empty() &&
              removed->model.edges.empty() && removed->model.vertices.empty() &&
              removed->model.curves.empty() && validate_source(removed->model),
          "Faces must remove the unused boundary of a stored spline patch");

  Affine move;
  move.translation = {1024, -256, 80};
  const auto moved = transform_selected(loaded->model, loaded->selection, move);
  require(moved && recover_affine_source(moved->model),
          "Moving the complete spline source lost its authored frame");
  const auto moved_bytes = encode(moved->model, moved->selection);
  require(moved_bytes.size() > 16 && moved_bytes[8] == 12,
          "Spline frame did not use the stored frame layout");
  const auto moved_loaded = decode(moved_bytes.data(), moved_bytes.size());
  const auto frame = moved_loaded ? recover_affine_source(moved_loaded->model) : std::nullopt;
  require(frame && frame->transforms.size() == 1 &&
              frame->transforms[0].translation == move.translation &&
              encode(frame->model, selected) == bytes &&
              encode(moved_loaded->model, moved_loaded->selection) == moved_bytes,
          "Spline chart, authored frame, or selection changed on reload");
  for (size_t i = 0; i < support->spline->poles.size(); ++i) {
    require(moved_loaded->model.surfaces[0].spline->poles[i] ==
                support->spline->poles[i] + move.translation,
            "Stored spline pole did not follow the framed translation");
  }
  auto stale = moved_loaded->model;
  stale.vertices.front().position.x += .0001;
  require(!recover_affine_source(stale), "Changed spline geometry reused an old frame");

  Affine second_move;
  second_move.translation = {.125, .25, -.5};
  const auto moved_twice = transform_selected(moved_loaded->model, moved_loaded->selection,
                                              second_move);
  const auto ordered = moved_twice ? recover_affine_source(moved_twice->model) : std::nullopt;
  require(ordered && ordered->transforms.size() == 2 &&
              ordered->transforms.back().translation == second_move.translation,
          "A second spline translation lost the saved frame history");

  Affine reflected;
  reflected.columns = {Vec3{0, 1.25, 0}, Vec3{1, 0, 0}, Vec3{0, 0, .5}};
  reflected.translation = {1, 2, 3};
  const auto turned = transform_selected(moved_loaded->model, moved_loaded->selection, reflected);
  require(turned && turned->model.faces.front().orientation == -m.faces.front().orientation,
          "The complete reflected spline lost its face orientation");
  require(turned->model.faces.front().outer.front().parameter_curve ==
              moved_loaded->model.faces.front().outer.front().parameter_curve,
          "The world transform changed the spline's native trim chart");
  require(turned->model.faces.front().outer.front().parameter_tolerance >=
              1.25 * moved_loaded->model.faces.front().outer.front().parameter_tolerance,
          "Reflected scaling did not transport the world-space trim tolerance");
  const auto turned_bytes = encode(turned->model, turned->selection);
  const auto turned_loaded = decode(turned_bytes.data(), turned_bytes.size());
  const auto turned_frame = turned_loaded ? recover_affine_source(turned_loaded->model) :
                                            std::nullopt;
  require(turned_frame && turned_frame->transforms.size() == 2 &&
              turned_frame->transforms.back().columns == reflected.columns &&
              encode(turned_frame->model, selected) == bytes,
          "The complete spline transform lost its ordered frame on reload");
  const auto &posed_surface = *turned_loaded->model.surfaces.front().spline;
  require(posed_surface.weights == support->spline->weights &&
              posed_surface.u_knots == support->spline->u_knots &&
              posed_surface.v_knots == support->spline->v_knots,
          "A world transform changed spline weights or knots");
  for (size_t i = 0; i < posed_surface.poles.size(); ++i) {
    const Vec3 p = support->spline->poles[i] + move.translation;
    require(posed_surface.poles[i] == Vec3{p.y + 1, 1.25 * p.x + 2, .5 * p.z + 3},
            "A spline pole did not follow the world transform");
  }

  Model with_sketch = loaded->model;
  require(append_curve(with_sketch, *line({-2, -2, 0}, {-1, -2, 0}), 0, 1, 0, 0, false,
                       nullptr),
          "Could not create a separate source sketch");
  const Id fixed = with_sketch.vertices.back().id;
  const auto posed = apply_affine_source(with_sketch, std::array{move});
  require(bool(posed), "Could not move the complete face and sketch into a shared frame");
  const auto one_piece = transform_selected(*posed, selected, second_move);
  const auto preserved = one_piece ? recover_affine_source(one_piece->model) : std::nullopt;
  require(preserved && preserved->transforms.size() == 1 &&
              vertex(one_piece->model, fixed)->position == vertex(*posed, fixed)->position,
          "Moving only the spline face lost the shared frame or moved the separate sketch");
  for (size_t i = 0; i < support->spline->poles.size(); ++i) {
    require(preserved->model.surfaces[0].spline->poles[i] ==
                support->spline->poles[i] + second_move.translation,
            "The separate spline move did not reach every authored pole");
  }

  Affine stretch = move;
  stretch.columns[0].x = 3;
  const auto scaled = apply_affine_source(with_sketch, std::array{stretch});
  require(bool(scaled), "Could not stretch the shared spline frame");
  Selection select_sketch;
  select_sketch.mode = 2;
  select_sketch.edges.push_back(with_sketch.edges.back().id);
  Affine slide_sketch;
  slide_sketch.translation.x = .25;
  const auto slid = transform_selected(*scaled, select_sketch, slide_sketch);
  require(slid && recover_affine_source(slid->model) &&
              vertex(slid->model, fixed)->position ==
                  vertex(*scaled, fixed)->position + slide_sketch.translation &&
              slid->model.surfaces[0].spline->poles == scaled->surfaces[0].spline->poles,
          "A rounded local translation lost its verified world move or moved a fixed pole");

  const auto chart = parametric_surface(loaded->model, 13, {{.25,.25},{.75,.75}});
  require(bool(chart), "Stored spline support could not create a chart");
  const auto sample = chart->evaluate({.5,.75});
  require(sample && length(sample->position - Vec3{w,w,1.5}) < 1e-14 &&
              length(sample->v_derivative - Vec3{0,0,2}) < 1e-14 &&
              sample->u_derivative.x < 0 && sample->u_derivative.y > 0,
          "Stored rational geometry or derivatives are wrong");
  const auto bounds = chart->bounds(chart->domain);
  require(bool(bounds), "Stored chart could not be bounded");
  for (double u : {.25,.5,.75}) {
    for (double v : {.25,.5,.75}) {
      const auto p = chart->evaluate({u,v});
      require(p && p->position.x >= bounds->min.x && p->position.x <= bounds->max.x &&
                  p->position.y >= bounds->min.y && p->position.y <= bounds->max.y &&
                  p->position.z >= bounds->min.z && p->position.z <= bounds->max.z,
              "Stored chart sample escaped its bounds");
    }
  }
  require(!chart->evaluate({.1,.5}) &&
              !parametric_surface(loaded->model, 13, {{0,0},{1.1,1}}),
          "Stored spline chart evaluated outside its domain");

  FaceRegionOptions region_options;
  region_options.generate_witnesses = true;
  const auto &rim = loaded->model.faces[0].outer;
  const auto rebuilt = build_chart_regions(
      loaded->model, 13, {{0,0},{1,1}}, std::span(&rim,1), region_options);
  require(rebuilt && rebuilt->faces.size() == 1 && rebuilt->witnesses.size() == 1,
          "Could not reconstruct a reloaded rational surface face");
  const Vec3 witness = rebuilt->witnesses[0].position;
  require(std::abs(witness.x*witness.x + witness.y*witness.y - 1) < 1e-14 &&
              witness.x > 0 && witness.y > 0 && witness.z > 0 && witness.z < 2,
          "Reconstructed face witness is outside the rational quarter cylinder");

  Model mismatch = m;
  mismatch.curves[0].w.y = 1;
  require(!validate_source(mismatch) && encode(mismatch, {}).empty(),
          "A trim that leaves the surface between matching endpoints was accepted");
  Model missing_map = m;
  missing_map.faces[0].outer[0].parameter_curve.reset();
  require(!validate_source(missing_map), "A spline face without a UV trim was accepted");
  Model invalid_support = m;
  auto invalid = std::make_shared<RationalBSplineSurface>(*support->spline);
  invalid->weights[0] = 0;
  invalid_support.surfaces[0].spline = invalid;
  require(encode(invalid_support, {}).empty(), "A zero surface weight was accepted");

  auto old_version = bytes;
  old_version[8] = 10;
  checksum(old_version);
  require(!decode(old_version.data(), old_version.size()), "Version 10 accepted a spline surface");

  // A straight parameter curve crosses a V knot with different adjacent slopes.
  // Both spatial pieces must be verified on their respective surface spans.
  const RationalBSplineSurface broken{1,1,{0,0,1,1},{0,0,.5,1,1},2,3,
      {{0,0,0},{1,0,0},{0,.5,1},{1,.5,1},{0,1,1},{1,1,1}}, {1,1,1,1,1,1}};
  const auto two_spans = bspline_surface(broken);
  const RationalBSplineCurve broken_trim{1,{0,0,.5,1,1},{{0,0,0},{0,.5,1},{0,1,1}},{1,1,1}};
  const auto trim = bspline_curve(broken_trim);
  require(two_spans && trim &&
              check_parameter_curve(*trim, *m.faces[0].outer[3].parameter_curve, *two_spans,
              m.edges.back(), 1e-9).status == ParameterCurveStatus::Verified,
          "Trim verification did not span both sides of a surface knot");
}
} // namespace
int main()
{
  check_stored_surface();
  check_extruded_duplicate();
  std::string error;
  Model m = fixture();
  require(validate_source(m, &error), "General source failed validation");
  require(!validate(m, &error) && !error.empty(), "Legacy editing silently accepted spline input");
  const auto bytes = encode(m, {{1},{7},{11},4,11});
  require(!bytes.empty(), "Spline source could not be encoded");
  const auto loaded = decode(bytes.data(), bytes.size(), &error);
  require(bool(loaded), "Spline source could not be decoded");
  require(encode(loaded->model, loaded->selection) == bytes, "Spline source round trip changed data");
  require(loaded->model.curves[0].spline.get() != m.curves[0].spline.get(),
          "Decoded source aliases another snapshot");
  for (double t : {0.,.1,.3,.7,1.}) {
    require(evaluate(m.curves[0], t) == evaluate(loaded->model.curves[0], t),
            "Stored spline changed its geometry");
    require(tangent(m.curves[0], t) == tangent(loaded->model.curves[0], t),
            "Stored spline changed its derivative");
  }
  require(loaded->model.faces[0].outer[0].parameter_curve &&
          loaded->model.faces[0].outer[0].parameter_curve->spline->weights == m.curves[0].spline->weights,
          "Face parameter curve was lost");
  // Convert the fixed spline fixture's new UV payload to the earlier v8 layout.
  // Header + vertex records + curve records/payload + edges + one surface + face
  // header + outer count + first coedge's flags/tolerance = 1168 bytes.
  auto version8 = bytes;
  constexpr size_t parameter_offset = 1168;
  require(version8.size() > parameter_offset + 104 &&
          version8[parameter_offset] == uint8_t(CurveKind::BSpline),
          "Migration fixture's parameter payload offset changed");
  version8.erase(version8.begin() + parameter_offset, version8.begin() + parameter_offset + 104);
  version8[8] = 8;
  checksum(version8);
  const auto migrated = decode(version8.data(), version8.size(), &error);
  require(migrated && migrated->model.faces[0].outer[0].parameter_curve &&
          migrated->model.faces[0].outer[0].parameter_curve->kind == CurveKind::BSpline &&
          migrated->model.faces[0].outer[0].parameter_curve->spline->weights ==
              m.curves[0].spline->weights, "Version 8 spline-only UV payload did not migrate");

  for (CurveKind kind : {CurveKind::Line, CurveKind::Conic, CurveKind::Cubic,
                         CurveKind::RationalQuadratic, CurveKind::BSpline}) {
    Model native = fixture();
    native.faces[0].outer[0].parameter_curve.reset();
    Curve c;
    c.id = 4;
    c.kind = kind;
    if (kind == CurveKind::Line) c.u = {1,0,0};
    if (kind == CurveKind::Conic) {
      c.origin = {.5,0,0}; c.u = {-.5,0,0}; c.v = {0,-.3,0};
      native.edges[0].end = std::numbers::pi;
    }
    if (kind == CurveKind::Cubic) {
      c.u = {1,0,0}; c.v = {0,.3,0}; c.w = {0,-.3,0};
    }
    if (kind == CurveKind::RationalQuadratic) {
      c.u = {.5,.3,0}; c.v = {1,0,0}; c.w = {1,.7,1};
    }
    if (kind == CurveKind::BSpline) c = m.curves[0];
    native.curves[0] = c;
    auto &plane = native.surfaces[0];
    plane.origin = {3,-2,0}; plane.u = {2,.25,0}; plane.v = {.5,3,0};
    const auto before = encode(native, {});
    require(!before.empty(), "Native UV projection fixture is invalid");
    const auto parameter = planar_parameter_curve(native, 7, 10, 1e-9, &error);
    if (!parameter) std::cerr << error << '\n';
    require(parameter && parameter->kind == kind, "Projection replaced a native curve kind");
    require(encode(native, {}) == before, "UV projection modified its source");
    for (double fraction : {0., .13, .5, .87, 1.}) {
      const double t = native.edges[0].start +
                       (native.edges[0].end - native.edges[0].start) * fraction;
      const Vec3 uv_point = evaluate(*parameter, t);
      const Vec3 mapped = plane.origin + plane.u * uv_point.x + plane.v * uv_point.y;
      require(length(mapped - evaluate(c, t)) < 1e-9,
              "Sheared chart changed the original curve parameterization");
    }
    native.faces[0].outer[0].parameter_curve = std::make_shared<const Curve>(*parameter);
    require(validate_source(native, &error), "Native parameter correspondence was rejected");
    const auto saved = encode(native, {});
    const auto restored = decode(saved.data(), saved.size(), &error);
    require(restored && restored->model.faces[0].outer[0].parameter_curve->kind == kind &&
            encode(restored->model, restored->selection) == saved,
            "Native parameter curve did not round trip");
    if (kind == CurveKind::Conic) {
      auto wrong = std::make_shared<Curve>(*parameter);
      wrong->v.x += .1; // Endpoints still match at 0/pi; the intervening curve does not.
      native.faces[0].outer[0].parameter_curve = wrong;
      require(!validate_source(native), "Endpoint-only validation missed a wrong curved UV trim");
    }
  }
  {
    Model fitted = m;
    auto spatial = std::make_shared<RationalBSplineCurve>(*fitted.curves[0].spline);
    spatial->poles[1].z = 2e-12;
    fitted.curves[0].spline = spatial;
    Coedge &trim = fitted.faces[0].outer[0];
    require(validate_source(fitted, &error), "Verified fitted plane trim failed source validation");
    const auto saved = encode(fitted, {});
    const auto restored = decode(saved.data(), saved.size(), &error);
    require(restored && encode(restored->model, {}) == saved,
            "Verified fitted plane trim did not survive save and load");
    trim.parameter_tolerance = 1e-13;
    require(!validate_source(fitted), "Fitted plane trim exceeded the verified map allowance");
    trim.parameter_curve.reset();
    require(!validate_source(fitted), "Unmapped spatial spline was accepted off its plane");
  }
  Model invalid = m;
  auto uv = std::make_shared<RationalBSplineCurve>(*m.curves[0].spline);
  uv->poles[1].x += .1;
  auto invalid_uv = std::make_shared<Curve>(m.curves[0]);
  invalid_uv->spline = uv;
  invalid.faces[0].outer[0].parameter_curve = invalid_uv;
  require(!validate_source(invalid) && encode(invalid, {}).empty(),
          "Inconsistent face/edge parameter correspondence was stored");
  invalid = m;
  invalid.edges[0].end = 2;
  require(!validate_source(invalid), "Spline edge escaped its active domain");
  invalid = m;
  auto bad = std::make_shared<RationalBSplineCurve>(*m.curves[0].spline);
  bad->weights[1] = -1;
  invalid.curves[0].spline = bad;
  require(!validate_source(invalid), "Negative spline weight accepted");
  invalid = m;
  invalid.curves[0].spline.reset();
  require(!validate_source(invalid), "Missing spline payload accepted");
  invalid = m;
  invalid.faces[0].outer[0].parameter_tolerance = std::numeric_limits<double>::quiet_NaN();
  require(!validate_source(invalid), "Nonfinite face tolerance accepted");
  auto corrupt = bytes;
  corrupt[80] ^= 1;
  require(!decode(corrupt.data(), corrupt.size()), "Corrupt source bypassed checksum");
  require(!decode(bytes.data(), bytes.size() - 5), "Truncated spline source accepted");
  auto excessive_degree = bytes;
  // Header, three vertex records, curve count, then the first fixed curve record.
  constexpr size_t degree_offset = 24 + 8 + 3 * 32 + 8 + 16 + 4 * 24;
  for (int i = 0; i < 8; ++i) excessive_degree[degree_offset + i] = i == 0 ? 33 : 0;
  checksum(excessive_degree);
  require(!decode(excessive_degree.data(), excessive_degree.size()),
          "Stored spline degree bypassed the computation budget");
  Model legacy = m;
  legacy.curves[0] = {4,CurveKind::Line,{}, {1,0,0}, {}};
  legacy.faces[0].outer[0].parameter_curve.reset();
  const auto legacy_bytes = encode(legacy, {});
  require(!legacy_bytes.empty() && legacy_bytes[8] == 6,
          "Ordinary geometry unnecessarily changed its storage schema");
  const auto legacy_loaded = decode(legacy_bytes.data(), legacy_bytes.size());
  require(legacy_loaded && validate(legacy_loaded->model) &&
          encode(legacy_loaded->model, legacy_loaded->selection) == legacy_bytes,
          "Version 6 planar face source did not round trip");
  // Empty models have no variable entity records: this is also a genuine old v6 layout.
  auto old = encode(Model{}, {});
  old[8] = 6;
  checksum(old);
  require(bool(decode(old.data(), old.size())), "Version 6 source migration failed");
  require(encode(m, {{1},{7},{11},4,11}) == bytes, "Rejected cases modified original geometry");
  std::cout << "Native spline curve and face parameter storage tests passed\n";
}
