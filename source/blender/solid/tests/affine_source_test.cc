/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_boolean.hh"
#include "SOL_classify.hh"
#include "affine_source_internal.hh"
#include "extrusion.hh"
#include <bit>
#include <map>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <numbers>
#include <set>

using namespace blender::solid;

static void require(const bool condition, const std::string &message)
{
  if (!condition) {
    std::cerr << message << '\n';
    std::exit(1);
  }
}

static Model box(const Vec3 offset = {})
{
  Model model;
  Selection selected;
  Id first = 0, previous = 0;
  const Vec3 points[] = {{-1, -1, 0}, {1, -1, 0}, {1, 1, 0}, {-1, 1, 0}};
  std::string error;
  for (int i = 0; i < 4; ++i) {
    const Vec3 a = points[i] + offset, b = points[(i + 1) % 4] + offset;
    const auto edge_curve = line(a, b, &error);
    require(bool(edge_curve), error);
    require(append_curve(
                model, *edge_curve, 0, 1, previous, i == 3 ? first : 0, false, &selected, &error),
            error);
    if (!first)
      first = model.edges.back().vertices[0];
    previous = model.edges.back().vertices[1];
  }
  const auto profile = prepare_profile(model, selected, &error);
  require(bool(profile), error);
  const auto body = extrude(*profile, 2, &error);
  require(bool(body), error);
  return body->model;
}

static Model cylinder(const Vec3 center = {})
{
  Model model;
  Selection selected;
  std::string error;
  Curve circle_curve{0, CurveKind::Conic, center, {1, 0, 0}, {0, 1, 0}};
  require(
      append_curve(model, circle_curve, 0, 2 * std::numbers::pi, 0, 0, true, &selected, &error),
      error);
  const auto profile = prepare_profile(model, selected, &error);
  require(bool(profile), error);
  const auto body = extrude(*profile, 2, &error);
  require(bool(body), error);
  return body->model;
}

/* Append a complete native body and return its remapped face IDs. */
static std::vector<Id> append(Model &to, Model from)
{
  const Id offset = to.next_id;
  for (Vertex &v : from.vertices)
    v.id += offset;
  for (Curve &c : from.curves)
    c.id += offset;
  for (Edge &e : from.edges) {
    e.id += offset;
    e.curve += offset;
    for (Id &v : e.vertices)
      v += offset;
  }
  for (Surface &s : from.surfaces) {
    s.id += offset;
    if (s.curve)
      s.curve += offset;
    if (s.other_curve)
      s.other_curve += offset;
  }
  std::vector<Id> faces;
  for (Face &f : from.faces) {
    f.id += offset;
    f.surface += offset;
    if (f.group)
      f.group += offset;
    for (Coedge &e : f.outer)
      e.edge += offset;
    for (auto &hole : f.holes)
      for (Coedge &e : hole)
        e.edge += offset;
    faces.push_back(f.id);
  }
  to.vertices.insert(to.vertices.end(), from.vertices.begin(), from.vertices.end());
  to.curves.insert(to.curves.end(), from.curves.begin(), from.curves.end());
  to.edges.insert(to.edges.end(), from.edges.begin(), from.edges.end());
  to.surfaces.insert(to.surfaces.end(), from.surfaces.begin(), from.surfaces.end());
  to.faces.insert(to.faces.end(), from.faces.begin(), from.faces.end());
  to.next_id = from.next_id + offset;
  return faces;
}

static Vec3 move_point(Vec3 p,const Affine &matrix)
{
  return matrix.columns[0]*p.x+matrix.columns[1]*p.y+matrix.columns[2]*p.z+matrix.translation;
}
static void check_result(const Model &model,Vec3 point,bool inside)
{
  std::string error; const auto state = classify_body_point(model,point,{},&error);
  require(state && *state == (inside ? PointClassification::Inside : PointClassification::Outside),
          "Common-frame result has wrong material membership: "+error);
}
static void checksum(std::vector<uint8_t> &bytes)
{
  uint64_t value = 14695981039346656037ull;
  for (size_t i = 0; i+8 < bytes.size(); ++i) value = (value^bytes[i])*1099511628211ull;
  for (int i = 0; i < 8; ++i) bytes[bytes.size()-8+i] = uint8_t(value >> (8*i));
}
static void check_duplicate_move(bool curved,std::span<const Affine> matrices)
{
  Model source = curved ? cylinder() : box();
  Selection selected; selected.mode = 4;
  for (const auto &f : source.faces) selected.faces.push_back(f.id);
  selected.active = selected.faces.back();
  std::string error;
  const auto posed = apply_affine_source(source,matrices,&error);
  require(posed && recover_affine_source(*posed),"Duplicate fixture frame failed: "+error);
  const auto original = encode(*posed,selected);
  const auto copied = duplicate_elements(*posed,selected,&error);
  require(copied && recover_affine_source(copied->model) && copied->selection.active != selected.active,
          "Duplication lost its common source or copied selection: "+error);
  const auto copied_before = encode(copied->model,copied->selection);
  Vec3 world_delta{.5,0,0};
  for (const auto &m : matrices)
    world_delta = m.columns[0]*world_delta.x+m.columns[1]*world_delta.y+m.columns[2]*world_delta.z;
  Affine move; move.translation = world_delta;
  const auto moved = transform_selected(copied->model,copied->selection,move,&error);
  require(moved && recover_affine_source(moved->model),"Complete component move lost its exact pullback: "+error);
  for (const auto &v : posed->vertices)
    require(vertex(moved->model,v.id)->position == v.position,"Moving a copy changed an untouched vertex");
  for (Id id : copied->selection.vertices) {
    const Vec3 expected = vertex(copied->model,id)->position+world_delta;
    require(length(vertex(moved->model,id)->position-expected) < 1e-12,"Copied body did not follow its requested move");
  }
  const auto bytes = encode(moved->model,moved->selection);
  const auto reloaded = decode(bytes.data(),bytes.size(),&error);
  require(reloaded && recover_affine_source(reloaded->model) &&
          reloaded->selection.active == copied->selection.active,"Moved copy lost frame or active selection on reload: "+error);
  for (bool swap : {false,true}) for (auto op :
       {BooleanOperation::Union,BooleanOperation::Intersect,BooleanOperation::Subtract}) {
    const auto result = boolean_bodies_result(reloaded->model,
        swap ? copied->selection.faces : selected.faces,swap ? selected.faces : copied->selection.faces,op);
    require(result.succeeded() && result.model && result.diagnostics.source_frame_steps == matrices.size(),
            "A copied/moved solid failed its native Boolean: "+result.message);
    for (double x : {-.71,.23,.77,1.17,1.91}) for (double y : {-.53,.19,.79,1.61}) {
      const bool a = curved ? x*x+y*y < 1 : std::abs(x) < 1 && std::abs(y) < 1;
      const bool b = curved ? (x-.5)*(x-.5)+y*y < 1 : std::abs(x-.5) < 1 && std::abs(y) < 1;
      Vec3 point{x,y,1}; for (const auto &m : matrices) point = move_point(point,m);
      check_result(*result.model,point,op == BooleanOperation::Union ? a || b :
          op == BooleanOperation::Intersect ? a && b : swap ? b && !a : a && !b);
    }
    const auto display = tessellate(*result.model,64,&error); require(bool(display),error);
    std::map<std::pair<int,int>,int> counts;
    for (const auto &polygon : display->polygons) for (size_t i = 0; i < polygon.size(); ++i)
      ++counts[std::minmax(polygon[i],polygon[(i+1)%polygon.size()])];
    for (const auto &[id,count] : counts) require(count == 2,"Copied/moved Boolean display is open");
    const auto stored = encode(*result.model,{});
    require(bool(decode(stored.data(),stored.size(),&error)),"Copied/moved Boolean could not reload: "+error);
  }
  require(encode(*posed,selected) == original && encode(copied->model,copied->selection) == copied_before,
          "Duplication or translation changed its original source");
}
static Model two_wires(double origin)
{
  Model result; std::string error;
  for (double x : {origin,origin+8})
    require(append_curve(result,{0,CurveKind::Line,{x,0,0},{4,0,0}},0,1,0,0,false,nullptr,&error),error);
  return result;
}
static void check_translation_guards()
{
  std::string error;
  Model huge = two_wires(1e16);
  Affine unshift; unshift.translation = {-1e16,0,0};
  Affine offset; offset.translation = {1,0,0};
  const auto posed = apply_affine_source(huge,std::array{unshift,offset},&error);
  require(bool(posed),error);
  Selection first; first.mode = 2; first.edges = {posed->edges.front().id};
  Affine tiny; tiny.translation = {std::ldexp(1.,-52),0,0};
  const auto before = encode(*posed,{});
  const auto moved = transform_selected(*posed,first,tiny,&error);
  require(moved && !moved->model.affine_source &&
          moved->model.vertices[0].position.x == 1+tiny.translation.x &&
          moved->model.vertices[2].position == posed->vertices[2].position && encode(*posed,{}) == before,
          "Authored-coordinate rounding swallowed a small representable current-space move: "+error);
  Affine rotate; rotate.columns = {Vec3{1,0,0},Vec3{0,.6,.8},Vec3{0,-.8,.6}};
  const auto oriented = apply_affine_source(two_wires(0),std::array{rotate},&error);
  require(bool(oriented),error); first.edges = {oriented->edges.front().id};
  Affine unproved; unproved.translation = {0,1,0};
  const auto ordinary = transform_selected(*oriented,first,unproved,&error);
  require(ordinary && !ordinary->model.affine_source && ordinary->model.vertices[0].position == Vec3{0,1,0},
          "An unrepresentable inverse was promoted to an exact translation proof: "+error);
  Selection endpoint; endpoint.vertices = {oriented->vertices[0].id};
  Affine stretch; stretch.translation = {.125,0,0};
  const auto deformed = transform_selected(*oriented,endpoint,stretch,&error);
  require(deformed && !deformed->model.affine_source && deformed->model.vertices[1].position == oriented->vertices[1].position,
          "A partial edge deformation kept a component translation reference: "+error);
  Model shared; const auto a = append(shared,box()),b = append(shared,box({3,0,0}));
  auto cap = [&](const auto &ids) {
    for (Id id : ids) {
      const Face &f = *face(shared,id); bool top = true;
      for (const auto &use : f.outer) for (Id v : edge(shared,use.edge)->vertices)
        top &= vertex(shared,v)->position.z == 2;
      if (top) return id;
    }
    return Id(0);
  };
  const Id top_a = cap(a),top_b = cap(b);
  require(top_a && top_b,"Shared-support fixture lacks its top caps");
  const Id support = face(shared,top_a)->surface;
  for (auto &f : shared.faces) if (f.id == top_b) f.surface = support;
  const auto shared_pose = apply_affine_source(shared,std::array{rotate},&error);
  require(bool(shared_pose),"Shared-support fixture failed: "+error);
  Selection chosen; chosen.mode = 4; chosen.faces = a;
  const auto separated = transform_selected(*shared_pose,chosen,stretch,&error);
  require(separated && !separated->model.affine_source,"Shared supports were moved under an independent-component proof: "+error);
}
static void check_element_extrusion(std::span<const Affine> matrices)
{
  for (int kind = 0; kind < 3; ++kind) {
    Model source; Selection selection; std::string error;
    Curve c = kind == 2 ? Curve{0,CurveKind::Conic,{}, {0,1,0},{0,0,1}} :
                          Curve{0,CurveKind::Line,{}, {0,2,0}};
    require(append_curve(source,c,0,kind == 2 ? 2*std::numbers::pi : 1,
                         0,0,kind == 2,&selection,&error),error);
    selection.mode = kind == 0 ? 1 : 2;
    if (kind == 0) { selection.edges.clear(); selection.vertices.resize(1); }
    const auto posed = apply_affine_source(source,matrices,&error);
    require(bool(posed),error);
    Vec3 delta{.5,0,0};
    for (const auto &matrix : matrices)
      delta = matrix.columns[0]*delta.x+matrix.columns[1]*delta.y+matrix.columns[2]*delta.z;
    const auto original = encode(*posed,selection);
    const auto result = extrude_elements(*posed,selection,delta,&error);
    require(result && recover_affine_source(result->model),
            "Sweeping a posed native vertex/edge lost its verified source: "+error);
    require(result->model.vertices.size() == source.vertices.size()+selection.vertices.size(),
            "Posed sweep changed its vertex allocation");
    for (size_t i = 0; i < selection.vertices.size(); ++i) {
      const Vec3 a = vertex(*posed,selection.vertices[i])->position,
                 b = result->model.vertices[source.vertices.size()+i].position;
      require(length(b-(a+delta)) < 1e-13,"Posed sweep did not follow the requested displacement");
    }
    if (kind != 0) {
      const auto display = tessellate(result->model,64,&error);
      require(display && !display->polygons.empty(),"Posed native sheet lost its display: "+error);
      // Inspect the new support independently at interior native parameters.
      const Surface &sheet = result->model.surfaces.back();
      for (double t : {.13,.41,.79}) for (double v : {.23,.67}) {
        Vec3 expected = evaluate(c,kind == 2 ? t*2*std::numbers::pi : t)+Vec3{.5*v,0,0};
        for (const auto &matrix : matrices) expected = move_point(expected,matrix);
        const Vec3 actual = sheet.kind == SurfaceKind::Plane ?
            sheet.origin+sheet.u*t+sheet.v*v :
            evaluate(*curve(result->model,sheet.curve),sheet.start+(sheet.end-sheet.start)*t)+sheet.u*v;
        require(length(actual-expected) < 1e-12,"Posed native sheet has the wrong interior geometry");
      }
    }
    const auto bytes = encode(result->model,result->selection);
    const auto restored = decode(bytes.data(),bytes.size(),&error);
    require(restored && recover_affine_source(restored->model) &&
            restored->selection.active == result->selection.active,
            "Swept source lost its frame or active selection during save/reload: "+error);
    const auto again = extrude_elements(restored->model,restored->selection,delta,&error);
    require(again && recover_affine_source(again->model),"Repeated native sweep lost its frame: "+error);
    require(encode(*posed,selection) == original,"Native sweep mutated its source");
  }
  std::string error;
  Affine unshift; unshift.translation = {-1e16,0,0};
  Affine one; one.translation = {1,0,0};
  const auto huge = apply_affine_source(two_wires(1e16),std::array{unshift,one},&error);
  require(bool(huge),error);
  Selection endpoint; endpoint.vertices = {huge->vertices[0].id};
  const Vec3 tiny{std::ldexp(1.,-52),0,0};
  const auto ordinary = extrude_elements(*huge,endpoint,tiny,&error);
  require(ordinary && !ordinary->model.affine_source && ordinary->model.vertices.back().position.x == 1+tiny.x,
          "A tiny extrusion was swallowed by authored-coordinate rounding: "+error);
  Affine rotation; rotation.columns = {Vec3{1,0,0},Vec3{0,.6,.8},Vec3{0,-.8,.6}};
  const auto posed = apply_affine_source(two_wires(0),std::array{rotation},&error);
  require(bool(posed),error); endpoint.vertices = {posed->vertices[0].id};
  const auto unproved = extrude_elements(*posed,endpoint,{0,1,0},&error);
  require(unproved && !unproved->model.affine_source && unproved->model.vertices.back().position == Vec3{0,1,0},
          "An unproved extrusion inverse retained its source frame: "+error);
}
static void check_face_extrusion()
{
  // Newly created unused Extrusion origins can be represented in the original
  // frame without changing any geometric field or the ordinary published edit.
  {
    std::string error;
    const Model source = cylinder();
    Selection cap; cap.mode = 4;
    for (const auto &f : source.faces) {
      bool top = true;
      for (const auto &use : f.outer) for (Id id : edge(source,use.edge)->vertices)
        top &= vertex(source,id)->position.z == 2;
      if (top) cap.faces.push_back(f.id);
    }
    Affine translation; translation.translation = {.25,0,.5};
    const auto posed = apply_affine_source(source,std::array{translation},&error);
    require(bool(posed),error);
    const auto before = encode(*posed,cap);
    const auto ordinary = extrude_elements(*posed,cap,{0,0,.5},&error);
    require(ordinary && recover_affine_source(ordinary->model) && validate_body(ordinary->model,ordinary->selection.active,&error),
            "A translated face sweep lost its verified reference or broke ordinary editing: "+error);
    require(encode(*posed,cap) == before,"Translated face preservation mutated its original source");
    Model baked = *posed; baked.affine_source.reset();
    const auto raw = extrude_elements(baked,cap,{0,0,.5},&error);
    Model published = ordinary->model; published.affine_source.reset();
    require(raw && encode(raw->model,raw->selection) == encode(published,ordinary->selection),
            "Retaining translated extrusion history changed ordinary geometry or selection: "+error);

    const auto bytes = encode(ordinary->model,ordinary->selection);
    const auto stored = decode(bytes.data(),bytes.size(),&error);
    require(stored && recover_affine_source(stored->model),"Translated face preservation lost its saved frame: "+error);
    check_result(ordinary->model,{.25,0,2.75},true);
    // Changing an actual geometric coefficient must never be disguised by
    // repairing an unused field in the authored snapshot.
    auto changed = *ordinary;
    changed.model.affine_source.reset();
    changed.model.curves.back().origin.x = std::nextafter(changed.model.curves.back().origin.x,INFINITY);
    const auto changed_bytes = encode(changed.model,changed.selection);
    detail::remember_affine_face_extrusion(*posed,normalize_selection(*posed,cap),{0,0,.5},changed);
    require(!changed.model.affine_source && encode(changed.model,changed.selection) == changed_bytes,
            "Unused-field repair concealed a changed geometric coefficient");
    Affine unrepresentable; unrepresentable.columns[0] = {3,0,0};
    unrepresentable.translation = {.25,0,0};
    const auto scaled = apply_affine_source(source,std::array{unrepresentable},&error);
    require(bool(scaled),error);
    const auto declined = extrude_elements(*scaled,cap,{0,0,.5},&error);
    require(declined && !declined->model.affine_source && validate_body(declined->model,declined->selection.active,&error),
            "A numerical point inverse was promoted to an exact proof: "+error);
    const auto declined_bytes = encode(declined->model,declined->selection);
    const auto flat = decode(declined_bytes.data(),declined_bytes.size(),&error);
    require(flat && !flat->model.affine_source,"An unproved unused-field pullback survived storage: "+error);

  }

  Affine frame;
  frame.columns = {Vec3{0,-1,0},Vec3{-1,0,.5},Vec3{0,0,2}};
  for (bool curved : {false,true}) {
    const Model source = curved ? cylinder() : box();
    std::string error;
    Selection cap; cap.mode = 4;
    for (const auto &f : source.faces) {
      bool top = true;
      for (const auto &use : f.outer) for (Id id : edge(source,use.edge)->vertices)
        top &= vertex(source,id)->position.z == 2;
      if (top) cap.faces.push_back(f.id);
    }
    require(cap.faces.size() == 1,"Face-sweep fixture lacks a unique cap");
    cap.active = cap.faces.front();
    Affine translation; translation.translation = {.25,-.5,.75};
    const auto frames = std::array{frame,translation};
    const auto posed = apply_affine_source(source,frames,&error);
    require(bool(posed),error);
    const auto original = encode(*posed,cap);
    const Vec3 delta{0,0,.5};
    auto preview_tool = PreparedFaceRegionExtrusion::create(std::make_shared<const Model>(*posed),cap,&error);
    require(bool(preview_tool),error);
    for (Vec3 offset : {delta,Vec3{0,0,1}}) {
      const auto preview = preview_tool->preview(offset,true,&error);
      const auto final = extrude_elements(*posed,cap,offset,&error);
      require(preview && final && recover_affine_source(final->model),
              "Face preview confirmation could not retain its reference: "+error);
      Model flat_final = final->model; flat_final.affine_source.reset();
      Model flat_preview = *preview->model; flat_preview.affine_source.reset();
      require(encode(flat_final,final->selection) == encode(flat_preview,preview->selection),
              "Retaining a face-extrusion reference changed confirmed preview geometry or selection");
    }

    const auto swept = extrude_elements(*posed,cap,delta,&error);
    require(swept && recover_affine_source(swept->model),
            "A reproducible face sweep lost its authored frame: "+error);
    require(validate_body(swept->model,swept->selection.active,&error),error);
    for (double x : {-.71,.23,1.29}) for (double y : {-.53,.19,1.41})
      for (double z : {.31,2.13,2.39}) {
        const bool cross_section = curved ? x*x+y*y < 1 : std::abs(x)<1 && std::abs(y)<1;
        check_result(swept->model,move_point(move_point({x,y,z},frame),translation),cross_section && z < 2.25);
      }
    const auto display = tessellate(swept->model,64,&error);
    require(bool(display),error);
    std::map<std::pair<int,int>,int> uses;
    for (const auto &polygon : display->polygons) for (size_t i=0;i<polygon.size();++i)
      ++uses[std::minmax(polygon[i],polygon[(i+1)%polygon.size()])];
    for (const auto &[id,count] : uses) require(count == 2,"Face sweep opened the native boundary");
    const auto bytes = encode(swept->model,swept->selection);
    const auto stored = decode(bytes.data(),bytes.size(),&error);
    require(stored && recover_affine_source(stored->model) &&
            stored->selection.active == swept->selection.active,"Face sweep lost its saved frame/selection: "+error);
    const auto repeated = extrude_elements(stored->model,stored->selection,delta,&error);
    require(repeated && recover_affine_source(repeated->model),"Repeated face sweep lost its frame: "+error);
    check_result(repeated->model,move_point(move_point({.1,.1,2.39},frame),translation),true);
    Selection body; body.mode = 4;
    for (const auto &f : swept->model.faces) body.faces.push_back(f.id);
    const auto duplicated = duplicate_elements(swept->model,body,&error);
    require(bool(duplicated),error);
    Affine shift; shift.translation = {0,-.5,0};
    const auto moved = transform_selected(duplicated->model,duplicated->selection,shift,&error);
    require(moved && recover_affine_source(moved->model),"Swept body lost its frame through copy/move: "+error);
    const auto united = boolean_bodies_result(moved->model,body.faces,moved->selection.faces,BooleanOperation::Union);
    require(united.succeeded() && united.model && united.diagnostics.source_frame_steps == frames.size(),
            "Boolean after a preserved face extrusion failed: "+united.message);
    for (Vec3 p : {Vec3{-.7,.1,2.13},Vec3{1.2,.1,2.13},Vec3{2,.1,2.13}}) {
      const bool a = curved ? p.x*p.x+p.y*p.y < 1 : std::abs(p.x)<1 && std::abs(p.y)<1;
      const bool b = curved ? (p.x-.5)*(p.x-.5)+p.y*p.y < 1 : std::abs(p.x-.5)<1 && std::abs(p.y)<1;
      check_result(*united.model,move_point(move_point(p,frame),translation),a || b);
    }
    require(encode(*posed,cap) == original,"Face extrusion mutated its source");
  }
}
static void check_appended_geometry()
{
  Affine matrix; matrix.columns = {Vec3{0,-1,0},Vec3{-1,0,.5},Vec3{0,0,2}};
  Affine translation; translation.translation = {.25,-.5,.75};
  const auto frames = std::array{matrix,translation};
  std::string error;
  for (CurveKind kind : {CurveKind::Line,CurveKind::Conic,CurveKind::Cubic,CurveKind::RationalQuadratic}) {
    const Model source = box();
    const auto posed = apply_affine_source(source,frames,&error); require(bool(posed),error);
    const auto original = encode(*posed,{});
    Model authored = source; Selection selected; selected.mode = 2;
    Curve c{0,kind,{4,0,0},{0,1,0},{0,0,1},{0,.5,.5}};
    if (kind == CurveKind::RationalQuadratic) { c.u = {4,1,1}; c.v = {4,2,0}; c.w = {1,.5,1}; }
    require(append_curve(authored,c,0,1,0,0,false,&selected,&error),error);
    auto projected = apply_affine_source(authored,frames,&error); require(bool(projected),error);
    projected->affine_source.reset();
    const auto ordinary = encode(*projected,selected);
    require(preserve_append_source(*posed,*projected) && recover_affine_source(*projected),
            "Appending native analytic data lost the common source frame");
    Model flat = *projected; flat.affine_source.reset();
    require(encode(flat,selected) == ordinary && encode(*posed,{}) == original,
            "Append preservation changed current geometry, selection or original data");
    for (double t : {.125,.375,.625,.875}) {
      Vec3 expected = evaluate(c,t); for (const auto &m : frames) expected = move_point(expected,m);
      require(length(evaluate(projected->curves.back(),t)-expected) < 1e-12,
              "An appended curve has incorrect interior geometry");
    }
    // The single-interval kernel API must preserve caller selection accumulation.
    Model direct = *posed; Selection accumulated; accumulated.vertices = {source.vertices[0].id};
    accumulated.mode = 2;
    require(append_curve(direct,projected->curves.back(),0,1,0,0,false,&accumulated,&error) &&
            recover_affine_source(direct) && accumulated.vertices.front() == source.vertices[0].id,
            "Kernel curve insertion lost its source or existing selection: "+error);
    const auto saved = encode(direct,accumulated);
    const auto stored = decode(saved.data(),saved.size(),&error);
    require(stored && recover_affine_source(stored->model) &&
            stored->selection.active == accumulated.active,"Inserted curve lost its frame/selection on reload: "+error);
    const auto swept = extrude_elements(stored->model,selected,{0,-.5,0},&error);
    require(swept && recover_affine_source(swept->model),"An inserted curve could not be swept with its frame: "+error);
    const auto samples = tessellate(swept->model,64,&error);
    require(samples && !samples->polygons.empty(),"Inserted curve sweep lost its native display: "+error);
    auto changed = flat;
    changed.vertices[0].position.x = std::nextafter(changed.vertices[0].position.x,INFINITY);
    const auto changed_bytes = encode(changed,{});
    require(!preserve_append_source(*posed,changed) && !changed.affine_source &&
            encode(changed,{}) == changed_bytes,"Append preservation concealed an edit to existing geometry");
  }
  {
    const auto posed = apply_affine_source(box(),frames,&error); require(bool(posed),error);
    Model current = *posed; Selection selection; selection.mode = 2;
    const Id anchor = current.vertices[0].id;
    const Vec3 p = current.vertices[0].position;
    const auto segment = line(p,p+Vec3{0,0,1},&error); require(bool(segment),error);
    require(append_curve(current,*segment,0,1,anchor,0,false,&selection,&error) &&
            recover_affine_source(current) && current.edges.back().vertices[0] == anchor &&
            current.vertices.size() == posed->vertices.size()+1,
            "Snapped insertion lost its existing endpoint identity or frame: "+error);
    const auto before = encode(current,selection);
    require(!append_curve(current,*segment,0,1,current.next_id+10,0,false,&selection,&error) &&
            encode(current,selection) == before,"Failed curve insertion changed geometry or selection");
    auto stale = *posed;
    stale.curves[0].origin.x = std::nextafter(stale.curves[0].origin.x,INFINITY);
    require(append_curve(stale,*segment,0,1,0,0,false,nullptr,&error) && !stale.affine_source,
            "Insertion reused a stale source reference");
  }
  // An exact represented inverse need not exist; ordinary insertion stays available.
  Affine scaled; scaled.columns[0] = {3,0,0};
  auto posed = apply_affine_source(box(),std::array{scaled},&error); require(bool(posed),error);
  Selection inserted; inserted.mode = 2;
  require(append_curve(*posed,{0,CurveKind::Line,{1,4,0},{0,1,0}},0,1,0,0,false,&inserted,&error),error);
  require(!posed->affine_source && posed->curves.back().origin == Vec3{1,4,0},
          "An unproved append inverse retained history or changed ordinary coordinates");
  for (bool curved : {false,true}) {
    Model source;
    const auto a = append(source,curved ? cylinder() : box()),
               b = append(source,curved ? cylinder({.5,0,0}) : box({.5,0,0}));
    auto current = apply_affine_source(source,frames,&error); require(bool(current),error);
    require(append_curve(*current,{0,CurveKind::Line,{4,4,0},{0,0,2}},0,1,0,0,false,nullptr,&error),error);
    require(bool(recover_affine_source(*current)),"Insertion before a Boolean lost its frame");
    const auto before = encode(*current,{});
    const auto result = boolean_bodies_result(*current,a,b,BooleanOperation::Union);
    require(result.succeeded() && result.model && result.diagnostics.source_frame_steps == frames.size(),
            "Native Boolean after curve insertion failed: "+result.message);
    for (double x : {-.7,.25,1.25,2.}) {
      Vec3 point{x,.1,1}; for (const auto &m : frames) point = move_point(point,m);
      const bool first = curved ? x*x+.01<1 : std::abs(x)<1;
      const bool second = curved ? (x-.5)*(x-.5)+.01<1 : std::abs(x-.5)<1;
      check_result(*result.model,point,first || second);
    }
    require(encode(*current,{}) == before,"Boolean after insertion mutated its source");
  }
}
static void check_filled_sketch_boolean()
{
  std::string error;
  Affine scale;
  scale.columns = {Vec3{-1,0,0},Vec3{0,1,0},Vec3{0,0,2}};
  Affine translation;
  translation.translation = {.25,-.5,.75};
  const std::array frames{scale,translation};
  Model source = box();
  const auto posed = apply_affine_source(source, frames, &error);
  require(bool(posed), error);
  std::vector<Id> existing;
  for (const Face &f : posed->faces) {
    existing.push_back(f.id);
  }

  Model drawn = *posed;
  Selection loop;
  loop.mode = 2;
  Id first = 0, previous = 0;
  const std::array points = {Vec3{-.25,-1.5,.75},Vec3{1.75,-1.5,.75},
                             Vec3{1.75,.5,.75},Vec3{-.25,.5,.75}};
  for (size_t i = 0; i < points.size(); ++i) {
    const auto segment = line(points[i], points[(i+1)%points.size()], &error);
    require(segment && append_curve(drawn, *segment, 0, 1, previous,
                                    i+1 == points.size() ? first : 0, false, &loop, &error), error);
    if (i == 0) {
      first = drawn.edges.back().vertices[0];
    }
    previous = drawn.edges.back().vertices[1];
  }
  require(bool(recover_affine_source(drawn)), "Drawing lost the transformed solid's history");
  const auto before = encode(drawn, loop);
  const auto profile = prepare_profile(drawn, loop, &error, true);
  require(profile && recover_affine_source(profile->model), "Fill lost the verified frame: "+error);
  Selection cap;
  cap.mode = 4;
  cap.active = profile->face;
  cap.faces.push_back(profile->face);
  const auto filled_bytes = encode(profile->model, cap);
  const auto filled = decode(filled_bytes.data(), filled_bytes.size(), &error);
  require(bool(filled), error);

  // Check both direct sketch extrusion and extrusion of a filled, reopened face.
  const auto direct = prepare_profile(drawn, loop, &error);
  const auto reopened = prepare_profile(filled->model, filled->selection, &error);
  require(direct && reopened, error);
  for (const Profile *candidate : {&*direct,&*reopened}) {
    for (const double distance : {-4.0,4.0}) {
      const auto swept = extrude(*candidate, distance, &error);
      require(swept && recover_affine_source(swept->model),
              "Closed-sketch extrusion lost the verified frame: "+error);
      Profile flat = *candidate;
      flat.model.affine_source.reset();
      const auto ordinary = extrude(flat, distance, &error);
      Model actual = swept->model;
      actual.affine_source.reset();
      require(ordinary && encode(actual,swept->selection) == encode(ordinary->model,ordinary->selection),
              "Keeping the source changed the ordinary extrusion");
      require(validate_body(swept->model,swept->selection.active,&error), error);
      if (distance < 0) {
        continue;
      }
      std::vector<Id> new_body;
      for (const Face &f : swept->model.faces) {
        if (f.id >= candidate->model.next_id || f.id == candidate->face) {
          new_body.push_back(f.id);
        }
      }
      const auto united = boolean_bodies_result(
          swept->model, existing, new_body, BooleanOperation::Union);
      require(united.succeeded() && united.model && united.diagnostics.source_frame_steps == frames.size(),
              "Boolean after drawing and profile extrusion failed: "+united.message);
      check_result(*united.model, {1.5,0,2}, true);
      check_result(*united.model, {-.5,0,2}, true);
      check_result(*united.model, {2,0,2}, false);
    }
  }
  require(encode(drawn,loop) == before, "Fill or extrusion mutated the original sketch");

  Model round = *posed;
  Selection rim;
  const auto circle_curve = circle({4,0,.75}, {5,0,.75}, {0,0,1}, &error);
  require(circle_curve && append_curve(round,*circle_curve,0,2*std::numbers::pi,
                                       0,0,true,&rim,&error), error);
  const auto round_profile = prepare_profile(round,rim,&error);
  require(round_profile && recover_affine_source(round_profile->model),
          "Curved sketch fill lost its verified frame: "+error);
  const auto cylinder_body = extrude(*round_profile,4,&error);
  require(cylinder_body && recover_affine_source(cylinder_body->model) &&
              validate_body(cylinder_body->model,cylinder_body->selection.active,&error),
          "Curved sketch extrusion lost its verified frame or closed body: "+error);

  Affine triple_height;
  triple_height.columns[2] = {0,0,3};
  const auto drawing_frame = recover_affine_source(drawn);
  require(bool(drawing_frame), "Drawing frame was lost");
  const auto tripled = apply_affine_source(drawing_frame->model,std::array{triple_height},&error);
  require(bool(tripled), error);
  const auto tripled_profile = prepare_profile(*tripled,loop,&error);
  require(tripled_profile && recover_affine_source(tripled_profile->model), error);
  const auto unresolved = extrude(*tripled_profile,1,&error);
  require(unresolved && !unresolved->model.affine_source &&
              validate_body(unresolved->model,unresolved->selection.active,&error),
          "An unrepresentable inverse lost the ordinary solid or retained invalid history: "+error);
}

int main()
{
  Affine rotate; rotate.columns = {Vec3{1,0,0},Vec3{0,.6,.8},Vec3{0,-.8,.6}};
  Affine reflect; reflect.columns = {Vec3{-1.5,0,.125},Vec3{.25,1,0},Vec3{0,.125,1}};
  reflect.translation = {2,-3,.5};
  Affine translate; translate.translation = {.25,.125,.5};
  const std::array matrices{rotate,reflect,translate};
  check_filled_sketch_boolean();
  check_appended_geometry();
  check_face_extrusion();
  check_element_extrusion(matrices);
  check_translation_guards();
  check_duplicate_move(false,matrices);
  check_duplicate_move(true,matrices);
  for (bool curved : {false,true}) {
    Model source;
    const auto first = append(source,curved ? cylinder() : box()),
               second = append(source,curved ? cylinder({.5,.3,0}) : box({.5,.3,0}));
    Selection selection; selection.mode = 4;
    for (const auto &f : source.faces) selection.faces.push_back(f.id);
    selection.active = selection.faces.back();
    const auto original = encode(source,{});
    Model posed = source; std::string error;
    for (size_t i = 0; i < matrices.size(); ++i) {
      const auto transformed = transform_selected(posed,selection,matrices[i],&error);
      require(bool(transformed),"Complete native frame transform failed: "+error);
      posed = transformed->model;
      const auto frame = recover_affine_source(posed);
      require(frame && frame->transforms.size() == i+1 && encode(frame->model,{}) == original,
              "Common transform lost the original source or its ordered frame");
    }
    const auto bytes = encode(posed,selection);
    require(!bytes.empty() && bytes[8] == 10,"Verified common source did not use its bounded storage extension");
    const auto restored = decode(bytes.data(),bytes.size(),&error);
    require(restored && recover_affine_source(restored->model) && encode(restored->model,restored->selection) == bytes &&
            restored->selection.active == selection.active,"Common source frame lost storage/selection round trip: "+error);
    for (bool swap : {false,true}) for (auto op :
         {BooleanOperation::Union,BooleanOperation::Intersect,BooleanOperation::Subtract}) {
      const auto result = boolean_bodies_result(restored->model,swap ? second : first,swap ? first : second,op);
      require(result.succeeded() && result.model && result.diagnostics.source_frame_steps == matrices.size() &&
              result.diagnostics.source_frame_milliseconds >= 0,"Common source solve failed: "+result.message);
      for (double x : {-.71,.23,.77,1.17,1.91}) for (double y : {-.53,.19,.79,1.61}) {
        const bool a = curved ? x*x+y*y < 1 : std::abs(x) < 1 && std::abs(y) < 1;
        const bool b = curved ? (x-.5)*(x-.5)+(y-.3)*(y-.3) < 1 : std::abs(x-.5) < 1 && std::abs(y-.3) < 1;
        Vec3 point{x,y,1}; for (const auto &matrix : matrices) point = move_point(point,matrix);
        check_result(*result.model,point,op == BooleanOperation::Union ? a || b :
                     op == BooleanOperation::Intersect ? a && b : swap ? b && !a : a && !b);
      }
      const auto display = tessellate(*result.model,64,&error); require(bool(display),error);
      std::map<std::pair<int,int>,int> counts;
      for (const auto &polygon : display->polygons) for (size_t i = 0; i < polygon.size(); ++i)
        ++counts[std::minmax(polygon[i],polygon[(i+1)%polygon.size()])];
      for (const auto &[edge,count] : counts) require(count == 2,"Common-frame result display is not closed");
      const auto saved = encode(*result.model,{}),unchanged = encode(posed,selection);
      const auto reloaded = decode(saved.data(),saved.size(),&error);
      require(reloaded && recover_affine_source(reloaded->model) && unchanged == bytes && encode(source,{}) == original,
              "Common-frame result lost persistence or changed its operands");
    }
    auto stale = posed; stale.curves.front().origin.x = std::nextafter(stale.curves.front().origin.x,INFINITY);
    require(!recover_affine_source(stale),"A changed coefficient reused a stale common frame");
    const auto stale_bytes = encode(stale,{}); const auto flat = decode(stale_bytes.data(),stale_bytes.size(),&error);
    require(flat && !flat->model.affine_source,"A stale reference survived flat native storage");
    require(boolean_bodies_result(stale,first,second,BooleanOperation::Union).diagnostics.source_frame_steps == 0,
            "A changed source bypassed native solving through an old frame");
    Selection partial; partial.mode = 4; partial.faces = first;
    const auto edited = transform_selected(posed,partial,translate,&error);
    require(edited && !edited->model.affine_source,"Uncertified partial editing retained a construction reference");
    auto malformed = bytes;
    const auto offset = malformed.size()-8-24;
    const auto wrong = std::bit_cast<uint64_t>(.375);
    for (int i = 0; i < 8; ++i) malformed[offset+i] = uint8_t(wrong >> (8*i));
    checksum(malformed);
    require(!decode(malformed.data(),malformed.size(),&error),"A checksummed but false common transform was accepted");
    auto too_many = std::make_shared<AffineSource>(*posed.affine_source);
    too_many->transforms.resize(detail::max_affine_steps+1);
    Model excessive = posed; excessive.affine_source = too_many;
    require(!recover_affine_source(excessive),"An oversized transform history escaped its bound");
    auto nested = std::make_shared<AffineSource>(*posed.affine_source); nested->original = bytes;
    excessive.affine_source = nested;
    require(!recover_affine_source(excessive),"Nested construction references were recursively decoded");
    Affine singular; singular.columns[2] = {};
    require(!apply_affine_source(source,std::array{singular},&error) && encode(source,{}) == original,
            "Singular output mapping published geometry or changed source");
  }
  std::cout << "Native common affine source checks passed\n";
}
