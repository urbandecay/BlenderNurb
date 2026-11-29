/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_boolean.hh"
#include "SOL_quadric.hh"
#include "boolean_selection_internal.hh"
#include "face_groups.hh"
#include "id_index.hh"
#include "native_endpoint_jet.hh"
#include "planar_projection.hh"

#include <algorithm>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>

namespace blender::solid {
namespace {

struct AssemblyChartIndex {
  IdIndex<Vertex> vertices;
  IdIndex<Curve> curves;
  IdIndex<Surface> surfaces;
};

struct Incidence {
  size_t face;
  int sense;
  std::array<size_t, 2> corners;
};

std::optional<int> cylinder_frame_orientation(const Surface &cylinder)
{
  const Surface frame{0, SurfaceKind::Plane, {}, cylinder.u, cylinder.v};
  const Curve axis{0, CurveKind::Line, {}, cylinder.w};
  return detail::exact::line_plane_sign(frame, axis, 1);
}

std::optional<std::array<std::array<Incidence, 2>, 2>> pair_tangent_edge_sectors(
    const Model &source,
    std::span<const Face> faces,
    const Edge &edge,
    std::span<const Incidence> uses,
    const std::set<std::pair<Id, Id>> &certified_endpoints)
{
  const Curve &line = *curve(source, edge.curve);
  if (uses.size() != 4 || line.kind != CurveKind::Line || edge.vertices[0] == edge.vertices[1]) {
    return {};
  }
  std::array<std::vector<Incidence>, 2> by_support;
  for (const Incidence &use : uses) {
    const SurfaceKind kind = surface(source, faces[use.face].surface)->kind;
    if (kind != SurfaceKind::Plane && kind != SurfaceKind::Cylinder) {
      return {};
    }
    by_support[kind == SurfaceKind::Plane ? 0 : 1].push_back(use);
  }
  for (const auto &pair : by_support) {
    if (pair.size() != 2 || pair[0].sense + pair[1].sense != 0 ||
        faces[pair[0].face].surface != faces[pair[1].face].surface ||
        faces[pair[0].face].orientation != faces[pair[1].face].orientation)
    {
      return {};
    }
  }
  const Face &flat = faces[by_support[0][0].face], &curved = faces[by_support[1][0].face];
  const Surface &plane = *surface(source, flat.surface), &wall = *surface(source, curved.surface);
  const Curve radial{0, CurveKind::Conic, wall.origin, wall.u, wall.v};
  const Curve axis{0, CurveKind::Line, plane.origin, wall.w};
  const auto side = conic_plane_support_side(radial, plane);
  const auto handedness = cylinder_frame_orientation(wall);
  using detail::exact::line_plane_sign;
  if (!side || !*side || !handedness || *side * *handedness * curved.orientation != flat.orientation ||
      conic_plane_support_strict_side(radial, plane) != 0 || line_plane_sign(plane, axis, 1) != 0 ||
      line_plane_sign(plane, line, 0) != 0 || line_plane_sign(plane, line, 1) != 0)
  {
    return {};
  }
  bool has_rounded_endpoint = false;
  for (const Id point : edge.vertices) {
    if (point_quadric_sign(vertex(source, point)->position, wall) != 0) {
      if (!certified_endpoints.contains({edge.id, point})) {
        return {};
      }
      has_rounded_endpoint = true;
    }
  }
  if (has_rounded_endpoint) {
    // An independently rounded cut point need not satisfy the implicit
    // equation exactly. Its existing incidence proof and the original Line
    // on the Cylinder establish the entire contact without moving the point.
    const auto contact = intersect_line_quadric(line, edge, wall);
    if (!contact || contact->state != EdgePlaneState::Coincident) {
      return {};
    }
  }
  // The two oriented face normals oppose each other. Opposite edge traversal
  // then pairs the faces that enter the same local side of the generator.
  if (by_support[0][0].sense == by_support[1][0].sense) {
    std::swap(by_support[1][0], by_support[1][1]);
  }
  return std::array{std::array{by_support[0][0], by_support[1][0]},
                    std::array{by_support[0][1], by_support[1][1]}};
}

std::optional<std::array<Surface, 2>> contact_factor_planes(const Model &source,
                                                           const Vec3 point,
                                                           const std::map<Id, int> &orientation)
{
  if (orientation.size() != 2) {
    return {};
  }
  const auto &a = *surface(source, orientation.begin()->first);
  const auto &b = *surface(source, orientation.rbegin()->first);
  if (a.kind != SurfaceKind::Cylinder || b.kind != SurfaceKind::Cylinder ||
      point_quadric_sign(point, a) != 0 || point_quadric_sign(point, b) != 0)
  {
    return {};
  }
  const auto hand_a = cylinder_frame_orientation(a), hand_b = cylinder_frame_orientation(b);
  if (!hand_a || !hand_b ||
      *hand_a * *hand_b * orientation.begin()->second * orientation.rbegin()->second >= 0)
  {
    return {};
  }
  const auto planes = factor_cylinder_intersection_planes(a, b);
  const Curve probe{0, CurveKind::Line, point};
  if (!planes || !std::all_of(planes->begin(), planes->end(), [&](const Surface &plane) {
        return detail::exact::line_plane_sign(plane, probe, 0) == 0;
      }))
  {
    return {};
  }
  return planes;
}

std::optional<NativeFaceAssembly> assemble_faces(const Model &source,
                                                std::span<const Id> selected,
                                                bool closed,
                                                bool split_shell_contacts,
                                                std::string *error,
                                                const std::set<std::pair<Id, Id>> &certified_endpoints = {},
                                                const FaceMaterialWalks &material_walks = {},
                                                const detail::OperandEndpointOrigins &operand_origins =
                                                    {})
try
{
  if (selected.size() > 131072)
    throw std::runtime_error("Native face assembly exceeds its face budget");
  std::string message;
  if (!validate_source(source,&message)) throw std::runtime_error(message);
  std::map<Id,const Face *> indexed;
  for (const Face &f : source.faces) indexed.emplace(f.id,&f);
  const IdIndex<Edge> edges(source.edges);
  NativeFaceAssembly result{source,{}};
  result.model.faces.clear();
  std::set<Id> used_faces;
  std::vector<size_t> face_parents, corner_parents;
  std::vector<size_t> corner_faces;
  auto root = [](std::vector<size_t> &parents, size_t id) {
    size_t top = id;
    while (parents[top] != top) top = parents[top];
    while (parents[id] != id) {
      const size_t next = parents[id]; parents[id] = top; id = next;
    }
    return top;
  };
  auto join = [&](std::vector<size_t> &parents, size_t a, size_t b) {
    a = root(parents,a); b = root(parents,b);
    parents[std::max(a,b)] = std::min(a,b);
  };
  std::map<Id,std::vector<Incidence>> uses;
  std::map<Id,std::vector<size_t>> vertex_corners;
  std::optional<AssemblyChartIndex> chart_index;
  std::map<size_t, std::vector<std::vector<Coedge>>> joined_boundaries;
  size_t total = 0;
  for (Id id : selected) {
    if (!indexed.contains(id) || !used_faces.insert(id).second)
      throw std::runtime_error("Native face assembly has a missing or repeated face");
    const Face &f = *indexed.at(id);
    const size_t index = result.model.faces.size();
    face_parents.push_back(index);
    auto loop = [&](const std::vector<Coedge> &boundary, const std::map<Id, bool> *senses = nullptr) {
      if (boundary.size() > 1048576-total)
        throw std::runtime_error("Native face assembly exceeds its coedge budget");
      total += boundary.size();
      const size_t base = corner_parents.size();
      for (size_t i = 0; i < boundary.size(); ++i) {
        corner_parents.push_back(base+i);
        if (split_shell_contacts || !operand_origins.empty()) {
          corner_faces.push_back(index);
        }
        const Coedge &use = boundary[i];
        const Edge &e = *edges.at(use.edge);
        vertex_corners[e.vertices[use.reversed ? 1 : 0]].push_back(base+i);
      }
      for (size_t i = 0; i < boundary.size(); ++i) {
        const Coedge &use = boundary[i];
        const size_t from = base+i, to = base+(i+1)%boundary.size();
        const bool reversed = senses ? senses->at(use.edge) : use.reversed;
        uses[use.edge].push_back({index,f.orientation*(reversed ? -1 : 1),
                                 use.reversed ? std::array{to,from} : std::array{from,to}});
      }
    };
    const auto contacts = detail::touching_trim_vertices(f, edges);
    std::optional<std::vector<std::vector<UVArcUse>>> walks;
    const auto retained = material_walks.find(f.id);
    if (retained != material_walks.end()) {
      walks = retained->second;
    }
    else if (!contacts.empty()) {
      if (!chart_index) {
        chart_index.emplace(AssemblyChartIndex{IdIndex<Vertex>(source.vertices),
                                               IdIndex<Curve>(source.curves),
                                               IdIndex<Surface>(source.surfaces)});
      }
      const Surface *contact_support = chart_index->surfaces.at(f.surface);
      if (contact_support->kind == SurfaceKind::Plane) {
        walks = detail::planar_material_border_walks(
            f, *contact_support, edges, chart_index->curves, chart_index->vertices, contacts);
      }
      else {
        walks = detail::mapped_material_border_walks(f, edges, contacts, &source);
      }
    }
    if (!walks) {
      loop(f.outer);
      for (const auto &hole : f.holes) loop(hole);
    }
    else {
      std::map<Id, bool> senses;
      std::map<Id, const Coedge *> originals;
      const auto remember = [&](const auto &ring) {
        for (const Coedge &use : ring) {
          senses.emplace(use.edge, use.reversed);
          originals.emplace(use.edge, &use);
        }
      };
      remember(f.outer);
      for (const auto &hole : f.holes) remember(hole);
      std::vector<std::vector<Coedge>> boundaries;
      std::optional<bool> reversed;
      bool compatible = true;
      const bool retained_walk = retained != material_walks.end();
      std::set<Id> recorded;
      for (const auto &walk : *walks) {
        std::vector<Coedge> boundary;
        Id start = 0, previous = 0;
        for (const UVArcUse &use : walk) {
          Coedge arc = *originals.at(use.arc);
          const bool flips = arc.reversed != use.reversed;
          if (retained_walk) {
            const Edge &edge = *edges.at(use.arc);
            const Id from = edge.vertices[use.reversed ? 1 : 0];
            if (flips || !recorded.insert(use.arc).second || (previous && previous != from)) {
              throw std::runtime_error("Retained chart walk disagrees with its reconstructed face");
            }
            if (!start) start = from;
            previous = edge.vertices[use.reversed ? 0 : 1];
          }
          compatible &= !reversed || *reversed == flips;
          reversed = flips;
          arc.reversed = use.reversed;
          boundary.push_back(std::move(arc));
        }
        if (retained_walk && (!start || start != previous)) {
          throw std::runtime_error("Retained chart walk does not close");
        }
        loop(boundary, &senses);
        if (split_shell_contacts) {
          boundaries.push_back(std::move(boundary));
        }
      }
      if (retained_walk && recorded.size() != originals.size()) {
        throw std::runtime_error("Retained chart walk omits a reconstructed face border");
      }
      if (split_shell_contacts && compatible) {
        if (reversed && *reversed) {
          for (auto &ring : boundaries) {
            std::reverse(ring.begin(), ring.end());
            for (Coedge &use : ring) use.reversed = !use.reversed;
          }
        }
        joined_boundaries.emplace(index, std::move(boundaries));
      }
    }
    result.model.faces.push_back(f);
  }
  std::map<Id,size_t> boundary_ports;
  std::vector<Id> contact_edges;
  const auto connect_corners = [&](const Incidence &a, const Incidence &b) {
    if (a.sense+b.sense != 0)
      throw std::runtime_error("Native face assembly has inconsistent edge orientation");
    for (size_t end = 0; end < 2; ++end) join(corner_parents,a.corners[end],b.corners[end]);
  };
  for (const auto &[id,incidences] : uses) {
    if (incidences.size() > 2 && closed && split_shell_contacts) {
      contact_edges.push_back(id);
      continue;
    }
    if (incidences.size() > 2 || (closed && incidences.size() != 2))
      throw std::runtime_error("Native face assembly has an open or nonmanifold edge");
    if (incidences.size() == 1) {
      for (Id vertex : edges.at(id)->vertices) ++boundary_ports[vertex];
      continue;
    }
    const auto &a = incidences[0], &b = incidences[1];
    connect_corners(a, b);
    join(face_parents,a.face,b.face);
  }
  std::vector<Id> shell_keys;
  const auto build_shell_keys = [&]() {
    if (!shell_keys.empty()) return;
    shell_keys.assign(selected.size(), std::numeric_limits<Id>::max());
    for (size_t i = 0; i < selected.size(); ++i) {
      const size_t shell = root(face_parents, i);
      shell_keys[shell] = std::min(shell_keys[shell], selected[i]);
    }
  };
  std::map<Id, std::vector<std::array<size_t, 2>>> tangent_corner_pairs;
  std::map<Id, Id> copied_contact_edges;
  if (!contact_edges.empty()) {
    build_shell_keys();
    std::map<Id, std::map<size_t, Id>> copies;
    for (Id id : contact_edges) {
      // Ordinary edges must already connect each shell. Duplicate the
      // contact only where the oriented uses partition into complete pairs.
      std::map<Id, std::vector<Incidence>> pairs;
      for (const Incidence &incidence : uses.at(id)) {
        pairs[shell_keys[root(face_parents, incidence.face)]].push_back(incidence);
      }
      std::vector<std::array<Incidence, 2>> sectors;
      for (const auto &[key, pair] : pairs) {
        if (pair.size() == 2) {
          sectors.push_back({pair[0], pair[1]});
        }
        else if (const auto matching = pair_tangent_edge_sectors(
                     source, result.model.faces, *edges.at(id), pair, certified_endpoints))
        {
          sectors.insert(sectors.end(), matching->begin(), matching->end());
          for (int end = 0; end < 2; ++end) {
            tangent_corner_pairs[edges.at(id)->vertices[end]].push_back(
                {(*matching)[0][0].corners[end], (*matching)[1][0].corners[end]});
          }
        }
        else {
          throw std::runtime_error("Native face assembly has an unpaired edge within a touching shell");
        }
      }
      for (size_t sector = 0; sector < sectors.size(); ++sector) {
        const auto &pair = sectors[sector];
        connect_corners(pair[0], pair[1]);
        Id copy_id = id;
        if (sector != 0) {
          if (result.model.next_id == std::numeric_limits<Id>::max()) {
            throw std::runtime_error("Native shell contact exhausted edge identities");
          }
          Edge copy = *edges.at(id);
          copy.id = copy_id = result.model.next_id++;
          result.model.edges.push_back(copy);
          copied_contact_edges.emplace(copy_id, id);
        }
        uses[copy_id] = {pair[0], pair[1]};
        for (const Incidence &use : pair) {
          const auto [entry, fresh] = copies[id].emplace(use.face, copy_id);
          if (!fresh && entry->second != copy_id) {
            throw std::runtime_error("One face occupies two sectors on a touching edge");
          }
        }
      }
    }
    for (size_t i = 0; i < result.model.faces.size(); ++i) {
      auto rewire = [&](std::vector<Coedge> &loop) {
        for (Coedge &use : loop) {
          const auto contact = copies.find(use.edge);
          if (contact != copies.end()) use.edge = contact->second.at(i);
        }
      };
      Face &face = result.model.faces[i];
      rewire(face.outer);
      for (auto &hole : face.holes) rewire(hole);
      if (auto joined = joined_boundaries.find(i); joined != joined_boundaries.end()) {
        for (auto &loop : joined->second) rewire(loop);
      }
    }
  }
  struct ContactEnd {
    const Edge *edge;
    const std::vector<Incidence> *uses;
    int end;
  };
  std::optional<std::map<Id, std::vector<ContactEnd>>> incident_ends;
  size_t contact_work = 0;
  const auto contact_visit = [&]() {
    if (contact_work == 1048576) {
      throw std::runtime_error("Native shell contact exhausted its sector proof budget");
    }
    ++contact_work;
  };
  const auto separated_by_factors = [&](const Id id, std::span<const size_t> corners) {
    const Vec3 point = vertex(source, id)->position;
    std::map<Id, int> orientations;
    for (size_t corner : corners) {
      contact_visit();
      const Face &face = result.model.faces[corner_faces[corner]];
      const auto [prior, fresh] = orientations.try_emplace(face.surface, face.orientation);
      if (!fresh && prior->second != face.orientation) {
        return false;
      }
    }
    const auto factors = contact_factor_planes(source, point, orientations);
    if (!factors) {
      return false;
    }
    if (!incident_ends) {
      incident_ends.emplace();
      const IdIndex<Edge> available(result.model.edges);
      for (const auto &[edge_id, incidences] : uses) {
        contact_visit();
        const Edge *edge = available.at(edge_id);
        for (int end = 0; end < 2; ++end) {
          (*incident_ends)[edge->vertices[end]].push_back({edge, &incidences, end});
        }
      }
    }
    // At the crossing of the two factors the cylinder normals agree before
    // orientation. The selected surface sides oppose each other. Each corner
    // fan must enter one of two distinct sectors bounded by the factor planes.
    for (Surface factor : *factors) {
      factor.origin = {};
      std::map<size_t, int> signs;
      for (const auto &[edge, incidences, end] : incident_ends->at(id)) {
        contact_visit();
        const Curve &carrier = *curve(source, edge->curve);
        if (carrier.kind != CurveKind::Line && carrier.kind != CurveKind::Conic) {
          return false;
        }
        const double sense = (end == 0) == (edge->end > edge->start) ? 1 : -1;
        const auto jet = detail::native_endpoint_jet(carrier, end ? edge->end : edge->start, sense);
        if (!jet || !detail::same_jet_point(*jet, {point, {}, {}, {}})) {
          return false;
        }
        using detail::exact::line_plane_sign;
        auto side = line_plane_sign(factor, {0, CurveKind::Line, jet->direction}, 0);
        if (side == 0) {
          side = line_plane_sign(factor, {0, CurveKind::Line, jet->acceleration}, 0);
        }
        if (!side) {
          return false;
        }
        for (const Incidence &use : *incidences) {
          contact_visit();
          int &sign = signs[root(corner_parents, use.corners[end])];
          if (*side != 0) {
            if (sign && sign != *side) {
              return false;
            }
            sign = *side;
          }
        }
      }
      if (signs.size() != 2 || !signs.begin()->second ||
          signs.begin()->second + signs.rbegin()->second != 0)
      {
        return false;
      }
    }
    return true;
  };
  const auto originally_separate_fans = [&](Id id, std::span<const size_t> corners) {
    const auto proven = operand_origins.find(id);
    if (proven == operand_origins.end()) {
      return false;
    }
    std::map<size_t, Id> original_by_fan;
    std::set<Id> originals;
    for (const auto &[edge, original, end] : proven->second) {
      contact_visit();
      const auto incidences = uses.find(edge);
      if (incidences == uses.end()) {
        continue;
      }
      for (const Incidence &use : incidences->second) {
        const size_t fan = root(corner_parents, use.corners[end]);
        const auto [prior, fresh] = original_by_fan.try_emplace(fan, original);
        if (fresh ? !originals.insert(original).second : prior->second != original) {
          return false;
        }
      }
    }
    return std::ranges::all_of(corners, [&](size_t corner) {
      contact_visit();
      return original_by_fan.contains(root(corner_parents, corner));
    });
  };
  // Split closed corner fans only when independent shells or proved local
  // contact sectors account for them.
  std::map<Id, std::map<size_t, Id>> separated;
  std::optional<IdIndex<Vertex>> contact_points;
  for (const auto &[native_vertex,corners] : vertex_corners) {
    const size_t fan = root(corner_parents,corners.front());
    const bool multiple = std::any_of(corners.begin(), corners.end(), [&](size_t corner) {
      return root(corner_parents, corner) != fan;
    });
    if (multiple) {
      const bool separate_operand_fans = !split_shell_contacts &&
                                         originally_separate_fans(native_vertex, corners);
      if (!closed || (!split_shell_contacts && !separate_operand_fans)) {
        throw std::runtime_error("Native face assembly has disconnected face fans at a vertex");
      }
      build_shell_keys();
      std::map<Id, std::set<size_t>> fans;
      for (size_t corner : corners) {
        const size_t shell = root(face_parents, corner_faces[corner]);
        const size_t corner_fan = root(corner_parents, corner);
        fans[shell_keys[shell]].insert(corner_fan);
      }
      for (const auto &[shell, sectors] : fans) {
        if (sectors.size() < 2 || separate_operand_fans) {
          continue;
        }
        const auto touches = tangent_corner_pairs.find(native_vertex);
        const bool tangent = touches != tangent_corner_pairs.end() &&
            std::any_of(touches->second.begin(), touches->second.end(), [&](const auto &pair) {
              contact_visit();
              const size_t a = root(corner_parents, pair[0]), b = root(corner_parents, pair[1]);
              return a != b && sectors.contains(a) && sectors.contains(b);
            });
        if (sectors.size() != 2 ||
            (!tangent && !(fans.size() == 1 && separated_by_factors(native_vertex, corners))))
        {
          throw std::runtime_error("Native face assembly has disconnected face fans within one shell");
        }
      }
      auto &ids = separated[native_vertex];
      if (!contact_points) {
        contact_points.emplace(source.vertices);
      }
      const Vec3 position = contact_points->at(native_vertex)->position;
      for (const auto &[shell, sectors] : fans) {
        for (const size_t sector : sectors) {
          Id id = native_vertex;
          if (!ids.empty()) {
            if (result.model.next_id == std::numeric_limits<Id>::max()) {
              throw std::runtime_error("Native shell contact exhausted vertex identities");
            }
            id = result.model.next_id++;
            result.model.vertices.push_back({id, position});
          }
          ids.emplace(sector, id);
        }
      }
    }
    const size_t ports = boundary_ports[native_vertex];
    if (ports != 0 && ports != 2)
      throw std::runtime_error("Native face assembly has a nonmanifold boundary vertex");
  }
  if (!separated.empty()) {
    const IdIndex<Curve> curves(source.curves);
    size_t visits = 0;
    const auto visit = [&]() {
      if (visits == 1048576) {
        throw std::runtime_error("Native shell contact exhausted endpoint proof work");
      }
      ++visits;
    };
    for (Edge &edge : result.model.edges) {
      const auto used = uses.find(edge.id);
      if (used == uses.end()) {
        continue;
      }
      for (int end = 0; end < 2; ++end) {
        Id &vertex = edge.vertices[end];
        const auto split = separated.find(vertex);
        if (split == separated.end()) {
          continue;
        }
        const double t = end == 0 ? edge.start : edge.end;
        const Vec3 point = contact_points->at(vertex)->position;
        const Curve &carrier = *curves.at(edge.curve);
        bool exact_endpoint;
        if (carrier.kind == CurveKind::Conic) {
          visit();
          const auto jet = detail::native_endpoint_jet(carrier, t, 1);
          exact_endpoint = jet && detail::same_jet_point(*jet, {point, {}, {}, {}});
        }
        else {
          exact_endpoint = detail::exact_curve_point(carrier, t, point, visit);
        }
        if (!exact_endpoint) {
          const auto copied = copied_contact_edges.find(edge.id);
          const Id original = copied != copied_contact_edges.end() ? copied->second : edge.id;
          if (!certified_endpoints.contains({original, vertex})) {
            throw std::runtime_error("Native shell contact needs exact original edge endpoints");
          }
        }
        vertex = split->second.at(root(corner_parents, used->second.front().corners[end]));
      }
    }
    const IdIndex<Edge> rewired(result.model.edges);
    const auto continuous = [&](const std::vector<Coedge> &ring) {
      Id first = 0, previous = 0;
      for (const Coedge &use : ring) {
        const Edge &edge = *rewired.at(use.edge);
        const Id from = edge.vertices[use.reversed ? 1 : 0];
        if (previous && previous != from) {
          return false;
        }
        if (!first) first = from;
        previous = edge.vertices[use.reversed ? 0 : 1];
      }
      return first && previous == first;
    };
    for (const auto &[index, loops] : joined_boundaries) {
      Face &face = result.model.faces[index];
      if (!continuous(face.outer) ||
          !std::all_of(face.holes.begin(), face.holes.end(), continuous))
      {
        if (loops.empty() || !std::all_of(loops.begin(), loops.end(), continuous)) {
          throw std::runtime_error("Separated shell contact needs closed native material walks");
        }
        face.outer = loops.front();
        face.holes.assign(loops.begin() + 1, loops.end());
      }
    }
  }
  std::map<size_t,size_t> shell_indices;
  for (size_t i = 0; i < selected.size(); ++i) {
    const size_t component = root(face_parents,i);
    const auto [entry,inserted] = shell_indices.emplace(component,result.shells.size());
    if (inserted) result.shells.emplace_back();
    result.shells[entry->second].push_back(selected[i]);
  }
  if (split_shell_contacts && result.shells.size() > 1) {
    // A logical patch also belongs to just one independently editable shell.
    std::map<std::pair<Id, size_t>, Id> groups;
    for (size_t i = 0; i < selected.size(); ++i) {
      const Face &face = result.model.faces[i];
      if (face.group) {
        const auto key = std::pair{face.group, root(face_parents, i)};
        const auto [anchor, fresh] = groups.emplace(key, face.id);
        if (!fresh && (face.id == face.group || anchor->second != face.group)) {
          anchor->second = face.id == face.group ? face.id : std::min(anchor->second, face.id);
        }
      }
    }
    for (size_t i = 0; i < selected.size(); ++i) {
      Face &face = result.model.faces[i];
      if (face.group) {
        face.group = groups.at({face.group, root(face_parents, i)});
      }
    }
  }
  detail::rebase_face_groups(result.model);
  std::set<Id> kept_edges, kept_vertices, kept_curves, kept_surfaces;
  for (const auto &[id,incidences] : uses) { (void)incidences; kept_edges.insert(id); }
  for (const Face &f : result.model.faces) kept_surfaces.insert(f.surface);
  std::erase_if(result.model.edges,[&](const Edge &e) { return !kept_edges.contains(e.id); });
  std::erase_if(result.model.surfaces,[&](const Surface &s) { return !kept_surfaces.contains(s.id); });
  for (const Edge &e : result.model.edges) {
    kept_vertices.insert(e.vertices.begin(),e.vertices.end()); kept_curves.insert(e.curve);
  }
  for (const Surface &s : result.model.surfaces) {
    if (s.curve) kept_curves.insert(s.curve);
    if (s.other_curve) kept_curves.insert(s.other_curve);
  }
  std::erase_if(result.model.vertices,[&](const Vertex &v) { return !kept_vertices.contains(v.id); });
  std::erase_if(result.model.curves,[&](const Curve &c) { return !kept_curves.contains(c.id); });
  if (!validate_source(result.model,&message)) throw std::runtime_error(message);
  return result;
}
catch (const std::exception &exception) {
  if (error) *error = exception.what();
  return {};
}
}  // namespace

std::optional<NativeFaceAssembly> assemble_native_faces(
    const Model &source, std::span<const Id> selected, bool closed, std::string *error)
{
  return assemble_faces(source, selected, closed, false, error);
}

std::optional<NativeFaceAssembly> detail::assemble_complete_boolean_faces(
    const Model &source,
    std::span<const Id> selected,
    std::string *error,
    const std::set<std::pair<Id, Id>> &certified_endpoints,
    const FaceMaterialWalks &material_walks)
{
  return assemble_faces(source, selected, true, true, error, certified_endpoints, material_walks);
}

std::optional<NativeFaceAssembly> detail::assemble_reconstructed_operand_faces(
    const Model &source,
    std::span<const Id> selected,
    const FaceMaterialWalks &material_walks,
    const OperandEndpointOrigins &endpoint_origins,
    std::string *error)
{
  return assemble_faces(source, selected, true, false, error, {}, material_walks, endpoint_origins);
}
}  // namespace blender::solid
