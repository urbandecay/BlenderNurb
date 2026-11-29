/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_intersection_graph.hh"
#include "SOL_parameter_curves.hh"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>

namespace blender::solid {
namespace {
using Status = PlanarCutCrossings::Status;
struct Failure { Status status; std::string message; };
}
PlanarCutCrossings discover_planar_mixed_cut_crossings(
    const IntersectionGraphResult &source, PlanarCutCrossingOptions options)
{
  PlanarCutCrossings result;
  try {
    if (!(options.distance_tolerance > 0) || !std::isfinite(options.distance_tolerance) ||
        !(options.angle_tolerance > 0) || options.angle_tolerance >= 1 ||
        !std::isfinite(options.angle_tolerance) || !options.max_pairs || options.max_pairs > 1000000 ||
        !options.max_events || options.max_events > 1000000 || !options.max_junction_visits ||
        options.max_junction_visits > 16777216 || source.cuts.size() > 131072)
      throw Failure{Status::InvalidInput,"Invalid mixed planar crossing policy"};
    std::string error;
    if (!validate_source(source.model,&error)) throw Failure{Status::InvalidInput,error};
    auto visit = [&]() {
      if (result.junction_visits == options.max_junction_visits)
        throw Failure{Status::Limit,"Mixed planar crossing visit budget exceeded"};
      ++result.junction_visits;
    };
    std::set<Id> identities,edges;
    std::map<Id,bool> conics;
    std::map<Id,std::vector<Id>> incident;
    for (const auto &cut : source.cuts) {
      visit();
      const Edge *e = edge(source.model,cut.edge);
      if (!cut.intersection || !e || !identities.insert(cut.intersection).second || !edges.insert(e->id).second)
        throw Failure{Status::InvalidInput,"Invalid mixed planar cut identity"};
      const Curve &c = *curve(source.model,e->curve);
      if (c.kind != CurveKind::Line && c.kind != CurveKind::Conic)
        throw Failure{Status::Unresolved,"Mixed planar discovery supports native Lines and Conics"};
      conics.emplace(cut.intersection,c.kind == CurveKind::Conic);
      std::set<Id> faces;
      for (const auto &arc : cut.uses) {
        visit(); const Face *f = face(source.model,arc.face);
        if (!f || arc.use.edge != e->id || !arc.use.parameter_curve || !faces.insert(f->id).second)
          throw Failure{Status::InvalidInput,"Invalid mixed planar cut incidence"};
        const Surface &s = *surface(source.model,f->surface);
        if (check_parameter_curve(c,*arc.use.parameter_curve,s,*e,arc.use.parameter_tolerance,
              curve(source.model,s.curve),curve(source.model,s.other_curve)).status != ParameterCurveStatus::Verified)
          throw Failure{Status::Unresolved,"Mixed planar cut map could not be verified"};
        if (s.kind == SurfaceKind::Plane) incident[f->id].push_back(cut.intersection);
      }
      if (faces.size() < 2) throw Failure{Status::InvalidInput,"Unpaired mixed planar cut"};
    }
    std::array<std::set<std::pair<Id,Id>>,3> pairs;
    size_t total_pairs = 0;
    for (auto &[face,ids] : incident) {
      (void)face; std::sort(ids.begin(),ids.end());
      for (size_t i = 0; i < ids.size(); ++i) for (size_t j = i+1; j < ids.size(); ++j) {
        visit();
        const int kind = int(conics.at(ids[i]))+int(conics.at(ids[j]));
        if (pairs[kind].emplace(ids[i],ids[j]).second && ++total_pairs > options.max_pairs)
          throw Failure{Status::Limit,"Mixed planar aggregate pair budget exceeded"};
      }
    }
    for (int kind = 0; kind < 3; ++kind) {
      if (pairs[kind].empty()) continue;
      if (result.junction_visits == options.max_junction_visits)
        throw Failure{Status::Limit,"Mixed planar crossing work exhausted"};
      auto remaining = options;
      remaining.max_pairs -= result.compared_pairs;
      remaining.max_junction_visits -= result.junction_visits;
      // A full event quota must still allow proving that the next stage is empty.
      // A temporary first event will be rejected before any output is published.
      remaining.max_events = std::max(size_t(1),options.max_events-result.events.size());
      PlanarCutCrossings stage;
      if (kind == 0) {
        IntersectionGraphResult lines = source;
        std::erase_if(lines.cuts,[&](const IntersectionCut &c) { return conics.at(c.intersection); });
        stage = discover_planar_cut_crossings(lines,remaining);
      }
      else if (kind == 1) stage = discover_planar_line_conic_crossings(source,remaining);
      else stage = discover_planar_conic_crossings(source,remaining);
      result.compared_pairs += stage.compared_pairs;
      result.junction_visits += stage.junction_visits;
      if (stage.status != Status::Resolved) throw Failure{stage.status,stage.message};
      const size_t earlier = result.events.size();
      for (auto &event : stage.events) {
        std::optional<size_t> nearby;
        for (size_t i = 0; i < earlier; ++i) {
          visit();
          const Vec3 d = event.position-result.events[i].position;
          if (std::hypot(d.x,d.y,d.z) <= 2*options.distance_tolerance) {
            if (nearby) throw Failure{Status::Unresolved,"Several mixed planar junctions remain ambiguous"};
            nearby = i;
          }
        }
        if (nearby) {
          if (result.junction_visits == options.max_junction_visits)
            throw Failure{Status::Limit,"Mixed planar join work exhausted"};
          auto joined = reconcile_exact_cut_events(source,result.events[*nearby],event,
              options.distance_tolerance,options.max_junction_visits-result.junction_visits);
          result.junction_visits += joined.junction_visits;
          if (joined.status != Status::Resolved) throw Failure{joined.status,joined.message};
          result.events[*nearby] = std::move(joined.events.front()); continue;
        }
        if (result.events.size() == options.max_events)
          throw Failure{Status::Limit,"Mixed planar aggregate event budget exceeded"};
        event.id = Id(result.events.size()+1);
        result.events.push_back(std::move(event));
      }
    }
    result.status = Status::Resolved; return result;
  }
  catch (const Failure &failure) { result.status = failure.status; result.message = failure.message; }
  catch (const std::exception &failure) { result.status = Status::Unresolved; result.message = failure.what(); }
  result.events.clear(); return result;
}
}  // namespace blender::solid
