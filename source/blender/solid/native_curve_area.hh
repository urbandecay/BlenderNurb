/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "SOL_geometry.hh"

namespace blender::solid::detail {

/** Integrate a rational quadratic's signed area contribution for loop
 * orientation. The boundary itself retains its native rational controls. */
inline Vec3 rational_quadratic_area(const Curve &curve, double a, double b, Vec3 reference = {})
{
  constexpr double nodes[] = {.09501250983763744,
                              .2816035507792589,
                              .4580167776572274,
                              .6178762444026438,
                              .7554044083550030,
                              .8656312023878318,
                              .9445750230732326,
                              .9894009349916499};
  constexpr double weights[] = {.1894506104550685,
                                .1826034150449236,
                                .1691565193950025,
                                .1495959888165767,
                                .1246289712555339,
                                .09515851168249278,
                                .06225352393864789,
                                .02715245941175409};
  Curve local = curve;
  local.origin = local.origin - reference;
  local.u = local.u - reference;
  local.v = local.v - reference;
  Vec3 integral;
  for (int i = 0; i < 8; ++i) {
    for (const double sign : {-1.0, 1.0}) {
      const double t = (a + b) * .5 + sign * nodes[i] * (b - a) * .5;
      integral = integral + cross(evaluate(local, t), tangent(local, t)) * weights[i];
    }
  }
  return integral * ((b - a) * .5);
}

}  // namespace blender::solid::detail
