// Trigonométrie déterministe (ADR-0007, ADR-0011) : sin, cos, atan2 avec les seules opérations + - * / sqrt, donc IDENTIQUES au bit
// près sur toute plateforme IEEE 754 compilée sans multiply-add fusionné (-ffp-contract=off). La libm n'offre pas cette garantie :
// ses fonctions transcendantes diffèrent d'un dernier bit entre glibc, libm d'Apple et musl, ce qui casserait le rejeu inter-plateformes
// de tout ce qui est publié (azimuts sonores, cibles d'attention).
//
// Domaine : |x| <= 1e4 rad pour sin/cos (réduction d'argument par soustraction de multiples de 2 pi) ; hors domaine ou non fini : 0.
// Erreur absolue mesurée contre la libm (tests seulement) : < 1e-12 sur le domaine d'usage (angles de quelques tours).
#pragma once

#include <cmath>
#include <cstdint>

namespace acai::platform::detmath {

inline constexpr double kPi = 3.14159265358979323846264338327950288;
inline constexpr double kHalfPi = 1.57079632679489661923132169163975144;
inline constexpr double kTwoPi = 6.28318530717958647692528676655900577;

// Ramène x dans [-pi, pi] ; non fini ou |x| > 1e4 : retourne 0.
inline double reduce_angle(double x) {
  if (!(x > -1e4 && x < 1e4)) return 0.0;
  const auto n = static_cast<std::int64_t>(x / kTwoPi);  // troncature vers zéro
  double r = x - static_cast<double>(n) * kTwoPi;
  if (r > kPi) r -= kTwoPi;
  else if (r < -kPi) r += kTwoPi;
  return r;
}

inline double det_sin(double x) {
  double r = reduce_angle(x);
  if (r > kHalfPi) r = kPi - r;
  else if (r < -kHalfPi) r = -kPi - r;
  const double r2 = r * r;
  // Taylor jusqu'à r^17 : erreur < 5e-14 sur [-pi/2, pi/2]
  const double p = 1.0 + r2 * (-1.0 / 6.0 + r2 * (1.0 / 120.0 + r2 * (-1.0 / 5040.0 + r2 * (1.0 / 362880.0 + r2 * (-1.0 / 39916800.0 +
                   r2 * (1.0 / 6227020800.0 + r2 * (-1.0 / 1307674368000.0 + r2 * (1.0 / 355687428096000.0))))))));
  return r * p;
}

inline double det_cos(double x) { return det_sin(x + kHalfPi); }

// atan(t) pour |t| <= 1 : deux réductions de moitié d'angle (atan t = 2 atan(t / (1 + sqrt(1 + t^2)))) puis série.
inline double atan_unit(double t) {
  for (int i = 0; i < 2; ++i) t = t / (1.0 + std::sqrt(1.0 + t * t));
  const double t2 = t * t;
  const double s = 1.0 + t2 * (-1.0 / 3.0 + t2 * (1.0 / 5.0 + t2 * (-1.0 / 7.0 + t2 * (1.0 / 9.0 + t2 * (-1.0 / 11.0 + t2 * (1.0 / 13.0 +
                   t2 * (-1.0 / 15.0 + t2 * (1.0 / 17.0))))))));
  return 4.0 * t * s;
}

// Angle de (x, y) dans ]-pi, pi] ; (0, 0) et non fini : 0.
inline double det_atan2(double y, double x) {
  const double ax = x < 0.0 ? -x : x;
  const double ay = y < 0.0 ? -y : y;
  if (!(ax < 1e300 && ay < 1e300) || (ax == 0.0 && ay == 0.0)) return 0.0;
  double a = ay <= ax ? atan_unit(ay / ax) : kHalfPi - atan_unit(ax / ay);
  if (x < 0.0) a = kPi - a;
  return y < 0.0 ? -a : a;
}

// Conversion en milliradians entiers, arrondie au plus proche, saturée (valeur non finie : 0).
inline std::int32_t to_mrad(double rad) {
  if (!(rad > -2e6 && rad < 2e6)) return 0;
  const double v = rad * 1000.0;
  return static_cast<std::int32_t>(v + (v >= 0.0 ? 0.5 : -0.5));
}

}  // namespace acai::platform::detmath
