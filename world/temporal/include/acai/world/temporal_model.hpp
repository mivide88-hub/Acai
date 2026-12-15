// Modèle temporel (MON-10, SIM-05) : prédiction à court terme (1 à 5 s) des entités dynamiques, AVEC incertitude ; horizons et
// modèle configurables. L'erreur de chaque prédiction est mesurée contre la réalité observée et publiée (PredictionError) : c'est la
// matière première de la curiosité (AFF-07) et de l'apprentissage (P6).
//
// Principe. Chaque piste est suivie par un filtre de Kalman à 4 états (x, y, vx, vy ; z maintenu) alimenté par la position des
// Observation (variances et covariance xy lues dans covariance_6x6, indices 0, 1, 6 et 7). Le SUIVI est toujours à vitesse constante
// (c'est lui qui estime la vitesse) ; le MODÈLE choisit comment on PROPAGE l'état au-delà de la dernière mesure :
//   - « cv »        : vitesse constante, bruit d'accélération blanc d'écart-type accel_sd (le modèle du filtre) ;
//   - « damped_cv » : la vitesse s'amortit (virages, arrêts) ; même bruit que « cv » (approximation documentée) ;
//   - « static »    : l'entité reste où elle est ; l'incertitude croît comme une marche aléatoire.
// Toute prédiction déclare son horizon et sa covariance de position (SIM-05) : jamais une position sans incertitude.
//
// Déterminisme (conventions §5, ADR-0007) : doubles, uniquement + - * / et sqrt ; AUCUNE fonction transcendante de libm (l'amortissement
// utilise un développement de Padé, pas exp()) ; compilé avec -ffp-contract=off : mêmes entrées, mêmes octets sur x86-64 et arm64.
// Le composant n'agit dans le temps que sur Tick et sur ses messages d'entrée (boîte aux lettres, ADR-0009).
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "acai/executive/topics.hpp"
#include "acai/executive/types.hpp"
#include "acai/p3/topics.hpp"
#include "acai/platform/provenance.hpp"

namespace acai::world {

using executive::Inbound;
using executive::Mailbox;
using executive::Out;
using platform::TimeNs;
inline constexpr TimeNs kMs = 1'000'000;
inline constexpr std::int64_t kNominalTickMs = 100;  // période du Tick (ADR-0009) : sert à dimensionner la file des évaluations en attente

// ---------------------------------------------------------------- modèles de mouvement

enum class MotionKind : std::uint8_t { cv = 0, damped_cv = 1, stationary = 2 };

inline const char* motion_name(MotionKind k) {
  switch (k) {
    case MotionKind::cv: return "cv";
    case MotionKind::damped_cv: return "damped_cv";
    case MotionKind::stationary: return "static";
  }
  return "cv";
}
inline std::optional<MotionKind> motion_from_name(const std::string& s) {
  if (s == "cv") return MotionKind::cv;
  if (s == "damped_cv") return MotionKind::damped_cv;
  if (s == "static") return MotionKind::stationary;
  return std::nullopt;
}

struct MotionParams {
  MotionKind kind = MotionKind::cv;
  double accel_sd = 0.5;         // m/s² : écart-type de l'accélération (bruit de processus)
  double damping_per_s = 0.5;    // 1/s : amortissement de la vitesse (damped_cv)
  double static_walk_sd = 0.3;   // m/√s : intensité de la marche aléatoire (static)
};

// ---------------------------------------------------------------- algèbre 4x4 (sans dépendance, ordre des boucles fixé)

namespace detail {

using Vec4 = std::array<double, 4>;
using Mat4 = std::array<double, 16>;

inline Mat4 identity4() {
  Mat4 m{};
  for (std::size_t i = 0; i < 4; ++i) m[i * 4 + i] = 1.0;
  return m;
}
inline Mat4 mul(const Mat4& a, const Mat4& b) {
  Mat4 c{};
  for (std::size_t i = 0; i < 4; ++i) {
    for (std::size_t j = 0; j < 4; ++j) {
      double s = 0.0;
      for (std::size_t k = 0; k < 4; ++k) s += a[i * 4 + k] * b[k * 4 + j];
      c[i * 4 + j] = s;
    }
  }
  return c;
}
inline Mat4 transpose(const Mat4& a) {
  Mat4 t{};
  for (std::size_t i = 0; i < 4; ++i) {
    for (std::size_t j = 0; j < 4; ++j) t[j * 4 + i] = a[i * 4 + j];
  }
  return t;
}
inline void symmetrize(Mat4& p) {
  for (std::size_t i = 0; i < 4; ++i) {
    for (std::size_t j = i + 1; j < 4; ++j) {
      const double v = 0.5 * (p[i * 4 + j] + p[j * 4 + i]);
      p[i * 4 + j] = v;
      p[j * 4 + i] = v;
    }
  }
  for (std::size_t i = 0; i < 4; ++i) {
    if (p[i * 4 + i] < 0.0) p[i * 4 + i] = 0.0;  // un arrondi ne doit jamais fabriquer une variance négative
  }
}

// exp(-rate*dt) SANS libm : sous-pas de Padé (1,1), puis élévation au carré répétée. Erreur relative < 2e-4 pour rate*dt <= 5.
inline double decay_factor(double rate_per_s, double dt_s) {
  const double x = rate_per_s * dt_s;
  if (!(x > 0.0)) return 1.0;
  if (x > 50.0) return 0.0;  // e^-50 ~ 2e-22 : nul à la précision de l'état ; protège le sous-pas d'une entrée infinie (inf/inf = NaN)
  double h = x;
  int squarings = 0;
  while (h > 0.015625 && squarings < 20) {
    h *= 0.5;
    ++squarings;
  }
  double f = (1.0 - 0.5 * h) / (1.0 + 0.5 * h);
  for (int i = 0; i < squarings; ++i) f *= f;
  return f;
}

inline std::int32_t saturating_i32(double v) {
  if (!(v > -2147483648.0)) return INT32_MIN;
  if (!(v < 2147483647.0)) return INT32_MAX;
  return static_cast<std::int32_t>(v);
}

inline TimeNs sat_sub(TimeNs a, TimeNs b) {
  if (b > 0 && a < INT64_MIN + b) return INT64_MIN;
  if (b < 0 && a > INT64_MAX + b) return INT64_MAX;
  return a - b;
}

}  // namespace detail

// État d'une piste : moyenne et covariance (x, y, vx, vy) à l'instant du filtre ; z est maintenu (non filtré).
struct KalmanState {
  detail::Vec4 x{};
  detail::Mat4 P{};
  double z = 0.0;
};

struct Gauss2 {
  double x = 0.0;
  double y = 0.0;
  double cxx = 0.0;
  double cxy = 0.0;
  double cyy = 0.0;
};

inline Gauss2 position_of(const KalmanState& s) { return {s.x[0], s.x[1], s.P[0], s.P[1], s.P[5]}; }

// Mesure de position (2D) et sa covariance 2x2.
struct Measurement {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double rxx = 1e-4;
  double rxy = 0.0;
  double ryy = 1e-4;
};

inline KalmanState init_state(const Measurement& m, double velocity_sd) {
  KalmanState s;
  s.x = {m.x, m.y, 0.0, 0.0};
  s.P = {};
  s.P[0] = m.rxx;
  s.P[1] = m.rxy;
  s.P[4] = m.rxy;
  s.P[5] = m.ryy;
  s.P[10] = velocity_sd * velocity_sd;
  s.P[15] = velocity_sd * velocity_sd;
  s.z = m.z;
  return s;
}

// Construit un état à partir d'une position, d'un écart-type de position et d'une vitesse (la simulation n'a pas de filtre : elle
// part de la copie du monde, SIM-01).
inline KalmanState state_from_gaussian(double x, double y, double z, double sd_pos, double vx, double vy, double sd_vel) {
  Measurement m;
  m.x = x;
  m.y = y;
  m.z = z;
  m.rxx = sd_pos * sd_pos;
  m.ryy = sd_pos * sd_pos;
  KalmanState s = init_state(m, sd_vel);
  s.x[2] = vx;
  s.x[3] = vy;
  return s;
}

// Bruit de processus d'un modèle à accélération blanche (matrice 4x4 pour un pas dt).
inline detail::Mat4 process_noise_cv(double accel_sd, double dt) {
  const double q = accel_sd * accel_sd;
  const double q_pp = q * dt * dt * dt / 3.0;
  const double q_pv = q * dt * dt / 2.0;
  const double q_vv = q * dt;
  detail::Mat4 Q{};
  Q[0] = q_pp;
  Q[5] = q_pp;
  Q[2] = q_pv;
  Q[8] = q_pv;
  Q[7] = q_pv;
  Q[13] = q_pv;
  Q[10] = q_vv;
  Q[15] = q_vv;
  return Q;
}

// Propage l'état avec une matrice de transition F et un bruit Q.
inline void propagate_with(KalmanState& s, const detail::Mat4& F, const detail::Mat4& Q) {
  detail::Vec4 nx{};
  for (std::size_t i = 0; i < 4; ++i) {
    double v = 0.0;
    for (std::size_t k = 0; k < 4; ++k) v += F[i * 4 + k] * s.x[k];
    nx[i] = v;
  }
  s.x = nx;
  detail::Mat4 p = detail::mul(detail::mul(F, s.P), detail::transpose(F));
  for (std::size_t i = 0; i < 16; ++i) p[i] += Q[i];
  detail::symmetrize(p);
  s.P = p;
}

// Étape de prédiction du FILTRE (toujours à vitesse constante) sur dt secondes.
inline void propagate_cv(KalmanState& s, double accel_sd, double dt) {
  if (!(dt > 0.0)) return;
  detail::Mat4 F = detail::identity4();
  F[2] = dt;
  F[7] = dt;
  propagate_with(s, F, process_noise_cv(accel_sd, dt));
}

// PRÉDICTION d'un état sur dt secondes selon le modèle choisi (MON-10 : modèle configurable). Retourne un nouvel état.
inline KalmanState predict_state(const KalmanState& s, const MotionParams& mp, double dt) {
  KalmanState out = s;
  if (!(dt > 0.0)) return out;
  switch (mp.kind) {
    case MotionKind::cv:
      propagate_cv(out, mp.accel_sd, dt);
      break;
    case MotionKind::damped_cv: {
      const double a = detail::decay_factor(mp.damping_per_s, dt);
      const double g = mp.damping_per_s > 1e-9 ? (1.0 - a) / mp.damping_per_s : dt;
      detail::Mat4 F = detail::identity4();
      F[2] = g;
      F[7] = g;
      F[10] = a;
      F[15] = a;
      propagate_with(out, F, process_noise_cv(mp.accel_sd, dt));
      break;
    }
    case MotionKind::stationary: {
      detail::Mat4 F{};
      F[0] = 1.0;
      F[5] = 1.0;
      detail::Mat4 Q{};
      const double w = mp.static_walk_sd * mp.static_walk_sd * dt;
      Q[0] = w;
      Q[5] = w;
      propagate_with(out, F, Q);
      break;
    }
  }
  return out;
}

struct UpdateResult {
  bool accepted = false;
  double nis = 0.0;     // innovation normalisée (khi-deux à 2 degrés de liberté si le filtre est cohérent)
  bool degenerate = false;
};

// Mise à jour de Kalman avec la forme de Joseph (stable). `gate` : seuil de NIS au-delà duquel la mesure est une aberration.
inline UpdateResult kalman_update(KalmanState& s, const Measurement& m, double gate) {
  UpdateResult r;
  const double yx = m.x - s.x[0];
  const double yy = m.y - s.x[1];
  const double sxx = s.P[0] + m.rxx;
  const double sxy = s.P[1] + m.rxy;
  const double syy = s.P[5] + m.ryy;
  const double det = sxx * syy - sxy * sxy;
  if (!(det > 1e-18) || !(sxx > 0.0) || !(syy > 0.0)) {
    r.degenerate = true;
    return r;
  }
  r.nis = (yx * (syy * yx - sxy * yy) + yy * (sxx * yy - sxy * yx)) / det;
  if (!(r.nis <= gate)) return r;  // aberration (ou valeur non finie) : on ne corrige pas l'état
  double K[4][2];
  for (std::size_t i = 0; i < 4; ++i) {
    const double p0 = s.P[i * 4 + 0];
    const double p1 = s.P[i * 4 + 1];
    K[i][0] = (p0 * syy - p1 * sxy) / det;
    K[i][1] = (p1 * sxx - p0 * sxy) / det;
  }
  for (std::size_t i = 0; i < 4; ++i) s.x[i] += K[i][0] * yx + K[i][1] * yy;
  detail::Mat4 A = detail::identity4();  // I - K H
  for (std::size_t i = 0; i < 4; ++i) {
    A[i * 4 + 0] -= K[i][0];
    A[i * 4 + 1] -= K[i][1];
  }
  detail::Mat4 p = detail::mul(detail::mul(A, s.P), detail::transpose(A));
  for (std::size_t i = 0; i < 4; ++i) {  // + K R K^T
    for (std::size_t j = 0; j < 4; ++j) {
      p[i * 4 + j] += K[i][0] * (m.rxx * K[j][0] + m.rxy * K[j][1]) + K[i][1] * (m.rxy * K[j][0] + m.ryy * K[j][1]);
    }
  }
  detail::symmetrize(p);
  s.P = p;
  s.z = m.z;
  r.accepted = true;
  return r;
}

// NIS d'une erreur de position `e` contre une covariance prédite C et le bruit de mesure R (khi-deux à 2 ddl : 2 attendu).
inline double nis_of(double ex, double ey, const Gauss2& c, const Measurement& m) {
  const double sxx = c.cxx + m.rxx;
  const double sxy = c.cxy + m.rxy;
  const double syy = c.cyy + m.ryy;
  const double det = sxx * syy - sxy * sxy;
  if (!(det > 1e-18)) return 1e9;
  return (ex * (syy * ex - sxy * ey) + ey * (sxx * ey - sxy * ex)) / det;
}

// surprise (permille) = clamp((nis - 2) / (13,8 - 2) * 1000, 0, 1000) : 0 = erreur conforme à l'incertitude annoncée, 1000 = au-delà du
// quantile 99,9 % du khi-deux à 2 ddl. Une valeur non finie compte comme surprise maximale.
inline std::int32_t surprise_permille(double nis) {
  if (!(nis == nis)) return 1000;
  const double v = (nis - 2.0) / (13.8 - 2.0) * 1000.0;
  if (!(v > 0.0)) return 0;
  if (!(v < 1000.0)) return 1000;
  return static_cast<std::int32_t>(v);
}

// ---------------------------------------------------------------- configuration

struct TemporalConfig {
  std::vector<std::int32_t> horizons_ms{1000, 2000, 3000, 5000};  // MON-10 : 1 à 5 s
  std::string model = "cv";                                       // "cv" | "damped_cv" | "static"
  double accel_sd = 0.5;               // m/s² : bruit de processus du filtre ET du modèle « cv » (à calibrer sur des marches réelles, P4)
  double damping_per_s = 0.5;
  double static_walk_sd = 0.3;
  double init_velocity_sd = 1.0;       // m/s : incertitude initiale sur la vitesse d'une piste nouvelle
  double max_meas_sd_m = 10.0;         // mesure plus incertaine : plafonnée (presque sans information)
  double min_meas_sd_m = 0.01;         // plancher : une variance nulle rendrait le filtre trop sûr de lui
  double gate_nis = 25.0;              // au-delà : aberration (quantile 99,999 % du khi-deux à 2 ddl ≈ 23)
  std::int32_t max_consecutive_outliers = 3;  // puis la piste est réinitialisée sur la mesure (identifiant réutilisé, téléportation)
  std::int32_t min_updates = 3;        // mesures avant de prédire
  double dynamic_enter_mps = 0.20;     // hystérésis « dynamique » : on entre au-dessus de 0,20 m/s, on sort sous 0,10 m/s
  double dynamic_exit_mps = 0.10;
  std::size_t max_tracks = 16;         // pistes prédites par tick (budget PRF-03) : les plus rapides d'abord
  std::size_t max_tracked = 256;       // pistes suivies
  std::int64_t track_ttl_ms = 10'000;
  std::int64_t stale_publish_ms = 1500;  // une piste muette depuis plus longtemps n'est plus prédite
  std::int32_t match_tolerance_ms = 150;  // la première observation à (émission + horizon) ou après, au plus tard + cette durée, évalue la prédiction
  std::int32_t eval_every_n_ticks = 5;    // une émission sur n est suivie d'une évaluation (volume des PredictionError)
  std::size_t max_pending_per_track = 128;
  std::int32_t calibration_period_ticks = 50;
  std::int32_t prediction_validity_ms = 500;
  bool report_resources = true;
  std::int32_t budget_millicores = 50;  // budget déclaré (PRF-03) : valeur initiale à calibrer par profilage
};

// Retourne un texte d'erreur, vide si la configuration est cohérente.
inline std::string validate(const TemporalConfig& c) {
  if (c.horizons_ms.empty() || c.horizons_ms.size() > 8) return "horizons : de 1 à 8 valeurs";
  for (std::size_t i = 0; i < c.horizons_ms.size(); ++i) {
    if (c.horizons_ms[i] < 1000 || c.horizons_ms[i] > 5000) return "horizon hors de [1000, 5000] ms (MON-10)";
    if (i > 0 && c.horizons_ms[i] <= c.horizons_ms[i - 1]) return "horizons strictement croissants";
  }
  if (!motion_from_name(c.model)) return "modèle inconnu (cv, damped_cv ou static)";
  const auto ok = [](double v, double lo, double hi) { return v >= lo && v <= hi; };  // faux pour NaN
  if (!ok(c.accel_sd, 1e-6, 10.0)) return "accel_sd hors de [1e-6, 10]";
  if (!ok(c.damping_per_s, 0.0, 5.0)) return "damping_per_s hors de [0, 5]";
  if (!ok(c.static_walk_sd, 1e-6, 5.0)) return "static_walk_sd hors de [1e-6, 5]";
  if (!ok(c.init_velocity_sd, 1e-3, 10.0)) return "init_velocity_sd hors de [1e-3, 10]";
  if (!ok(c.min_meas_sd_m, 1e-4, 1.0) || !ok(c.max_meas_sd_m, 0.1, 100.0) || c.min_meas_sd_m >= c.max_meas_sd_m) return "écarts-types de mesure incohérents";
  if (!ok(c.gate_nis, 6.0, 100.0)) return "gate_nis hors de [6, 100]";
  if (c.max_consecutive_outliers < 1 || c.max_consecutive_outliers > 50) return "max_consecutive_outliers hors de [1, 50]";
  if (c.min_updates < 2 || c.min_updates > 100) return "min_updates hors de [2, 100]";
  if (!ok(c.dynamic_exit_mps, 0.0, 5.0) || !ok(c.dynamic_enter_mps, 0.0, 5.0) || c.dynamic_exit_mps > c.dynamic_enter_mps) return "seuils de vitesse incohérents";
  if (c.max_tracks == 0 || c.max_tracks > 256 || c.max_tracked == 0 || c.max_tracked > 4096) return "plafonds de pistes hors bornes";
  if (c.track_ttl_ms < 500 || c.track_ttl_ms > 60'000) return "track_ttl_ms hors de [500, 60000]";
  if (c.stale_publish_ms < 100 || c.stale_publish_ms > c.track_ttl_ms) return "stale_publish_ms hors de [100, track_ttl_ms]";
  if (c.match_tolerance_ms < 10 || c.match_tolerance_ms > 500) return "match_tolerance_ms hors de [10, 500]";
  if (c.eval_every_n_ticks < 1 || c.eval_every_n_ticks > 100) return "eval_every_n_ticks hors de [1, 100]";
  if (c.max_pending_per_track == 0 || c.max_pending_per_track > 4096) return "max_pending_per_track hors de [1, 4096]";
  // Cohérence : la file doit couvrir le plus long horizon au rythme d'évaluation. Trop petite, elle serait vidée avant que la moindre
  // observation puisse juger la prédiction, et la boucle d'erreur (SIM-05) ne produirait plus rien, sans autre signe que pending_dropped.
  if (static_cast<std::int64_t>(c.max_pending_per_track) * c.eval_every_n_ticks * kNominalTickMs < static_cast<std::int64_t>(c.horizons_ms.back()) + c.match_tolerance_ms) {
    return "max_pending_per_track trop petit pour couvrir le plus long horizon au rythme d'évaluation (SIM-05)";
  }
  if (c.calibration_period_ticks < 1 || c.calibration_period_ticks > 100'000) return "calibration_period_ticks hors de [1, 100000]";
  if (c.prediction_validity_ms < 0) return "prediction_validity_ms négatif";
  if (c.budget_millicores < 0) return "budget_millicores négatif";
  return {};
}

inline MotionParams motion_params_of(const TemporalConfig& c) {
  MotionParams mp;
  mp.kind = motion_from_name(c.model).value_or(MotionKind::cv);
  mp.accel_sd = c.accel_sd;
  mp.damping_per_s = c.damping_per_s;
  mp.static_walk_sd = c.static_walk_sd;
  return mp;
}

// ---------------------------------------------------------------- composant

// Coûts de référence (unités de calcul, 1 unité = 1 µs sur le calculateur de référence) : VALEURS INITIALES À CALIBRER par profilage (PRF-03).
inline constexpr std::int64_t kUpdateUnits = 30;
inline constexpr std::int64_t kPredictUnitsPerHorizon = 6;
inline constexpr std::int64_t kEvalUnits = 15;

struct TemporalStats {
  std::uint64_t observations = 0;       // observations traitées (mises à jour tentées)
  std::uint64_t stale = 0;              // mesures plus anciennes que la dernière de la piste : ignorées
  std::uint64_t nonfinite = 0;          // position ou covariance non finie : ignorée
  std::uint64_t decode_errors = 0;
  std::uint64_t outliers = 0;           // rejetées par le gate de NIS
  std::uint64_t degenerate = 0;         // covariance d'innovation dégénérée
  std::uint64_t resets_outlier = 0;     // pistes réinitialisées après trop d'aberrations consécutives
  std::uint64_t resets_gap = 0;         // pistes réinitialisées après un trou plus long que le TTL
  std::uint64_t tracks_evicted = 0;
  std::uint64_t tracks_purged = 0;      // pistes purgées par le TTL
  std::uint64_t predictions_published = 0;
  std::uint64_t skipped_over_cap = 0;   // pistes dynamiques non prédites ce tick (budget)
  std::uint64_t errors_published = 0;
  std::uint64_t unmatched = 0;          // horizons que personne n'a observés dans la fenêtre
  std::uint64_t pending_dropped = 0;
};

class TemporalNode {
 public:
  // Lève std::invalid_argument si la configuration est incohérente (erreur de programmation détectée au démarrage).
  TemporalNode(platform::Bus& bus, const platform::Clock& clock, TemporalConfig cfg = TemporalConfig{})
      : clock_(clock),
        cfg_((check(cfg), std::move(cfg))),
        mp_(motion_params_of(cfg_)),
        pred_out_(bus, clock, p3::topics::kSrcPredictions, p3::topics::kPredictions),
        err_out_(bus, clock, p3::topics::kSrcPredictionErrors, p3::topics::kPredictionErrors),
        cal_out_(bus, clock, p3::topics::kSrcCalibration, p3::topics::kPredictorCalibration),
        res_out_(bus, clock, "temporal/resources", p3::topics::kResourceReports),
        calib_(cfg_.horizons_ms.size()),
        inbox_([this](Inbound& m) { handle(m); }) {
    const auto post = [this](std::string_view topic, const platform::MessagePtr& m) { inbox_.post(Inbound{std::string(topic), m}); };
    subs_.push_back(bus.subscribe(executive::topics::kTick, post));
    subs_.push_back(bus.subscribe(executive::topics::kObservations, post));
  }
  TemporalNode(const TemporalNode&) = delete;
  TemporalNode& operator=(const TemporalNode&) = delete;

  const TemporalConfig& config() const { return cfg_; }
  const TemporalStats& stats() const { return stats_; }
  std::size_t tracks() const { return tracks_.size(); }
  std::size_t pending() const {
    std::size_t n = 0;
    for (const auto& kv : pending_) n += kv.second.size();
    return n;
  }
  // État filtré d'une piste (nullptr si inconnue) : lecture seule, pour les tests et pour la simulation.
  const KalmanState* state_of(std::uint64_t track_id) const {
    const auto it = tracks_.find(track_id);
    return it == tracks_.end() ? nullptr : &it->second.s;
  }
  bool is_dynamic(std::uint64_t track_id) const {
    const auto it = tracks_.find(track_id);
    return it != tracks_.end() && it->second.dynamic;
  }
  std::int64_t units_last_tick() const { return units_last_tick_; }
  // Refus de données imaginées ou venues d'une source d'imagination (SIM-02, défense en profondeur) : une piste n'existe que si elle a été observée.
  const platform::ProvenanceGate& gate() const { return gate_; }

 private:
  struct Track {
    KalmanState s;
    TimeNs t_state = 0;
    std::uint32_t updates = 0;
    std::uint32_t consecutive_outliers = 0;
    bool dynamic = false;
    std::uint64_t last_obs_msg = 0;
  };
  struct PendingSet {
    std::uint64_t prediction_id = 0;
    std::uint64_t msg_id = 0;
    TimeNs issued_ns = 0;
    KalmanState state;   // état du filtre au moment de l'émission, à l'instant t_state
    TimeNs t_state = 0;
    std::uint32_t mask = 0;  // horizons pas encore évalués
  };
  struct Calib {
    std::uint32_t n = 0;
    std::uint32_t published_n = 0;
    double sum_err = 0.0;
    double sum_sq = 0.0;
    double sum_surprise = 0.0;
  };

  static void check(const TemporalConfig& c) {
    const std::string err = validate(c);
    if (!err.empty()) throw std::invalid_argument("TemporalConfig invalide : " + err);
  }

  void handle(Inbound& in) {
    const platform::Message& m = *in.msg;
    if (in.topic == executive::topics::kTick) {
      on_tick(m);
    } else if (in.topic == executive::topics::kObservations) {
      if (gate_.admit(m, in.topic) != platform::AdmitVerdict::admitted) return;  // compté par la barrière ; ni piste, ni prédiction
      on_observation(m);
    }
  }

  bool measurement_of(const idl::Observation& o, Measurement& out) const {
    const auto& p = o.pose.position_m;
    const auto& c = o.pose.covariance_6x6;
    const double vals[] = {p[0], p[1], p[2], c[0], c[1], c[6], c[7]};
    for (const double v : vals) {
      if (!std::isfinite(v)) return false;
    }
    const double lo = cfg_.min_meas_sd_m * cfg_.min_meas_sd_m;
    const double hi = cfg_.max_meas_sd_m * cfg_.max_meas_sd_m;
    out.x = p[0];
    out.y = p[1];
    out.z = p[2];
    out.rxx = std::clamp(c[0], lo, hi);
    out.ryy = std::clamp(c[7], lo, hi);
    const double cross = 0.5 * (c[1] + c[6]);
    const double lim = 0.99 * std::sqrt(out.rxx * out.ryy);  // une covariance valide a |rxy| < sqrt(rxx*ryy)
    out.rxy = std::clamp(cross, -lim, lim);
    return true;
  }

  void on_observation(const platform::Message& m) {
    const auto o = executive::decode<idl::Observation>(m);
    if (!o) {
      ++stats_.decode_errors;
      return;
    }
    Measurement meas;
    if (!measurement_of(*o, meas)) {
      ++stats_.nonfinite;
      return;
    }
    const TimeNs tc = m.env.capture_time_ns;
    ++stats_.observations;
    auto it = tracks_.find(o->track_id);
    if (it == tracks_.end()) {
      if (tracks_.size() >= cfg_.max_tracked) evict_one();
      Track t;
      t.s = init_state(meas, cfg_.init_velocity_sd);
      t.t_state = tc;
      t.updates = 1;
      t.last_obs_msg = m.env.msg_id;
      tracks_.emplace(o->track_id, std::move(t));
      units_tick_ += kUpdateUnits;
      return;
    }
    Track& t = it->second;
    if (tc < t.t_state) {
      ++stats_.stale;  // mesure hors séquence : on ne remonte pas le temps du filtre
      return;
    }
    const double dt = static_cast<double>(detail::sat_sub(tc, t.t_state)) * 1e-9;
    if (dt > static_cast<double>(cfg_.track_ttl_ms) * 1e-3) {  // trou plus long que le TTL : on repart de zéro
      ++stats_.resets_gap;
      drop_pending(o->track_id);
      reinit(t, meas, tc, m.env.msg_id);
      units_tick_ += kUpdateUnits;
      return;
    }
    evaluate_pending(o->track_id, meas, tc, m.env.msg_id);
    propagate_cv(t.s, cfg_.accel_sd, dt);
    t.t_state = tc;
    const UpdateResult r = kalman_update(t.s, meas, cfg_.gate_nis);
    units_tick_ += kUpdateUnits;
    if (r.degenerate) {
      ++stats_.degenerate;
      return;
    }
    if (!r.accepted) {
      ++stats_.outliers;
      if (++t.consecutive_outliers >= static_cast<std::uint32_t>(cfg_.max_consecutive_outliers)) {
        ++stats_.resets_outlier;
        drop_pending(o->track_id);
        reinit(t, meas, tc, m.env.msg_id);
      }
      return;
    }
    t.consecutive_outliers = 0;
    ++t.updates;
    t.last_obs_msg = m.env.msg_id;
    const double speed = std::sqrt(t.s.x[2] * t.s.x[2] + t.s.x[3] * t.s.x[3]);
    if (t.updates >= static_cast<std::uint32_t>(cfg_.min_updates)) {
      if (!t.dynamic && speed >= cfg_.dynamic_enter_mps) t.dynamic = true;
      if (t.dynamic && speed < cfg_.dynamic_exit_mps) t.dynamic = false;
    }
  }

  void reinit(Track& t, const Measurement& meas, TimeNs tc, std::uint64_t msg_id) {
    t.s = init_state(meas, cfg_.init_velocity_sd);
    t.t_state = tc;
    t.updates = 1;
    t.consecutive_outliers = 0;
    t.dynamic = false;
    t.last_obs_msg = msg_id;
  }

  void evict_one() {
    auto oldest = tracks_.begin();
    for (auto it = tracks_.begin(); it != tracks_.end(); ++it) {
      if (it->second.t_state < oldest->second.t_state) oldest = it;
    }
    if (oldest != tracks_.end()) {
      drop_pending(oldest->first);
      tracks_.erase(oldest);
      ++stats_.tracks_evicted;
    }
  }

  void drop_pending(std::uint64_t track_id) { pending_.erase(track_id); }

  // SIM-05 : la première observation à (émission + horizon) ou après, au plus tard + tolérance, mesure l'erreur de la prédiction correspondante.
  // Jamais AVANT l'horizon : évaluer sur une observation antérieure raccourcirait systématiquement l'horizon mesuré (de 100 à 150 ms avec une
  // tolérance de 150 ms, soit 13 % à 1 s). La prédiction est re-propagée à l'instant exact de l'observation, et PredictionError porte issued_ns et
  // evaluated_ns : l'horizon effectif (evaluated_ns - issued_ns) est toujours déclaré, et il excède l'horizon nominal d'au plus la tolérance.
  void evaluate_pending(std::uint64_t track_id, const Measurement& meas, TimeNs tc, std::uint64_t obs_msg) {
    const auto pit = pending_.find(track_id);
    if (pit == pending_.end()) return;
    std::deque<PendingSet>& q = pit->second;
    const TimeNs tol = static_cast<TimeNs>(cfg_.match_tolerance_ms) * kMs;
    const TimeNs h_min = static_cast<TimeNs>(cfg_.horizons_ms.front()) * kMs;
    for (auto it = q.begin(); it != q.end();) {
      PendingSet& ps = *it;
      if (ps.issued_ns + h_min > tc) break;  // les suivants sont plus récents : aucun horizon n'est encore atteint
      for (std::size_t i = 0; i < cfg_.horizons_ms.size(); ++i) {
        const std::uint32_t bit = 1U << i;
        if ((ps.mask & bit) == 0) continue;
        const TimeNs target = ps.issued_ns + static_cast<TimeNs>(cfg_.horizons_ms[i]) * kMs;
        if (tc < target) continue;  // trop tôt : l'horizon n'est pas atteint, une observation plus tardive l'évaluera
        ps.mask &= ~bit;
        if (tc > target + tol) {
          ++stats_.unmatched;  // fenêtre manquée : personne n'a observé la piste au bon moment
          continue;
        }
        publish_error(track_id, ps, i, meas, tc, obs_msg);
      }
      if (ps.mask == 0) {
        it = q.erase(it);
      } else {
        ++it;
      }
    }
    if (q.empty()) pending_.erase(pit);
  }

  void publish_error(std::uint64_t track_id, const PendingSet& ps, std::size_t hi, const Measurement& meas, TimeNs tc, std::uint64_t obs_msg) {
    const double dt = static_cast<double>(detail::sat_sub(tc, ps.t_state)) * 1e-9;
    const KalmanState pred = predict_state(ps.state, mp_, dt);
    const Gauss2 g = position_of(pred);
    const double ex = meas.x - g.x;
    const double ey = meas.y - g.y;
    idl::PredictionError e;
    e.prediction_id = ps.prediction_id;
    e.track_id = track_id;
    e.model = cfg_.model;
    e.horizon_ms = cfg_.horizons_ms[hi];
    e.issued_ns = ps.issued_ns;
    e.evaluated_ns = tc;
    e.error_m = std::sqrt(ex * ex + ey * ey);
    e.predicted_sd_m = std::sqrt(std::max(0.0, 0.5 * (g.cxx + g.cyy)));
    e.nis = nis_of(ex, ey, g, meas);
    e.surprise_permille = surprise_permille(e.nis);
    if (!std::isfinite(e.error_m) || !std::isfinite(e.predicted_sd_m) || !std::isfinite(e.nis)) return;  // jamais de sortie non finie
    Calib& c = calib_[hi];
    ++c.n;
    c.sum_err += e.error_m;
    c.sum_sq += e.error_m * e.error_m;
    c.sum_surprise += static_cast<double>(e.surprise_permille);
    err_out_.send(e, tc, {ps.msg_id, obs_msg}, 0, idl::Provenance::inferred);
    ++stats_.errors_published;
    units_tick_ += kEvalUnits;
  }

  void on_tick(const platform::Message& m) {
    const TimeNs now = clock_.now_ns();
    ++ticks_;
    units_last_tick_ = 0;
    const TimeNs ttl = cfg_.track_ttl_ms * kMs;
    for (auto it = tracks_.begin(); it != tracks_.end();) {  // purge (TTL) : une piste muette n'est plus ni suivie ni évaluée
      if (detail::sat_sub(now, it->second.t_state) > ttl) {
        drop_pending(it->first);
        it = tracks_.erase(it);
        ++stats_.tracks_purged;
      } else {
        ++it;
      }
    }
    expire_pending(now);

    struct Cand {
      std::uint64_t id;
      double speed;
    };
    std::vector<Cand> cands;
    const TimeNs stale = cfg_.stale_publish_ms * kMs;
    for (const auto& [id, t] : tracks_) {
      if (!t.dynamic || t.updates < static_cast<std::uint32_t>(cfg_.min_updates) || detail::sat_sub(now, t.t_state) > stale) continue;
      cands.push_back({id, std::sqrt(t.s.x[2] * t.s.x[2] + t.s.x[3] * t.s.x[3])});
    }
    std::sort(cands.begin(), cands.end(), [](const Cand& a, const Cand& b) { return a.speed != b.speed ? a.speed > b.speed : a.id < b.id; });
    if (cands.size() > cfg_.max_tracks) {
      stats_.skipped_over_cap += cands.size() - cfg_.max_tracks;
      cands.resize(cfg_.max_tracks);
    }
    for (const Cand& c : cands) publish_prediction(c.id, tracks_.at(c.id), now, m.env.msg_id);

    if (ticks_ % static_cast<std::uint64_t>(cfg_.calibration_period_ticks) == 0) publish_calibration(now);
    if (cfg_.report_resources) {
      const auto seq = executive::decode<idl::Tick>(m);
      idl::ResourceReport r;
      r.component = "world/temporal";
      r.cls = idl::LoadClass::cognition_core;
      r.used_millicores = static_cast<std::int32_t>(std::min<std::int64_t>((units_tick_ + 99) / 100, INT32_MAX));
      r.budget_millicores = cfg_.budget_millicores;
      r.backlog_ms = 0;
      r.tick_seq = seq ? seq->sequence : ticks_;
      res_out_.send(r, now, {m.env.msg_id});
    }
    units_last_tick_ = units_tick_;
    units_tick_ = 0;
  }

  // Les fenêtres dont la dernière observation possible est passée sont comptées « sans observation » puis retirées.
  void expire_pending(TimeNs now) {
    const TimeNs tol = static_cast<TimeNs>(cfg_.match_tolerance_ms) * kMs;
    for (auto pit = pending_.begin(); pit != pending_.end();) {
      auto& q = pit->second;
      for (auto it = q.begin(); it != q.end();) {
        for (std::size_t i = 0; i < cfg_.horizons_ms.size(); ++i) {
          const std::uint32_t bit = 1U << i;
          if ((it->mask & bit) != 0 && now > it->issued_ns + static_cast<TimeNs>(cfg_.horizons_ms[i]) * kMs + tol) {
            it->mask &= ~bit;
            ++stats_.unmatched;
          }
        }
        it = it->mask == 0 ? q.erase(it) : it + 1;
      }
      pit = q.empty() ? pending_.erase(pit) : std::next(pit);
    }
  }

  void publish_prediction(std::uint64_t track_id, const Track& t, TimeNs now, std::uint64_t tick_msg) {
    const double dt0 = static_cast<double>(std::max<TimeNs>(0, detail::sat_sub(now, t.t_state))) * 1e-9;
    idl::PredictionSet ps;
    ps.prediction_id = ++next_prediction_id_;
    ps.track_id = track_id;
    ps.model = cfg_.model;
    ps.issued_ns = now;
    for (const std::int32_t h : cfg_.horizons_ms) {
      const KalmanState p = predict_state(t.s, mp_, dt0 + static_cast<double>(h) * 1e-3);
      idl::PredictionPoint pt;
      pt.horizon_ms = h;
      pt.position_m = {p.x[0], p.x[1], p.z};
      pt.cov_xx = p.P[0];
      pt.cov_xy = p.P[1];
      pt.cov_yy = p.P[5];
      ps.points.push_back(pt);
    }
    const platform::MessagePtr sent = pred_out_.send(ps, now, {tick_msg, t.last_obs_msg}, static_cast<std::uint32_t>(cfg_.prediction_validity_ms), idl::Provenance::inferred);
    ++stats_.predictions_published;
    units_tick_ += kPredictUnitsPerHorizon * static_cast<std::int64_t>(cfg_.horizons_ms.size());
    if (((ticks_ + track_id) % static_cast<std::uint64_t>(cfg_.eval_every_n_ticks)) == 0) {
      PendingSet pend;
      pend.prediction_id = ps.prediction_id;
      pend.msg_id = sent->env.msg_id;
      pend.issued_ns = now;
      pend.state = t.s;
      pend.t_state = t.t_state;
      pend.mask = (1U << cfg_.horizons_ms.size()) - 1U;
      std::deque<PendingSet>& q = pending_[track_id];
      if (q.size() >= cfg_.max_pending_per_track) {
        q.pop_front();
        ++stats_.pending_dropped;
      }
      q.push_back(std::move(pend));
    }
  }

  void publish_calibration(TimeNs now) {
    for (std::size_t i = 0; i < cfg_.horizons_ms.size(); ++i) {
      Calib& c = calib_[i];
      if (c.n == c.published_n) continue;  // rien de nouveau
      c.published_n = c.n;
      const double n = static_cast<double>(c.n);
      idl::PredictorCalibration pc;
      pc.model = cfg_.model;
      pc.horizon_ms = cfg_.horizons_ms[i];
      pc.samples = c.n;
      pc.mean_error_mm = detail::saturating_i32(c.sum_err / n * 1000.0 + 0.5);
      pc.rms_error_mm = detail::saturating_i32(std::sqrt(c.sum_sq / n) * 1000.0 + 0.5);
      pc.mean_surprise_permille = detail::saturating_i32(c.sum_surprise / n + 0.5);
      cal_out_.send(pc, now, {}, 0, idl::Provenance::inferred);
    }
  }

  const platform::Clock& clock_;
  TemporalConfig cfg_;
  MotionParams mp_;
  Out<idl::PredictionSet> pred_out_;
  Out<idl::PredictionError> err_out_;
  Out<idl::PredictorCalibration> cal_out_;
  Out<idl::ResourceReport> res_out_;
  std::map<std::uint64_t, Track> tracks_;
  std::map<std::uint64_t, std::deque<PendingSet>> pending_;
  std::vector<Calib> calib_;
  platform::ProvenanceGate gate_{platform::AdmitTarget::observed_state};
  TemporalStats stats_;
  std::uint64_t ticks_ = 0;
  std::uint64_t next_prediction_id_ = 0;
  std::int64_t units_tick_ = 0;
  std::int64_t units_last_tick_ = 0;
  Mailbox<Inbound> inbox_;
  std::vector<platform::Subscription> subs_;
};

}  // namespace acai::world
