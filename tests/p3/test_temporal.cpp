// Modèle temporel (MON-10, SIM-05) : prédiction à court terme (1 à 5 s) des entités dynamiques, AVEC incertitude, et mesure de l'erreur observée.
//   - fonctions pures : formes fermées du filtre de Kalman, des trois modèles de mouvement, du NIS et de la surprise ;
//   - configuration : validate() borne chaque paramètre, le constructeur refuse une configuration incohérente ;
//   - nœud de bus : pistes, hystérésis « dynamique », plafonds, trous, aberrations, entrées non finies ou imaginées, sorties autorisées ;
//   - boucle d'erreur (SIM-05) : l'erreur annoncée est celle qu'on observe, à l'horizon déclaré ; l'incertitude annoncée est CALIBRÉE
//     (NIS moyen ≈ 2 quand le modèle est juste, très supérieur quand il est faux) ;
//   - déterminisme : mêmes entrées, mêmes octets ; empreinte figée de l'arithmétique du filtre ; campagne aléatoire sans valeur non finie.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "../testing.hpp"
#include "acai/platform/integrity.hpp"
#include "acai/platform/prng.hpp"
#include "acai/sim/exec_world.hpp"
#include "acai/world/temporal_model.hpp"

using namespace acai;
using namespace acai::world;
using acai::executive::Out;
namespace et = acai::executive::topics;
namespace pt = acai::p3::topics;

namespace {

constexpr platform::TimeNs kSec = 1'000'000'000;
constexpr platform::TimeNs kStep = 100'000'000;  // un tick
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }
bool near_rel(double a, double b, double rel) { return std::fabs(a - b) <= rel * std::max({1.0, std::fabs(a), std::fabs(b)}); }

// Bruit gaussien SANS libm : Irwin-Hall(12) - 6 (variance 1). Portable, donc reproductible d'une plateforme à l'autre.
class Noise {
 public:
  explicit Noise(std::uint64_t seed) : rng_(seed) {}
  double uniform() { return static_cast<double>(rng_.next_u64() >> 11) * (1.0 / 9007199254740992.0); }  // [0, 1)
  double normal() {
    double s = 0.0;
    for (int i = 0; i < 12; ++i) s += uniform();
    return s - 6.0;
  }
  std::int64_t range(std::int64_t lo, std::int64_t hi) { return rng_.range(lo, hi); }

 private:
  platform::SplitMix64 rng_;
};

// Vérité terrain : modèle à accélération blanche DISCRÉTISÉ EXACTEMENT (la covariance du bruit par pas est celle de process_noise_cv).
struct Truth {
  double p[2]{0.0, 0.0};
  double v[2]{0.0, 0.0};
  void step(Noise& n, double accel_var, double dt) {
    const double a = accel_var * dt * dt * dt / 3.0;
    const double b = accel_var * dt * dt / 2.0;
    const double c = accel_var * dt;
    const double l11 = std::sqrt(a);
    const double l21 = b / l11;
    const double l22 = std::sqrt(c - l21 * l21);  // = sqrt(accel_var * dt / 4)
    for (int k = 0; k < 2; ++k) {
      const double n1 = n.normal();
      const double n2 = n.normal();
      p[k] += v[k] * dt + l11 * n1;
      v[k] += l21 * n1 + l22 * n2;
    }
  }
};

// État de test : même covariance [[pxx, pxv], [pxv, pvv]] sur chaque axe, axes indépendants (ordre de l'état : x, y, vx, vy).
KalmanState axis_state(double x, double y, double vx, double vy, double pxx, double pxv, double pvv) {
  KalmanState s;
  s.x = {x, y, vx, vy};
  s.P = {};
  s.P[0] = pxx;   // (x, x)
  s.P[2] = pxv;   // (x, vx)
  s.P[8] = pxv;   // (vx, x)
  s.P[10] = pvv;  // (vx, vx)
  s.P[5] = pxx;   // (y, y)
  s.P[7] = pxv;   // (y, vy)
  s.P[13] = pxv;  // (vy, y)
  s.P[15] = pvv;  // (vy, vy)
  return s;
}

idl::Observation observation(std::uint64_t track, double x, double y, double sd = 0.05) {
  idl::Observation o;
  o.track_id = track;
  o.class_probs = {{"person", 0.9F}};
  o.pose.position_m = {x, y, 0.0};
  o.pose.covariance_6x6[0] = sd * sd;
  o.pose.covariance_6x6[7] = sd * sd;
  o.quality = 0.9F;
  return o;
}

idl::Observation observation_xy(std::uint64_t track, double x, double y, double sdx, double sdy) {
  idl::Observation o = observation(track, x, y, 0.05);
  o.pose.covariance_6x6[0] = sdx * sdx;
  o.pose.covariance_6x6[7] = sdy * sdy;
  return o;
}

struct TemporalRig {
  platform::SimClock clock;
  platform::InMemoryBus bus;
  sim::Probe probe{bus};
  TemporalNode node;
  Out<idl::Tick> tick{bus, clock, "sched/tick", et::kTick};
  Out<idl::Observation> cam{bus, clock, "perception/camera", et::kObservations};
  std::uint64_t seq = 0;

  explicit TemporalRig(TemporalConfig cfg = TemporalConfig{}) : node(bus, clock, std::move(cfg)) { clock.advance_ns(100 * kSec); }

  void advance(std::int64_t ms = 100) { clock.advance_ns(ms * 1'000'000); }
  void tick_now() {
    idl::Tick t;
    t.sequence = ++seq;
    t.period_ns = kStep;
    tick.send(t, clock.now_ns());
  }
  platform::MessagePtr see(std::uint64_t track, double x, double y, double sd = 0.05) {
    return cam.send(observation(track, x, y, sd), clock.now_ns(), {}, 0, idl::Provenance::observed);
  }
  platform::MessagePtr see_xy(std::uint64_t track, double x, double y, double sdx, double sdy) {
    return cam.send(observation_xy(track, x, y, sdx, sdy), clock.now_ns(), {}, 0, idl::Provenance::observed);
  }
  platform::MessagePtr see_at(platform::TimeNs capture, std::uint64_t track, double x, double y, double sd = 0.05) {
    return cam.send(observation(track, x, y, sd), capture, {}, 0, idl::Provenance::observed);
  }
  // Marcheur rectiligne observé à chaque tick : la mesure du tick i (de 1 à n) est exactement sur la droite x = 0,1 i vx, y = 0,1 i vy.
  void walk_line(std::uint64_t track, double vx, double vy, int from_i, int to_i, double sd = 0.02) {
    for (int i = from_i; i <= to_i; ++i) {
      advance();
      see(track, 0.1 * i * vx, 0.1 * i * vy, sd);
      tick_now();
    }
  }
  std::vector<idl::PredictionSet> predictions() const { return probe.all<idl::PredictionSet>(pt::kPredictions); }
  std::vector<idl::PredictionError> errors() const { return probe.all<idl::PredictionError>(pt::kPredictionErrors); }
  std::vector<idl::PredictorCalibration> calibrations() const { return probe.all<idl::PredictorCalibration>(pt::kPredictorCalibration); }
  std::vector<idl::ResourceReport> reports() const { return probe.all<idl::ResourceReport>(pt::kResourceReports); }
};

void expect_config(const char* what, bool valid, const std::function<void(TemporalConfig&)>& mutate) {
  TemporalConfig c;
  mutate(c);
  const bool got = validate(c).empty();
  if (got != valid) std::fprintf(stderr, "  configuration « %s » : %s attendue\n", what, valid ? "valide" : "invalide");
  CHECK_EQ(got, valid);
}

// ---- statistiques de calibration

struct Summary {
  double mean_nis = 0.0;
  double coverage99 = 0.0;  // part des erreurs sous le quantile 99 % du khi-deux à 2 ddl (9,21)
  double mean_surprise = 0.0;
  std::size_t n = 0;
};

Summary summarize(const std::vector<idl::PredictionError>& errs, std::int32_t horizon_ms, platform::TimeNs from_ns) {
  Summary s;
  double sum_nis = 0.0, sum_sur = 0.0;
  std::size_t within = 0;
  for (const auto& e : errs) {
    if (e.evaluated_ns < from_ns || (horizon_ms != 0 && e.horizon_ms != horizon_ms)) continue;
    sum_nis += e.nis;
    sum_sur += e.surprise_permille;
    if (e.nis < 9.21) ++within;
    ++s.n;
  }
  if (s.n > 0) {
    const double n = static_cast<double>(s.n);
    s.mean_nis = sum_nis / n;
    s.mean_surprise = sum_sur / n;
    s.coverage99 = static_cast<double>(within) / n;
  }
  return s;
}

struct Campaign {
  std::vector<idl::PredictionError> errors;
  TemporalStats stats;
  platform::TimeNs burn_in_end = 0;  // les 10 premières secondes (convergence du filtre) ne comptent pas
};

// `walkers` marcheurs dont l'accélération vraie a la variance accel_sd² * truth_q_scale ; le nœud, lui, suppose accel_sd.
Campaign run_campaign(const std::string& model, double truth_q_scale, int walkers, int seconds, std::uint64_t seed, double meas_sd = 0.05) {
  TemporalConfig cfg;
  cfg.model = model;
  TemporalRig r(cfg);
  Noise n(seed);
  const double q_true = cfg.accel_sd * cfg.accel_sd * truth_q_scale;
  std::vector<Truth> truth(static_cast<std::size_t>(walkers));
  for (Truth& w : truth) {
    w.v[0] = n.normal();
    w.v[1] = n.normal();
  }
  const platform::TimeNs t0 = r.clock.now_ns();
  for (int i = 0; i < seconds * 10; ++i) {
    r.advance();
    for (std::size_t k = 0; k < truth.size(); ++k) {
      truth[k].step(n, q_true, 0.1);
      r.see(k + 1, truth[k].p[0] + meas_sd * n.normal(), truth[k].p[1] + meas_sd * n.normal(), meas_sd);
    }
    r.tick_now();
  }
  return {r.errors(), r.node.stats(), t0 + 10 * kSec};
}

// Empreinte FNV-1a des bits d'un double : l'arithmétique du filtre doit donner les mêmes octets partout.
void mix(std::uint64_t& h, double v) {
  std::uint64_t b = 0;
  std::memcpy(&b, &v, sizeof b);
  for (int i = 0; i < 8; ++i) {
    h ^= (b >> (8 * i)) & 0xFFU;
    h *= 1099511628211ULL;
  }
}

std::uint64_t filter_digest() {
  std::uint64_t h = 14695981039346656037ULL;
  Noise n(2024);
  for (const MotionKind kind : {MotionKind::cv, MotionKind::damped_cv, MotionKind::stationary}) {
    MotionParams mp;
    mp.kind = kind;
    mp.accel_sd = 0.6;
    mp.damping_per_s = 0.7;
    mp.static_walk_sd = 0.25;
    Truth w;
    w.v[0] = 1.1;
    w.v[1] = -0.4;
    Measurement first;
    first.x = 0.0;
    first.y = 0.0;
    first.rxx = first.ryy = 0.0025;
    KalmanState s = init_state(first, 1.0);
    for (int i = 0; i < 300; ++i) {
      w.step(n, 0.36, 0.1);
      propagate_cv(s, 0.6, 0.1);
      Measurement m;
      m.x = w.p[0] + 0.05 * n.normal();
      m.y = w.p[1] + 0.05 * n.normal();
      m.rxx = m.ryy = 0.0025;
      m.rxy = 0.0005;
      const UpdateResult r = kalman_update(s, m, 25.0);
      mix(h, r.nis);
      for (const double v : s.x) mix(h, v);
      for (const double v : s.P) mix(h, v);
      const KalmanState p = predict_state(s, mp, 1.0 + 0.5 * static_cast<double>(i % 9));
      for (const double v : p.x) mix(h, v);
      for (const double v : p.P) mix(h, v);
      mix(h, nis_of(m.x - p.x[0], m.y - p.x[1], position_of(p), m));
      mix(h, static_cast<double>(surprise_permille(r.nis)));
    }
  }
  for (int i = 1; i <= 500; ++i) mix(h, detail::decay_factor(0.01 * i, 1.0));
  return h;
}

}  // namespace

// ================================================================================================ fonctions pures : le filtre

ACAI_TEST(cv_propagation_matches_the_closed_form_of_the_white_noise_acceleration_model) {
  const double q_sd = 0.7;
  const double q = q_sd * q_sd;
  const std::size_t cross[] = {1, 3, 4, 6, 9, 11, 12, 14};  // couplages entre axes : toujours nuls
  for (const double dt : {0.05, 0.1, 0.5, 1.0, 2.5, 5.0}) {
    KalmanState s = axis_state(1.0, -2.0, 0.8, -0.3, 0.04, 0.01, 0.25);
    propagate_cv(s, q_sd, dt);
    const double pxx = 0.04 + 2.0 * dt * 0.01 + dt * dt * 0.25 + q * dt * dt * dt / 3.0;
    const double pxv = 0.01 + dt * 0.25 + q * dt * dt / 2.0;
    const double pvv = 0.25 + q * dt;
    CHECK(near(s.x[0], 1.0 + 0.8 * dt, 1e-12));
    CHECK(near(s.x[1], -2.0 - 0.3 * dt, 1e-12));
    CHECK_EQ(s.x[2], 0.8);  // vitesse constante : exactement
    CHECK_EQ(s.x[3], -0.3);
    for (const std::size_t i : {0U, 5U}) CHECK(near_rel(s.P[i], pxx, 1e-12));
    for (const std::size_t i : {2U, 8U, 7U, 13U}) CHECK(near_rel(s.P[i], pxv, 1e-12));
    for (const std::size_t i : {10U, 15U}) CHECK(near_rel(s.P[i], pvv, 1e-12));
    for (const std::size_t i : cross) CHECK_EQ(s.P[i], 0.0);
  }
}

ACAI_TEST(cv_propagation_composes_in_time_which_pins_down_the_process_noise_coefficients) {
  // Chapman-Kolmogorov : Q(a + b) = F(b) Q(a) F(b)^T + Q(b) n'est vrai que pour les coefficients dt^3/3, dt^2/2 et dt.
  const KalmanState s0 = axis_state(0.0, 0.0, 1.0, 0.5, 0.02, 0.0, 1.0);
  for (const double a : {0.1, 0.3, 0.9}) {
    for (const double b : {0.1, 0.7, 2.0}) {
      KalmanState two = s0;
      propagate_cv(two, 0.6, a);
      propagate_cv(two, 0.6, b);
      KalmanState one = s0;
      propagate_cv(one, 0.6, a + b);
      for (std::size_t i = 0; i < 4; ++i) CHECK(near_rel(two.x[i], one.x[i], 1e-12));
      for (std::size_t i = 0; i < 16; ++i) CHECK(near_rel(two.P[i], one.P[i], 1e-11));
    }
  }
}

ACAI_TEST(decay_factor_matches_exp_without_libm_and_is_safe_for_extreme_inputs) {
  double prev = 1.0;
  for (int i = 1; i <= 500; ++i) {  // x = rate * dt de 0,01 à 5
    const double x = 0.01 * i;
    const double f = detail::decay_factor(x, 1.0);
    CHECK(std::fabs(f - std::exp(-x)) <= 2e-4 * std::exp(-x));  // erreur relative documentée : < 2e-4 jusqu'à 5
    CHECK(f < prev);                                              // strictement décroissante
    CHECK(f > 0.0);
    prev = f;
  }
  for (const double x : {5.5, 8.0, 12.0, 20.0, 35.0, 50.0}) CHECK(std::fabs(detail::decay_factor(x, 1.0) - std::exp(-x)) <= 1e-6);
  CHECK_EQ(detail::decay_factor(0.0, 3.0), 1.0);   // pas d'amortissement
  CHECK_EQ(detail::decay_factor(2.0, 0.0), 1.0);   // pas de temps écoulé
  CHECK_EQ(detail::decay_factor(-1.0, 1.0), 1.0);  // entrée absurde : pas d'amortissement
  CHECK_EQ(detail::decay_factor(kNaN, 1.0), 1.0);
  CHECK_EQ(detail::decay_factor(1.0, kNaN), 1.0);
  for (const double x : {60.0, 1e3, 1e9, 1e300, kInf}) {  // jamais NaN, jamais négatif, jamais au-dessus de 1
    const double f = detail::decay_factor(x, 1.0);
    CHECK(f == 0.0);
  }
  CHECK_EQ(detail::decay_factor(kInf, kInf), 0.0);
}

ACAI_TEST(damped_model_matches_its_closed_form_reduces_to_cv_without_damping_and_tends_to_a_stop) {
  MotionParams mp;
  mp.kind = MotionKind::damped_cv;
  mp.accel_sd = 0.4;
  mp.damping_per_s = 0.8;
  const double q = mp.accel_sd * mp.accel_sd;
  const KalmanState s0 = axis_state(1.0, 2.0, 1.5, -0.5, 0.05, 0.02, 0.3);
  for (const double dt : {0.1, 0.5, 1.0, 2.0, 5.0}) {
    const KalmanState s = predict_state(s0, mp, dt);
    // La référence peut utiliser libm (pas l'implémentation) : tolérance de l'approximation de Padé.
    const double e = std::exp(-mp.damping_per_s * dt);
    const double g_ref = (1.0 - e) / mp.damping_per_s;
    CHECK(near(s.x[0], 1.0 + 1.5 * g_ref, 1e-3));
    CHECK(near(s.x[1], 2.0 - 0.5 * g_ref, 1e-3));
    CHECK(near(s.x[2], 1.5 * e, 1e-3));
    CHECK(near(s.x[3], -0.5 * e, 1e-3));
    // Structure exacte de la covariance avec le facteur que l'implémentation utilise : F P F^T + Q.
    const double a = detail::decay_factor(mp.damping_per_s, dt);
    const double g = (1.0 - a) / mp.damping_per_s;
    const double pxx = 0.05 + 2.0 * g * 0.02 + g * g * 0.3 + q * dt * dt * dt / 3.0;
    const double pxv = a * (0.02 + g * 0.3) + q * dt * dt / 2.0;
    const double pvv = a * a * 0.3 + q * dt;
    CHECK(near_rel(s.P[0], pxx, 1e-12));
    CHECK(near_rel(s.P[5], pxx, 1e-12));
    CHECK(near_rel(s.P[2], pxv, 1e-12));
    CHECK(near_rel(s.P[7], pxv, 1e-12));
    CHECK(near_rel(s.P[10], pvv, 1e-12));
    CHECK(near_rel(s.P[15], pvv, 1e-12));
  }
  // Sans amortissement, c'est exactement le modèle à vitesse constante (mêmes octets).
  MotionParams cv;
  cv.accel_sd = 0.4;
  MotionParams d0 = cv;
  d0.kind = MotionKind::damped_cv;
  d0.damping_per_s = 0.0;
  const KalmanState a = predict_state(s0, cv, 1.7);
  const KalmanState b = predict_state(s0, d0, 1.7);
  CHECK(a.x == b.x);
  CHECK(a.P == b.P);
  // Très longtemps après : la vitesse s'éteint, le déplacement tend vers v / lambda.
  mp.damping_per_s = 0.5;
  const KalmanState far = predict_state(s0, mp, 40.0);
  CHECK(near(far.x[2], 0.0, 1e-6) && near(far.x[3], 0.0, 1e-6));
  CHECK(near(far.x[0], 1.0 + 1.5 / 0.5, 1e-6));
  CHECK(near(far.x[1], 2.0 - 0.5 / 0.5, 1e-6));
}

ACAI_TEST(static_model_keeps_position_zeroes_velocity_and_grows_uncertainty_like_a_random_walk) {
  MotionParams mp;
  mp.kind = MotionKind::stationary;
  mp.static_walk_sd = 0.3;
  KalmanState s0 = axis_state(3.0, -1.0, 2.0, 1.0, 0.04, 0.0, 0.5);
  s0.P[1] = 0.01;  // covariance x-y de la position : conservée telle quelle
  s0.P[4] = 0.01;
  s0.z = 0.9;
  for (const double dt : {0.1, 1.0, 5.0}) {
    const KalmanState s = predict_state(s0, mp, dt);
    CHECK_EQ(s.x[0], 3.0);
    CHECK_EQ(s.x[1], -1.0);
    CHECK_EQ(s.x[2], 0.0);  // elle ne bouge pas : la vitesse est nulle
    CHECK_EQ(s.x[3], 0.0);
    CHECK_EQ(s.z, 0.9);
    const double w = 0.3 * 0.3 * dt;  // marche aléatoire : la variance croît linéairement avec le temps
    CHECK(near_rel(s.P[0], 0.04 + w, 1e-12));
    CHECK(near_rel(s.P[5], 0.04 + w, 1e-12));
    CHECK(near(s.P[1], 0.01, 1e-15));
    CHECK(near(s.P[4], 0.01, 1e-15));
    for (std::size_t i = 0; i < 4; ++i) {  // aucune vitesse, donc aucune incertitude de vitesse ni de couplage
      for (std::size_t j = 0; j < 4; ++j) {
        if (i >= 2 || j >= 2) CHECK_EQ(s.P[i * 4 + j], 0.0);
      }
    }
  }
}

ACAI_TEST(predict_state_is_pure_and_ignores_non_positive_or_non_finite_durations) {
  const KalmanState s0 = axis_state(1.0, 2.0, 0.5, -0.5, 0.05, 0.02, 0.3);
  for (const MotionKind kind : {MotionKind::cv, MotionKind::damped_cv, MotionKind::stationary}) {
    MotionParams mp;
    mp.kind = kind;
    for (const double dt : {0.0, -1.0, -1e-9, kNaN}) {
      const KalmanState s = predict_state(s0, mp, dt);
      CHECK(s.x == s0.x);
      CHECK(s.P == s0.P);
    }
    const KalmanState moved = predict_state(s0, mp, 2.0);  // un appel normal ne modifie pas son argument (const) mais change bien le résultat
    CHECK(moved.P != s0.P);
  }
  KalmanState s = s0;
  propagate_cv(s, 0.5, 0.0);
  propagate_cv(s, 0.5, -1.0);
  propagate_cv(s, 0.5, kNaN);
  CHECK(s.x == s0.x);
  CHECK(s.P == s0.P);
}

ACAI_TEST(kalman_update_matches_hand_computed_cases) {
  {  // Position seule : P_pos = 2 I, vitesse sans couplage, R = [[1, 0,5], [0,5, 1]], innovation (1, 0).
    KalmanState s = axis_state(0.0, 0.0, 0.3, -0.2, 2.0, 0.0, 1.0);
    Measurement m;
    m.x = 1.0;
    m.y = 0.0;
    m.z = 0.7;
    m.rxx = 1.0;
    m.rxy = 0.5;
    m.ryy = 1.0;
    const UpdateResult r = kalman_update(s, m, 25.0);
    CHECK(r.accepted && !r.degenerate);
    const double det = 3.0 * 3.0 - 0.5 * 0.5;  // S = [[3, 0,5], [0,5, 3]]
    CHECK(near(r.nis, 3.0 / det, 1e-12));
    CHECK(near(s.x[0], 6.0 / det, 1e-12));   // K y = 2 S^-1 (1, 0) = (6, -1) / det
    CHECK(near(s.x[1], -1.0 / det, 1e-12));
    CHECK(near(s.x[2], 0.3, 1e-15));         // aucun couplage position-vitesse : la vitesse ne bouge pas
    CHECK(near(s.x[3], -0.2, 1e-15));
    CHECK(near(s.P[0], 2.0 - 12.0 / det, 1e-12));  // P' = P - P S^-1 P = 2 I - (4 / det) [[3, -0,5], [-0,5, 3]]
    CHECK(near(s.P[5], 2.0 - 12.0 / det, 1e-12));
    CHECK(near(s.P[1], 2.0 / det, 1e-12));
    CHECK(near(s.P[4], 2.0 / det, 1e-12));
    CHECK(near(s.P[10], 1.0, 1e-15));
    CHECK(near(s.P[15], 1.0, 1e-15));
    CHECK_EQ(s.z, 0.7);
  }
  {  // Position et vitesse couplées : P = [[2, 0,5], [0,5, 1]] par axe, R = I, innovation (1, 0) → K = (2/3, 1/6).
    KalmanState s = axis_state(0.0, 0.0, 0.3, -0.2, 2.0, 0.5, 1.0);
    Measurement m;
    m.x = 1.0;
    m.y = 0.0;
    m.rxx = 1.0;
    m.ryy = 1.0;
    const UpdateResult r = kalman_update(s, m, 25.0);
    CHECK(r.accepted);
    CHECK(near(r.nis, 1.0 / 3.0, 1e-12));
    CHECK(near(s.x[0], 2.0 / 3.0, 1e-12));
    CHECK(near(s.x[1], 0.0, 1e-15));
    CHECK(near(s.x[2], 0.3 + 1.0 / 6.0, 1e-12));  // la vitesse apprend de la position (c'est ainsi qu'elle est estimée)
    CHECK(near(s.x[3], -0.2, 1e-15));
    for (const std::size_t i : {0U, 5U}) CHECK(near(s.P[i], 2.0 / 3.0, 1e-12));    // 2 - (2/3)² · 3
    for (const std::size_t i : {2U, 8U, 7U, 13U}) CHECK(near(s.P[i], 1.0 / 6.0, 1e-12));  // 0,5 - (2/3)(1/6) · 3
    for (const std::size_t i : {10U, 15U}) CHECK(near(s.P[i], 11.0 / 12.0, 1e-12));        // 1 - (1/6)² · 3
  }
}

ACAI_TEST(kalman_update_rejects_outliers_non_finite_and_degenerate_measurements_without_touching_the_state) {
  const KalmanState s0 = axis_state(0.0, 0.0, 1.0, 0.0, 0.04, 0.0, 1.0);
  Measurement far;
  far.x = 50.0;
  far.y = 0.0;
  far.rxx = far.ryy = 0.01;
  {
    KalmanState s = s0;
    const UpdateResult r = kalman_update(s, far, 25.0);
    CHECK(!r.accepted && !r.degenerate);
    CHECK(r.nis > 1000.0);  // le NIS est quand même rendu : la surprise se mesure, elle ne se cache pas
    CHECK(s.x == s0.x);
    CHECK(s.P == s0.P);
  }
  {  // le seuil est celui qu'on donne
    KalmanState s = s0;
    CHECK(kalman_update(s, far, 1e9).accepted);
    CHECK(near(s.x[0], 40.0, 1e-9));  // gain 0,04 / (0,04 + 0,01) = 0,8 : 0,8 × 50
  }
  {  // NIS = y² / (0,04 + 0,01) : pile sous le seuil est acceptée, pile au-dessus rejetée
    Measurement m;
    m.rxx = m.ryy = 0.01;
    KalmanState s = s0;
    m.x = std::sqrt(0.05 * 24.9);
    CHECK(kalman_update(s, m, 25.0).accepted);
    s = s0;
    m.x = std::sqrt(0.05 * 25.1);
    CHECK(!kalman_update(s, m, 25.0).accepted);
  }
  {  // non fini : rejetée, sans jamais contaminer l'état
    for (const double bad : {kNaN, kInf, -kInf}) {
      Measurement m;
      m.x = bad;
      KalmanState s = s0;
      CHECK(!kalman_update(s, m, 25.0).accepted);
      CHECK(s.x == s0.x);
      CHECK(s.P == s0.P);
      Measurement v;
      v.rxx = bad;
      s = s0;
      CHECK(!kalman_update(s, v, 25.0).accepted);
      CHECK(s.x == s0.x);
      CHECK(s.P == s0.P);
    }
  }
  {  // innovation dégénérée (aucune incertitude nulle part) : on ne divise pas par zéro
    KalmanState z{};
    Measurement m;
    m.rxx = m.ryy = 0.0;
    const UpdateResult r = kalman_update(z, m, 25.0);
    CHECK(r.degenerate && !r.accepted);
    CHECK(z.x == KalmanState{}.x && z.P == KalmanState{}.P);
  }
}

ACAI_TEST(filter_covariance_stays_symmetric_and_positive_semi_definite_over_long_random_runs) {
  Noise n(7);
  Measurement first;
  KalmanState s = init_state(first, 1.0);
  for (int step = 0; step < 5000; ++step) {
    propagate_cv(s, 0.2 + n.uniform(), 0.01 + 3.0 * n.uniform());
    Measurement m;
    m.x = s.x[0] + 0.1 * n.normal();
    m.y = s.x[1] + 0.1 * n.normal();
    const double sd = 0.01 + 0.5 * n.uniform();
    m.rxx = sd * sd;
    m.ryy = sd * sd * (0.5 + n.uniform());
    m.rxy = 0.5 * std::sqrt(m.rxx * m.ryy) * (2.0 * n.uniform() - 1.0);
    const double before = s.P[0];
    const UpdateResult r = kalman_update(s, m, 25.0);
    if (r.accepted) CHECK(s.P[0] <= before + 1e-12);  // une mesure n'ajoute jamais d'incertitude
    for (std::size_t i = 0; i < 4; ++i) {
      CHECK(s.P[i * 4 + i] >= 0.0);
      for (std::size_t j = i + 1; j < 4; ++j) {
        CHECK_EQ(s.P[i * 4 + j], s.P[j * 4 + i]);  // exactement symétrique
        const double lim = s.P[i * 4 + i] * s.P[j * 4 + j];
        CHECK(s.P[i * 4 + j] * s.P[i * 4 + j] <= lim * (1.0 + 1e-9) + 1e-15);  // Cauchy-Schwarz : définie positive à l'arrondi près
      }
    }
    for (const double v : s.x) CHECK(std::isfinite(v));
  }
}

ACAI_TEST(nis_uses_the_full_covariance_including_the_sign_of_the_cross_term) {
  Measurement m;
  m.rxx = 1.0;
  m.rxy = 0.5;
  m.ryy = 1.0;
  const Gauss2 none{};  // aucune incertitude annoncée : seul le bruit de mesure compte
  CHECK(near(nis_of(1.0, 1.0, none, m), 4.0 / 3.0, 1e-12));    // le long de la corrélation : moins surprenant
  CHECK(near(nis_of(1.0, -1.0, none, m), 4.0, 1e-12));         // contre la corrélation : plus surprenant
  CHECK(near(nis_of(-1.0, 1.0, none, m), 4.0, 1e-12));
  CHECK(near(nis_of(-1.0, -1.0, none, m), 4.0 / 3.0, 1e-12));
  Measurement d;
  d.rxx = 0.04;
  d.ryy = 0.09;
  CHECK(near(nis_of(0.2, 0.3, none, d), 2.0, 1e-12));  // sans couplage : somme des carrés normalisés
  Gauss2 c{};
  c.cxx = 0.5;
  c.cyy = 0.5;
  Measurement e;
  e.rxx = 0.5;
  e.ryy = 0.5;
  CHECK(near(nis_of(1.0, 0.0, c, e), 1.0, 1e-12));  // l'incertitude annoncée et le bruit de mesure s'ajoutent
  Measurement z;
  z.rxx = z.ryy = 0.0;
  CHECK_EQ(nis_of(1.0, 1.0, none, z), 1e9);  // covariance singulière : valeur bornée, jamais NaN
}

ACAI_TEST(surprise_is_zero_for_a_conform_error_and_saturates_beyond_the_99_9_percentile) {
  CHECK_EQ(surprise_permille(0.0), 0);
  CHECK_EQ(surprise_permille(1.0), 0);
  CHECK_EQ(surprise_permille(2.0), 0);  // NIS attendu d'un khi-deux à 2 ddl : aucune surprise
  CHECK(std::abs(surprise_permille(7.9) - 500) <= 1);
  CHECK_EQ(surprise_permille(13.8), 1000);
  CHECK_EQ(surprise_permille(1e9), 1000);
  CHECK_EQ(surprise_permille(kInf), 1000);
  CHECK_EQ(surprise_permille(kNaN), 1000);  // une valeur non finie est une surprise maximale, jamais un silence
  CHECK_EQ(surprise_permille(-kInf), 0);
  CHECK_EQ(surprise_permille(-5.0), 0);
  std::int32_t prev = 0;
  for (int i = 0; i <= 400; ++i) {
    const std::int32_t s = surprise_permille(0.05 * i);
    CHECK(s >= prev && s <= 1000);
    prev = s;
  }
}

ACAI_TEST(motion_models_round_trip_through_their_names_and_unknown_names_are_refused) {
  for (const MotionKind k : {MotionKind::cv, MotionKind::damped_cv, MotionKind::stationary}) {
    const auto back = motion_from_name(motion_name(k));
    CHECK(back.has_value());
    if (back) CHECK(*back == k);
  }
  CHECK_EQ(std::string(motion_name(MotionKind::stationary)), std::string("static"));
  for (const char* bad : {"", "CV", "cv ", "stationary", "linear", "kalman"}) CHECK(!motion_from_name(bad).has_value());
}

ACAI_TEST(init_state_and_state_from_gaussian_lay_out_the_covariance_as_documented) {
  Measurement m;
  m.x = 1.5;
  m.y = -2.5;
  m.z = 0.8;
  m.rxx = 0.04;
  m.rxy = 0.01;
  m.ryy = 0.09;
  const KalmanState s = init_state(m, 0.7);
  CHECK(s.x == (detail::Vec4{1.5, -2.5, 0.0, 0.0}));  // vitesse inconnue au départ
  CHECK_EQ(s.z, 0.8);
  CHECK_EQ(s.P[0], 0.04);
  CHECK_EQ(s.P[1], 0.01);
  CHECK_EQ(s.P[4], 0.01);
  CHECK_EQ(s.P[5], 0.09);
  CHECK(near(s.P[10], 0.49, 1e-15));
  CHECK(near(s.P[15], 0.49, 1e-15));
  for (const std::size_t k : {2U, 3U, 6U, 7U, 8U, 9U, 11U, 12U, 13U, 14U}) CHECK_EQ(s.P[k], 0.0);
  const Gauss2 g = position_of(s);
  CHECK(g.x == 1.5 && g.y == -2.5 && g.cxx == 0.04 && g.cxy == 0.01 && g.cyy == 0.09);
  const KalmanState t = state_from_gaussian(3.0, 4.0, 0.5, 0.2, 1.0, -1.0, 0.3);
  CHECK(t.x == (detail::Vec4{3.0, 4.0, 1.0, -1.0}));
  CHECK(near(t.P[0], 0.04, 1e-15) && near(t.P[5], 0.04, 1e-15));
  CHECK(near(t.P[10], 0.09, 1e-15) && near(t.P[15], 0.09, 1e-15));
  CHECK_EQ(t.P[1], 0.0);
  CHECK_EQ(t.z, 0.5);
}

// ================================================================================================ configuration

ACAI_TEST(validate_accepts_the_defaults_and_every_documented_boundary) {
  CHECK(validate(TemporalConfig{}).empty());
  expect_config("un seul horizon à 1 s", true, [](TemporalConfig& c) { c.horizons_ms = {1000}; });
  expect_config("un seul horizon à 5 s", true, [](TemporalConfig& c) { c.horizons_ms = {5000}; });
  expect_config("horizons 1 s et 5 s", true, [](TemporalConfig& c) { c.horizons_ms = {1000, 5000}; });
  expect_config("huit horizons", true, [](TemporalConfig& c) { c.horizons_ms = {1000, 1500, 2000, 2500, 3000, 3500, 4000, 4500}; });
  expect_config("modèle damped_cv", true, [](TemporalConfig& c) { c.model = "damped_cv"; });
  expect_config("modèle static", true, [](TemporalConfig& c) { c.model = "static"; });
  expect_config("accel_sd min", true, [](TemporalConfig& c) { c.accel_sd = 1e-6; });
  expect_config("accel_sd max", true, [](TemporalConfig& c) { c.accel_sd = 10.0; });
  expect_config("amortissement nul", true, [](TemporalConfig& c) { c.damping_per_s = 0.0; });
  expect_config("amortissement max", true, [](TemporalConfig& c) { c.damping_per_s = 5.0; });
  expect_config("marche aléatoire min", true, [](TemporalConfig& c) { c.static_walk_sd = 1e-6; });
  expect_config("marche aléatoire max", true, [](TemporalConfig& c) { c.static_walk_sd = 5.0; });
  expect_config("vitesse initiale min", true, [](TemporalConfig& c) { c.init_velocity_sd = 1e-3; });
  expect_config("vitesse initiale max", true, [](TemporalConfig& c) { c.init_velocity_sd = 10.0; });
  expect_config("écarts de mesure serrés", true, [](TemporalConfig& c) { c.min_meas_sd_m = 1e-4; c.max_meas_sd_m = 0.1; });
  expect_config("écarts de mesure larges", true, [](TemporalConfig& c) { c.min_meas_sd_m = 1.0; c.max_meas_sd_m = 100.0; });
  expect_config("seuil de NIS min", true, [](TemporalConfig& c) { c.gate_nis = 6.0; });
  expect_config("seuil de NIS max", true, [](TemporalConfig& c) { c.gate_nis = 100.0; });
  expect_config("aberrations consécutives min", true, [](TemporalConfig& c) { c.max_consecutive_outliers = 1; });
  expect_config("aberrations consécutives max", true, [](TemporalConfig& c) { c.max_consecutive_outliers = 50; });
  expect_config("min_updates min", true, [](TemporalConfig& c) { c.min_updates = 2; });
  expect_config("min_updates max", true, [](TemporalConfig& c) { c.min_updates = 100; });
  expect_config("seuils de vitesse nuls", true, [](TemporalConfig& c) { c.dynamic_enter_mps = 0.0; c.dynamic_exit_mps = 0.0; });
  expect_config("seuils de vitesse égaux", true, [](TemporalConfig& c) { c.dynamic_enter_mps = 5.0; c.dynamic_exit_mps = 5.0; });
  expect_config("une piste prédite", true, [](TemporalConfig& c) { c.max_tracks = 1; });
  expect_config("256 pistes prédites", true, [](TemporalConfig& c) { c.max_tracks = 256; });
  expect_config("une piste suivie", true, [](TemporalConfig& c) { c.max_tracked = 1; });
  expect_config("4096 pistes suivies", true, [](TemporalConfig& c) { c.max_tracked = 4096; });
  expect_config("TTL min", true, [](TemporalConfig& c) { c.track_ttl_ms = 500; c.stale_publish_ms = 500; });
  expect_config("TTL max", true, [](TemporalConfig& c) { c.track_ttl_ms = 60'000; });
  expect_config("péremption = TTL", true, [](TemporalConfig& c) { c.stale_publish_ms = c.track_ttl_ms; });
  expect_config("péremption min", true, [](TemporalConfig& c) { c.stale_publish_ms = 100; });
  expect_config("tolérance min", true, [](TemporalConfig& c) { c.match_tolerance_ms = 10; });
  expect_config("tolérance max", true, [](TemporalConfig& c) { c.match_tolerance_ms = 500; });
  expect_config("évaluation à chaque tick", true, [](TemporalConfig& c) { c.eval_every_n_ticks = 1; });
  expect_config("évaluation rare", true, [](TemporalConfig& c) { c.eval_every_n_ticks = 100; });
  expect_config("une prédiction en attente (évaluations espacées de 10 s)", true, [](TemporalConfig& c) { c.eval_every_n_ticks = 100; c.max_pending_per_track = 1; });
  expect_config("4096 prédictions en attente", true, [](TemporalConfig& c) { c.max_pending_per_track = 4096; });
  expect_config("file juste assez longue (52 × 100 ms ≥ 5,15 s)", true, [](TemporalConfig& c) { c.eval_every_n_ticks = 1; c.max_pending_per_track = 52; });
  expect_config("un seul horizon court : file courte", true, [](TemporalConfig& c) { c.horizons_ms = {1000}; c.eval_every_n_ticks = 1; c.max_pending_per_track = 12; });
  expect_config("calibration à chaque tick", true, [](TemporalConfig& c) { c.calibration_period_ticks = 1; });
  expect_config("calibration rare", true, [](TemporalConfig& c) { c.calibration_period_ticks = 100'000; });
  expect_config("validité nulle", true, [](TemporalConfig& c) { c.prediction_validity_ms = 0; });
  expect_config("budget nul", true, [](TemporalConfig& c) { c.budget_millicores = 0; });
}

ACAI_TEST(validate_rejects_every_out_of_range_or_non_finite_parameter) {
  expect_config("aucun horizon", false, [](TemporalConfig& c) { c.horizons_ms = {}; });
  expect_config("horizon sous 1 s (MON-10)", false, [](TemporalConfig& c) { c.horizons_ms = {999}; });
  expect_config("horizon au-dessus de 5 s (MON-10)", false, [](TemporalConfig& c) { c.horizons_ms = {5001}; });
  expect_config("horizons décroissants", false, [](TemporalConfig& c) { c.horizons_ms = {2000, 1000}; });
  expect_config("horizons égaux", false, [](TemporalConfig& c) { c.horizons_ms = {1000, 1000}; });
  expect_config("neuf horizons", false, [](TemporalConfig& c) { c.horizons_ms = {1000, 1400, 1800, 2200, 2600, 3000, 3400, 3800, 4200}; });
  for (const char* bad : {"", "CV", "linear", "stationary"}) expect_config(bad, false, [bad](TemporalConfig& c) { c.model = bad; });
  for (const double bad : {0.0, 1e-7, 10.1, -1.0, kNaN, kInf}) expect_config("accel_sd", false, [bad](TemporalConfig& c) { c.accel_sd = bad; });
  for (const double bad : {-0.1, 5.1, kNaN, kInf}) expect_config("damping_per_s", false, [bad](TemporalConfig& c) { c.damping_per_s = bad; });
  for (const double bad : {0.0, 5.1, kNaN, kInf}) expect_config("static_walk_sd", false, [bad](TemporalConfig& c) { c.static_walk_sd = bad; });
  for (const double bad : {0.0, 10.1, kNaN, kInf}) expect_config("init_velocity_sd", false, [bad](TemporalConfig& c) { c.init_velocity_sd = bad; });
  for (const double bad : {0.0, 0.00009, 1.1, kNaN}) expect_config("min_meas_sd_m", false, [bad](TemporalConfig& c) { c.min_meas_sd_m = bad; });
  for (const double bad : {0.09, 100.1, kNaN, kInf}) expect_config("max_meas_sd_m", false, [bad](TemporalConfig& c) { c.max_meas_sd_m = bad; });
  expect_config("min >= max", false, [](TemporalConfig& c) { c.min_meas_sd_m = 0.5; c.max_meas_sd_m = 0.4; });
  expect_config("min == max", false, [](TemporalConfig& c) { c.min_meas_sd_m = 0.5; c.max_meas_sd_m = 0.5; });
  for (const double bad : {5.9, 100.1, kNaN, kInf}) expect_config("gate_nis", false, [bad](TemporalConfig& c) { c.gate_nis = bad; });
  for (const std::int32_t bad : {0, -1, 51}) expect_config("max_consecutive_outliers", false, [bad](TemporalConfig& c) { c.max_consecutive_outliers = bad; });
  for (const std::int32_t bad : {1, 0, -3, 101}) expect_config("min_updates", false, [bad](TemporalConfig& c) { c.min_updates = bad; });
  expect_config("sortie au-dessus de l'entrée", false, [](TemporalConfig& c) { c.dynamic_enter_mps = 0.2; c.dynamic_exit_mps = 0.3; });
  expect_config("entrée négative", false, [](TemporalConfig& c) { c.dynamic_enter_mps = -0.1; c.dynamic_exit_mps = -0.2; });
  expect_config("sortie négative", false, [](TemporalConfig& c) { c.dynamic_exit_mps = -0.1; });
  expect_config("entrée trop grande", false, [](TemporalConfig& c) { c.dynamic_enter_mps = 5.1; });
  expect_config("entrée NaN", false, [](TemporalConfig& c) { c.dynamic_enter_mps = kNaN; });
  expect_config("sortie NaN", false, [](TemporalConfig& c) { c.dynamic_exit_mps = kNaN; });
  expect_config("aucune piste prédite", false, [](TemporalConfig& c) { c.max_tracks = 0; });
  expect_config("trop de pistes prédites", false, [](TemporalConfig& c) { c.max_tracks = 257; });
  expect_config("aucune piste suivie", false, [](TemporalConfig& c) { c.max_tracked = 0; });
  expect_config("trop de pistes suivies", false, [](TemporalConfig& c) { c.max_tracked = 4097; });
  expect_config("TTL trop court", false, [](TemporalConfig& c) { c.track_ttl_ms = 499; });
  expect_config("TTL trop long", false, [](TemporalConfig& c) { c.track_ttl_ms = 60'001; });
  expect_config("péremption trop courte", false, [](TemporalConfig& c) { c.stale_publish_ms = 99; });
  expect_config("péremption au-delà du TTL", false, [](TemporalConfig& c) { c.stale_publish_ms = c.track_ttl_ms + 1; });
  expect_config("tolérance trop courte", false, [](TemporalConfig& c) { c.match_tolerance_ms = 9; });
  expect_config("tolérance trop longue", false, [](TemporalConfig& c) { c.match_tolerance_ms = 501; });
  for (const std::int32_t bad : {0, -1, 101}) expect_config("eval_every_n_ticks", false, [bad](TemporalConfig& c) { c.eval_every_n_ticks = bad; });
  expect_config("aucune prédiction en attente", false, [](TemporalConfig& c) { c.max_pending_per_track = 0; });
  expect_config("file trop courte pour le plus long horizon (51 × 100 ms < 5,15 s)", false, [](TemporalConfig& c) { c.eval_every_n_ticks = 1; c.max_pending_per_track = 51; });
  expect_config("file de 4 avec une évaluation tous les 5 ticks", false, [](TemporalConfig& c) { c.max_pending_per_track = 4; });
  expect_config("un seul horizon court : file encore trop courte", false, [](TemporalConfig& c) { c.horizons_ms = {1000}; c.eval_every_n_ticks = 1; c.max_pending_per_track = 11; });
  expect_config("trop de prédictions en attente", false, [](TemporalConfig& c) { c.max_pending_per_track = 4097; });
  expect_config("période de calibration nulle", false, [](TemporalConfig& c) { c.calibration_period_ticks = 0; });
  expect_config("période de calibration trop longue", false, [](TemporalConfig& c) { c.calibration_period_ticks = 100'001; });
  expect_config("validité négative", false, [](TemporalConfig& c) { c.prediction_validity_ms = -1; });
  expect_config("budget négatif", false, [](TemporalConfig& c) { c.budget_millicores = -1; });
}

ACAI_TEST(node_refuses_an_inconsistent_configuration_at_construction) {
  platform::SimClock clock;
  platform::InMemoryBus bus;
  TemporalConfig bad;
  bad.horizons_ms = {500};
  bool threw = false;
  std::string what;
  try {
    TemporalNode refused(bus, clock, bad);
  } catch (const std::invalid_argument& e) {
    threw = true;
    what = e.what();
  }
  CHECK(threw);
  CHECK(what.rfind("TemporalConfig invalide", 0) == 0);
  CHECK(what.find("MON-10") != std::string::npos);  // le message dit quelle exigence est violée
  TemporalNode ok(bus, clock, TemporalConfig{});    // la tentative refusée n'a rien laissé sur le bus (mêmes sources)
  CHECK_EQ(ok.config().model, std::string("cv"));
  CHECK_EQ(ok.config().horizons_ms.size(), std::size_t{4});
}

// ================================================================================================ nœud : pistes et prédictions (MON-10)

ACAI_TEST(a_static_object_is_tracked_but_never_predicted) {
  TemporalRig r;
  for (int i = 0; i < 60; ++i) {
    r.advance();
    r.see(1, 2.0, 1.0);
    r.tick_now();
  }
  CHECK_EQ(r.node.tracks(), std::size_t{1});
  CHECK(!r.node.is_dynamic(1));
  CHECK(r.predictions().empty());  // MON-10 : « entités dynamiques » seulement
  CHECK_EQ(r.node.stats().predictions_published, std::uint64_t{0});
  CHECK_EQ(r.node.stats().observations, std::uint64_t{60});
  const KalmanState* s = r.node.state_of(1);
  CHECK(s != nullptr);
  if (s != nullptr) {
    CHECK(near(s->x[0], 2.0, 1e-9) && near(s->x[1], 1.0, 1e-9));
    CHECK(near(s->x[2], 0.0, 1e-9) && near(s->x[3], 0.0, 1e-9));
  }
  CHECK(r.node.state_of(99) == nullptr);
  CHECK(!r.node.is_dynamic(99));
}

ACAI_TEST(a_walker_is_predicted_at_every_configured_horizon_with_a_declared_and_growing_uncertainty) {
  TemporalRig r;
  r.walk_line(7, 1.0, -0.5, 1, 40);  // à t = 4,0 s le marcheur est en (4,0 ; -2,0)
  CHECK(r.node.is_dynamic(7));
  const auto sets = r.predictions();
  // La 1ʳᵉ mesure crée la piste, la 3ᵉ (min_updates) la rend prédictible : un ensemble par tick, du tick 3 au tick 40.
  CHECK_EQ(sets.size(), std::size_t{38});
  const idl::PredictionSet last = sets.back();
  CHECK_EQ(last.track_id, std::uint64_t{7});
  CHECK_EQ(last.model, std::string("cv"));
  CHECK_EQ(last.points.size(), std::size_t{4});
  const std::int32_t want[] = {1000, 2000, 3000, 5000};
  double prev_xx = 0.0, prev_yy = 0.0;
  for (std::size_t i = 0; i < last.points.size(); ++i) {
    const idl::PredictionPoint p = last.points[i];
    const double h = static_cast<double>(want[i]) / 1000.0;
    CHECK_EQ(p.horizon_ms, want[i]);  // SIM-05 : chaque prédiction déclare son horizon…
    CHECK(near(p.position_m[0], 4.0 + 1.0 * h, 0.05));
    CHECK(near(p.position_m[1], -2.0 - 0.5 * h, 0.05));
    CHECK(p.cov_xx > 0.0 && p.cov_yy > 0.0);  // …et son incertitude : jamais une position sans covariance
    CHECK(p.cov_xy * p.cov_xy <= p.cov_xx * p.cov_yy);
    CHECK(p.cov_xx > prev_xx && p.cov_yy > prev_yy);  // l'incertitude croît avec l'horizon
    prev_xx = p.cov_xx;
    prev_yy = p.cov_yy;
  }
  // Le bruit de processus entre dans l'incertitude annoncée : sd >= sqrt(q h³ / 3) avec q = 0,5² (borne inférieure fermée).
  const idl::PredictionPoint p1 = last.points[0];
  const idl::PredictionPoint p5 = last.points[3];
  CHECK(std::sqrt(p1.cov_xx) >= std::sqrt(0.25 * 1.0 / 3.0));
  CHECK(std::sqrt(p5.cov_xx) >= std::sqrt(0.25 * 125.0 / 3.0));
  // Les mesures sont exactes et la trajectoire rectiligne : l'erreur de position à 5 s reste très inférieure à l'incertitude déclarée.
  CHECK(near(p5.position_m[0], 9.0, 0.05));
  CHECK(near(p5.position_m[1], -4.5, 0.05));
}

ACAI_TEST(predictions_are_inferred_traceable_short_lived_and_numbered_in_order) {
  TemporalRig r;
  r.walk_line(7, 1.0, 0.0, 1, 12);
  std::set<std::uint64_t> tick_ids, obs_ids;
  for (const auto& it : r.probe.items()) {
    if (it.topic == et::kTick) tick_ids.insert(it.msg->env.msg_id);
    if (it.topic == et::kObservations) obs_ids.insert(it.msg->env.msg_id);
  }
  const auto msgs = r.probe.messages(pt::kPredictions);
  CHECK_EQ(msgs.size(), std::size_t{10});
  std::uint64_t prev_id = 0;
  for (const auto& m : msgs) {
    CHECK(m->env.source == pt::kSrcPredictions);
    CHECK(m->env.provenance == idl::Provenance::inferred);  // une prédiction n'est ni observée ni imaginée : elle est déduite
    CHECK_EQ(m->env.validity_ms, std::uint32_t{500});       // périme vite : un état d'il y a une seconde ne prédit plus rien
    CHECK_EQ(m->env.cause_ids.size(), std::size_t{2});      // le tick qui l'a déclenchée et la dernière observation utilisée
    if (m->env.cause_ids.size() == 2) {
      CHECK(tick_ids.count(m->env.cause_ids[0]) == 1);
      CHECK(obs_ids.count(m->env.cause_ids[1]) == 1);
    }
    const auto ps = executive::decode<idl::PredictionSet>(*m);
    CHECK(ps.has_value());
    if (ps) {
      CHECK(ps->prediction_id == prev_id + 1);  // numérotées 1, 2, 3… : un trou signalerait une perte
      CHECK_EQ(ps->issued_ns, m->env.capture_time_ns);
      prev_id = ps->prediction_id;
    }
  }
}

ACAI_TEST(dynamic_status_has_hysteresis_and_a_stopped_walker_leaves_the_predicted_set) {
  {  // 0,15 m/s est sous le seuil d'entrée (0,20) : jamais dynamique, jamais prédit
    TemporalRig r;
    r.walk_line(1, 0.15, 0.0, 1, 80, 0.01);
    CHECK(!r.node.is_dynamic(1));
    CHECK(r.predictions().empty());
  }
  {
    TemporalRig r;
    double x = 0.0;
    const auto go = [&](double v, int ticks) {
      for (int k = 0; k < ticks; ++k) {
        x += v * 0.1;
        r.advance();
        r.see(1, x, 0.0, 0.01);
        r.tick_now();
      }
    };
    go(0.25, 60);
    CHECK(r.node.is_dynamic(1));  // 0,25 > 0,20 : entre
    go(0.15, 60);
    CHECK(r.node.is_dynamic(1));  // 0,15 : sous le seuil d'entrée mais au-dessus du seuil de sortie (0,10) : reste (hystérésis)
    go(0.0, 80);
    CHECK(!r.node.is_dynamic(1));  // arrêté : sort
    const std::size_t n = r.predictions().size();
    go(0.0, 20);
    CHECK_EQ(r.predictions().size(), n);  // plus aucune prédiction pour un objet immobile
  }
}

ACAI_TEST(prediction_budget_caps_tracks_per_tick_and_serves_the_fastest_first) {
  TemporalConfig cfg;
  cfg.max_tracks = 4;
  TemporalRig r(cfg);
  // Dix marcheurs de 0,5 à 1,4 m/s (identifiants 100 à 109 : le plus rapide a le plus grand identifiant).
  for (int i = 1; i <= 30; ++i) {
    r.advance();
    for (int k = 0; k < 10; ++k) r.see(static_cast<std::uint64_t>(100 + k), 0.1 * i * (0.5 + 0.1 * k), 0.0, 0.01);
    r.tick_now();
  }
  std::map<platform::TimeNs, int> per_tick;
  std::set<std::uint64_t> served_late;
  for (const auto& s : r.predictions()) {
    ++per_tick[s.issued_ns];
    if (s.issued_ns >= r.clock.now_ns() - 10 * kStep) served_late.insert(s.track_id);
  }
  for (const auto& kv : per_tick) CHECK(kv.second <= 4);  // PRF-03 : le plafond tient à chaque tick
  const std::set<std::uint64_t> fastest = {106, 107, 108, 109};
  CHECK(served_late == fastest);
  // Ticks 3 à 30 : 10 pistes prédictibles, 4 servies, 6 laissées de côté — et comptées, jamais perdues en silence.
  CHECK_EQ(r.node.stats().skipped_over_cap, std::uint64_t{28 * 6});
  CHECK_EQ(r.node.stats().predictions_published, std::uint64_t{28 * 4});
}

ACAI_TEST(silent_tracks_are_predicted_from_now_until_stale_then_dropped_and_purged_after_the_ttl) {
  TemporalRig r;
  r.walk_line(1, 1.0, 0.0, 1, 20);  // dernière mesure à t = 2,0 s, en x = 2,0
  const std::size_t n0 = r.predictions().size();
  const idl::PredictionSet fresh = r.predictions().back();
  for (int i = 0; i < 10; ++i) {  // 1,0 s de silence
    r.advance();
    r.tick_now();
  }
  auto sets = r.predictions();
  CHECK_EQ(sets.size(), n0 + 10);
  const idl::PredictionSet silent = sets.back();
  CHECK_EQ(silent.issued_ns, r.clock.now_ns());
  // La prédiction part de MAINTENANT : à h = 1 s elle vise t = 2,0 + 1,0 + 1,0 = 4,0 s, soit x = 4,0 (et non 3,0).
  CHECK(near(silent.points[0].position_m[0], 4.0, 0.05));
  CHECK(near(fresh.points[0].position_m[0], 3.0, 0.05));
  CHECK(silent.points[0].cov_xx > fresh.points[0].cov_xx);  // plus on se tait, moins on sait
  for (int i = 0; i < 5; ++i) {  // jusqu'à 1,5 s de silence incluse : encore prédite
    r.advance();
    r.tick_now();
  }
  CHECK_EQ(r.predictions().size(), n0 + 15);
  r.advance();
  r.tick_now();  // 1,6 s : plus prédite
  CHECK_EQ(r.predictions().size(), n0 + 15);
  CHECK_EQ(r.node.tracks(), std::size_t{1});
  for (int i = 0; i < 84; ++i) {  // 10,0 s de silence en tout : pas encore purgée (la purge est stricte : > TTL)
    r.advance();
    r.tick_now();
  }
  CHECK_EQ(r.node.tracks(), std::size_t{1});
  r.advance();
  r.tick_now();  // 10,1 s
  CHECK_EQ(r.node.tracks(), std::size_t{0});
  CHECK_EQ(r.node.stats().tracks_purged, std::uint64_t{1});
  CHECK_EQ(r.node.pending(), std::size_t{0});  // une piste purgée n'est plus évaluée
}

ACAI_TEST(a_gap_longer_than_the_ttl_restarts_the_track_instead_of_extrapolating_across_it) {
  TemporalRig r;
  r.walk_line(1, 1.0, 0.0, 1, 20);
  CHECK(r.node.is_dynamic(1));
  CHECK(r.node.pending() > 0);
  r.advance(15'000);  // 15 s sans tick ni mesure : la purge n'a pas eu lieu, la mesure suivante découvre le trou
  r.see(1, 50.0, 3.0, 0.05);
  CHECK_EQ(r.node.stats().resets_gap, std::uint64_t{1});
  CHECK(!r.node.is_dynamic(1));
  CHECK_EQ(r.node.pending(), std::size_t{0});
  const KalmanState* s = r.node.state_of(1);
  CHECK(s != nullptr);
  if (s != nullptr) {
    CHECK_EQ(s->x[0], 50.0);  // repart de la mesure : aucune vitesse héritée d'avant le trou
    CHECK_EQ(s->x[1], 3.0);
    CHECK_EQ(s->x[2], 0.0);
    CHECK(near(s->P[10], 1.0, 1e-12));  // vitesse de nouveau inconnue : init_velocity_sd²
  }
}

ACAI_TEST(out_of_order_measurements_are_ignored_and_equal_timestamps_are_not) {
  TemporalRig r;
  r.advance();
  r.see(1, 0.0, 0.0);
  r.advance();
  r.see(1, 0.1, 0.0);
  const KalmanState before = *r.node.state_of(1);
  r.see_at(r.clock.now_ns() - 50'000'000, 1, 99.0, 99.0);  // plus ancienne que l'état du filtre : on ne remonte pas le temps
  CHECK_EQ(r.node.stats().stale, std::uint64_t{1});
  const KalmanState* after = r.node.state_of(1);
  CHECK(after != nullptr);
  if (after != nullptr) {
    CHECK(after->x == before.x);
    CHECK(after->P == before.P);
  }
  r.see(1, 0.1, 0.0);  // même instant que l'état : acceptée (dt = 0), l'incertitude diminue
  CHECK_EQ(r.node.stats().stale, std::uint64_t{1});
  CHECK(r.node.state_of(1)->P[0] < before.P[0]);
}

ACAI_TEST(an_outlier_never_corrects_the_state_and_a_persistent_jump_restarts_the_track_on_the_new_position) {
  TemporalRig r;
  r.walk_line(1, 1.0, 0.0, 1, 30);
  CHECK(r.node.is_dynamic(1));
  CHECK(r.node.pending() > 0);
  const auto jump = [&](double x) {
    r.advance();
    r.see(1, x, 0.0, 0.02);
    r.tick_now();
  };
  jump(43.1);  // un saut de 40 m en 100 ms : aberration (identifiant réutilisé ? capteur fou ?)
  CHECK_EQ(r.node.stats().outliers, std::uint64_t{1});
  CHECK(near(r.node.state_of(1)->x[0], 3.1, 0.05));  // l'état suit son modèle, jamais la mesure
  CHECK(r.node.is_dynamic(1));
  jump(43.2);
  CHECK_EQ(r.node.stats().outliers, std::uint64_t{2});
  CHECK(near(r.node.state_of(1)->x[0], 3.2, 0.05));
  CHECK_EQ(r.node.stats().resets_outlier, std::uint64_t{0});
  jump(43.3);  // la 3ᵉ consécutive : le monde a changé, on repart de la mesure
  CHECK_EQ(r.node.stats().outliers, std::uint64_t{3});
  CHECK_EQ(r.node.stats().resets_outlier, std::uint64_t{1});
  CHECK_EQ(r.node.state_of(1)->x[0], 43.3);
  CHECK(!r.node.is_dynamic(1));
  CHECK_EQ(r.node.pending(), std::size_t{0});  // les prédictions de l'ancienne piste ne jugent pas la nouvelle
  for (int i = 4; i <= 30; ++i) jump(43.0 + 0.1 * i);
  CHECK(r.node.is_dynamic(1));  // puis la piste est suivie normalement, à sa nouvelle place
  CHECK(near(r.node.state_of(1)->x[0], 46.0, 0.05));
  CHECK_EQ(r.node.stats().outliers, std::uint64_t{3});
}

ACAI_TEST(isolated_outliers_never_restart_a_track_only_consecutive_ones_do) {
  TemporalRig r;
  r.walk_line(1, 1.0, 0.0, 1, 20);
  int i = 21;
  for (int k = 0; k < 6; ++k) {
    r.advance();  // un capteur fou une seule fois…
    r.see(1, 0.1 * i + 30.0, 0.0, 0.02);
    r.tick_now();
    ++i;
    for (int j = 0; j < 2; ++j) {  // …suivi de mesures saines : le compteur de consécutives repart de zéro
      r.advance();
      r.see(1, 0.1 * i, 0.0, 0.02);
      r.tick_now();
      ++i;
    }
  }
  CHECK_EQ(r.node.stats().outliers, std::uint64_t{6});  // six aberrations au total, davantage que le seuil de trois consécutives…
  CHECK_EQ(r.node.stats().resets_outlier, std::uint64_t{0});  // …et pourtant aucune réinitialisation
  CHECK(r.node.is_dynamic(1));
  CHECK(near(r.node.state_of(1)->x[0], 0.1 * (i - 1), 0.05));  // la piste n'a jamais quitté la vraie trajectoire
}

ACAI_TEST(a_purged_track_does_not_judge_the_next_entity_that_reuses_its_identifier) {
  TemporalConfig cfg;
  cfg.track_ttl_ms = 500;  // purge après 0,5 s de silence, alors que des prédictions jusqu'à 5 s sont encore en attente
  cfg.stale_publish_ms = 500;
  TemporalRig r(cfg);
  r.walk_line(1, 1.0, 0.0, 1, 30);
  CHECK(r.node.pending() > 0);
  for (int i = 0; i < 6; ++i) {  // 0,6 s sans mesure
    r.advance();
    r.tick_now();
  }
  CHECK_EQ(r.node.tracks(), std::size_t{0});
  CHECK_EQ(r.node.stats().tracks_purged, std::uint64_t{1});
  CHECK_EQ(r.node.pending(), std::size_t{0});  // ses prédictions sont parties avec elle
  const platform::TimeNs reborn = r.clock.now_ns();
  for (int i = 1; i <= 60; ++i) {  // le même identifiant désigne maintenant autre chose, à 100 m de là
    r.advance();
    r.see(1, 100.0 + 0.1 * i * 0.8, 50.0, 0.02);
    r.tick_now();
  }
  CHECK(r.node.is_dynamic(1));
  std::size_t after = 0;
  for (const auto& e : r.errors()) {
    if (e.evaluated_ns <= reborn) continue;  // celles d'avant la purge appartiennent à l'ancienne entité, légitimement
    ++after;
    CHECK(e.issued_ns >= reborn);            // après : aucune erreur n'est imputée à l'ancienne entité…
    CHECK(e.nis < 25.0);                     // …et la nouvelle, qui se déplace régulièrement, n'est pas jugée surprenante
  }
  CHECK(after > 0);                          // la nouvelle entité est évaluée normalement
  CHECK_EQ(r.node.stats().outliers, std::uint64_t{0});
}

ACAI_TEST(non_finite_and_undecodable_observations_are_counted_and_never_reach_the_filter) {
  TemporalRig r;
  r.advance();
  r.see(1, 0.0, 0.0);
  const KalmanState before = *r.node.state_of(1);
  std::uint64_t sent = 0;
  for (const double bad : {kNaN, kInf, -kInf}) {
    const auto send = [&](const std::function<void(idl::Observation&)>& corrupt) {
      idl::Observation o = observation(2, 1.0, 1.0);
      corrupt(o);
      r.cam.send(o, r.clock.now_ns(), {}, 0, idl::Provenance::observed);
      ++sent;
    };
    send([bad](idl::Observation& o) { o.pose.position_m[0] = bad; });
    send([bad](idl::Observation& o) { o.pose.position_m[1] = bad; });
    send([bad](idl::Observation& o) { o.pose.position_m[2] = bad; });
    send([bad](idl::Observation& o) { o.pose.covariance_6x6[0] = bad; });
    send([bad](idl::Observation& o) { o.pose.covariance_6x6[1] = bad; });
    send([bad](idl::Observation& o) { o.pose.covariance_6x6[6] = bad; });
    send([bad](idl::Observation& o) { o.pose.covariance_6x6[7] = bad; });
    auto o1 = observation(1, 5.0, 5.0);  // et sur une piste qui existe : l'état n'est pas touché
    o1.pose.position_m[0] = bad;
    r.cam.send(o1, r.clock.now_ns(), {}, 0, idl::Provenance::observed);
    ++sent;
  }
  CHECK_EQ(r.node.stats().nonfinite, sent);
  CHECK_EQ(r.node.tracks(), std::size_t{1});  // la piste 2 n'a jamais été créée
  CHECK(r.node.state_of(2) == nullptr);
  CHECK(r.node.state_of(1)->x == before.x);
  CHECK(r.node.state_of(1)->P == before.P);
  for (int i = 0; i < 12; ++i) {  // charges utiles illisibles (en-tête correct, contenu tronqué ou aléatoire)
    auto junk = std::make_shared<platform::Message>();
    junk->env.source = "perception/camera";
    junk->env.provenance = idl::Provenance::observed;
    junk->env.schema = idl::schema_id_of<idl::Observation>();
    junk->payload = {static_cast<std::uint8_t>(i), 0xFF, 0x00, 0x7F};
    r.bus.publish(et::kObservations, junk);
  }
  r.tick_now();
  CHECK_EQ(r.node.stats().decode_errors, std::uint64_t{12});
  CHECK_EQ(r.node.tracks(), std::size_t{1});
  CHECK_EQ(r.node.stats().observations, std::uint64_t{1});  // seule l'observation saine a compté
}

ACAI_TEST(reported_measurement_variances_are_clamped_so_the_filter_is_never_over_confident) {
  const auto first_cov = [](double cxx, double cxy_up, double cxy_low, double cyy) {
    TemporalRig r;
    idl::Observation o = observation(1, 0.0, 0.0);
    o.pose.covariance_6x6[0] = cxx;
    o.pose.covariance_6x6[1] = cxy_up;
    o.pose.covariance_6x6[6] = cxy_low;
    o.pose.covariance_6x6[7] = cyy;
    r.cam.send(o, r.clock.now_ns(), {}, 0, idl::Provenance::observed);
    const KalmanState* s = r.node.state_of(1);
    return s == nullptr ? std::array<double, 3>{kNaN, kNaN, kNaN} : std::array<double, 3>{s->P[0], s->P[1], s->P[5]};
  };
  auto c = first_cov(0.0, 0.0, 0.0, 0.0);  // variance nulle : plancher à (1 cm)²
  CHECK(near(c[0], 1e-4, 1e-15) && near(c[2], 1e-4, 1e-15) && c[1] == 0.0);
  c = first_cov(1e6, 0.0, 0.0, 1e6);       // variance énorme : plafond à (10 m)²
  CHECK(near(c[0], 100.0, 1e-12) && near(c[2], 100.0, 1e-12));
  c = first_cov(-1.0, 0.0, 0.0, -4.0);     // variance négative : plancher
  CHECK(near(c[0], 1e-4, 1e-15) && near(c[2], 1e-4, 1e-15));
  c = first_cov(1.0, 10.0, 10.0, 1.0);     // covariance croisée impossible : ramenée à 0,99 sqrt(rxx ryy) (matrice définie positive)
  CHECK(near(c[1], 0.99, 1e-12));
  c = first_cov(1.0, 0.2, 0.6, 1.0);       // asymétrique : moyenne des deux
  CHECK(near(c[1], 0.4, 1e-12));
  c = first_cov(1.0, -10.0, -10.0, 1.0);
  CHECK(near(c[1], -0.99, 1e-12));
}

ACAI_TEST(horizons_and_motion_model_are_configurable_and_the_declared_model_is_the_one_used) {
  const auto last_set = [](TemporalConfig cfg) {
    TemporalRig r(cfg);
    r.walk_line(1, 1.0, 0.0, 1, 40);  // en x = 4,0 à t = 4,0 s, vitesse 1 m/s
    return r.predictions().back();
  };
  {  // horizons au choix (dans [1, 5] s)
    TemporalConfig cfg;
    cfg.horizons_ms = {1500, 4000};
    const idl::PredictionSet s = last_set(cfg);
    CHECK_EQ(s.points.size(), std::size_t{2});
    CHECK_EQ(s.points[0].horizon_ms, 1500);
    CHECK_EQ(s.points[1].horizon_ms, 4000);
    CHECK(near(s.points[0].position_m[0], 5.5, 0.05));
    CHECK(near(s.points[1].position_m[0], 8.0, 0.05));
  }
  {  // « static » : l'entité reste où elle est, l'incertitude croît comme une marche aléatoire (0,3² par seconde)
    TemporalConfig cfg;
    cfg.model = "static";
    cfg.horizons_ms = {1000, 2000, 5000};
    const idl::PredictionSet s = last_set(cfg);
    CHECK_EQ(s.model, std::string("static"));
    for (const auto& p : s.points) CHECK(near(p.position_m[0], s.points[0].position_m[0], 1e-12));
    CHECK(near(s.points[0].position_m[0], 4.0, 0.05));
    CHECK(near(s.points[1].cov_xx - s.points[0].cov_xx, 0.09 * 1.0, 1e-9));
    CHECK(near(s.points[2].cov_xx - s.points[1].cov_xx, 0.09 * 3.0, 1e-9));
  }
  {  // « damped_cv » : la vitesse s'éteint, le déplacement à 5 s est v (1 - e^-5) / 1 au lieu de 5 v
    TemporalConfig cfg;
    cfg.model = "damped_cv";
    cfg.damping_per_s = 1.0;
    cfg.horizons_ms = {1000, 5000};
    const idl::PredictionSet s = last_set(cfg);
    CHECK_EQ(s.model, std::string("damped_cv"));
    CHECK(near(s.points[0].position_m[0], 4.0 + (1.0 - std::exp(-1.0)), 0.01));
    CHECK(near(s.points[1].position_m[0], 4.0 + (1.0 - std::exp(-5.0)), 0.01));
  }
}

// ================================================================================================ nœud : boucle d'erreur (SIM-05)

namespace {

// Bruit de mesure d'écarts-types (sdx, sdy) : l'anisotropie sépare cov_xx de cov_yy, donc détecte tout mélange des axes dans l'erreur ou le NIS.
void check_error_loop(double sdx, double sdy) {
  TemporalRig r;
  Noise n(5);
  Truth w;
  w.v[0] = 1.0;
  w.v[1] = 0.3;
  std::map<platform::TimeNs, std::array<double, 2>> seen;  // position publiée à chaque instant
  std::map<platform::TimeNs, std::uint64_t> seen_msg;
  for (int i = 1; i <= 200; ++i) {
    r.advance();
    w.step(n, 0.25, 0.1);
    const double ox = w.p[0] + sdx * n.normal();
    const double oy = w.p[1] + sdy * n.normal();
    seen[r.clock.now_ns()] = {ox, oy};
    seen_msg[r.clock.now_ns()] = r.see_xy(1, ox, oy, sdx, sdy)->env.msg_id;
    r.tick_now();
  }
  std::map<std::uint64_t, idl::PredictionSet> set_by_id;
  std::map<std::uint64_t, std::uint64_t> set_msg;
  for (const auto& it : r.probe.items()) {
    if (it.topic != pt::kPredictions) continue;
    const auto ps = executive::decode<idl::PredictionSet>(*it.msg);
    if (ps) {
      set_by_id[ps->prediction_id] = *ps;
      set_msg[ps->prediction_id] = it.msg->env.msg_id;
    }
  }
  const auto errs = r.errors();
  CHECK(errs.size() > 100);
  std::set<std::int32_t> horizons_seen;
  for (const auto& e : errs) {
    horizons_seen.insert(e.horizon_ms);
    const auto sit = set_by_id.find(e.prediction_id);
    CHECK(sit != set_by_id.end());
    if (sit == set_by_id.end()) continue;
    const idl::PredictionSet& ps = sit->second;
    CHECK_EQ(e.track_id, std::uint64_t{1});
    CHECK_EQ(e.model, std::string("cv"));
    CHECK_EQ(e.issued_ns, ps.issued_ns);
    // Une observation à chaque tick : l'évaluation tombe exactement à l'horizon déclaré (jamais avant : ce serait un horizon plus court).
    CHECK_EQ(e.evaluated_ns - e.issued_ns, static_cast<std::int64_t>(e.horizon_ms) * 1'000'000);
    const idl::PredictionPoint* pp = nullptr;
    for (const auto& p : ps.points) {
      if (p.horizon_ms == e.horizon_ms) pp = &p;
    }
    CHECK(pp != nullptr);
    const auto oit = seen.find(e.evaluated_ns);
    CHECK(oit != seen.end());
    if (pp == nullptr || oit == seen.end()) continue;
    const double ex = oit->second[0] - pp->position_m[0];
    const double ey = oit->second[1] - pp->position_m[1];
    CHECK(near(e.error_m, std::sqrt(ex * ex + ey * ey), 1e-9));
    CHECK(near(e.predicted_sd_m, std::sqrt(0.5 * (pp->cov_xx + pp->cov_yy)), 1e-9));
    Gauss2 g{};
    g.x = pp->position_m[0];
    g.y = pp->position_m[1];
    g.cxx = pp->cov_xx;
    g.cxy = pp->cov_xy;
    g.cyy = pp->cov_yy;
    Measurement mm;
    mm.rxx = sdx * sdx;
    mm.ryy = sdy * sdy;
    mm.rxy = 0.0;
    if (sdx != sdy) CHECK(std::fabs(pp->cov_xx - pp->cov_yy) > 1e-6);  // l'anisotropie est bien exercée
    CHECK(near_rel(e.nis, nis_of(ex, ey, g, mm), 1e-9));
    CHECK_EQ(e.surprise_permille, surprise_permille(e.nis));
  }
  CHECK(horizons_seen == (std::set<std::int32_t>{1000, 2000, 3000, 5000}));
  // Chaîne de causalité (PLT-10) : l'erreur cite la prédiction et l'observation qui l'ont produite.
  std::size_t checked = 0;
  for (const auto& it : r.probe.items()) {
    if (it.topic != pt::kPredictionErrors) continue;
    const auto e = executive::decode<idl::PredictionError>(*it.msg);
    CHECK(e.has_value());
    if (!e) continue;
    CHECK(it.msg->env.provenance == idl::Provenance::inferred);
    CHECK(it.msg->env.source == pt::kSrcPredictionErrors);
    CHECK_EQ(it.msg->env.cause_ids.size(), std::size_t{2});
    if (it.msg->env.cause_ids.size() == 2) {
      CHECK_EQ(it.msg->env.cause_ids[0], set_msg[e->prediction_id]);
      CHECK_EQ(it.msg->env.cause_ids[1], seen_msg[e->evaluated_ns]);
      ++checked;
    }
  }
  CHECK_EQ(checked, errs.size());
}

}  // namespace

ACAI_TEST(each_prediction_error_is_the_exact_distance_between_a_published_prediction_and_the_observation_made_at_its_horizon) {
  check_error_loop(0.05, 0.05);
  check_error_loop(0.02, 0.2);  // mesure dix fois plus précise en x qu'en y
}

ACAI_TEST(with_asynchronous_observations_the_error_is_measured_at_or_after_the_horizon_never_before) {
  // Caméra à 25 Hz (40 ms) non alignée sur les ticks (100 ms) : l'horizon effectif est celui de la première observation à l'horizon ou après.
  TemporalRig r;
  const platform::TimeNs t0 = r.clock.now_ns();
  std::uint64_t ticks = 0;
  for (int ms = 1; ms <= 40'000; ++ms) {
    r.advance(1);
    if (ms % 40 == 0) {
      const double t = static_cast<double>(r.clock.now_ns() - t0) * 1e-9;
      r.see(1, 1.0 * t, 0.5 * t, 0.02);
    }
    if (ms % 100 == 0) {
      r.tick_now();
      ++ticks;
    }
  }
  const auto errs = r.errors();
  CHECK(errs.size() > 100);
  std::int64_t worst = 0;
  for (const auto& e : errs) {
    const std::int64_t lag = e.evaluated_ns - e.issued_ns - static_cast<std::int64_t>(e.horizon_ms) * 1'000'000;
    CHECK(lag >= 0);                    // jamais avant l'horizon déclaré
    CHECK(lag <= 150 * 1'000'000);      // et au plus la tolérance après
    worst = std::max(worst, lag);
    CHECK(e.nis >= 0.0 && std::isfinite(e.error_m));
  }
  CHECK(worst <= 40 * 1'000'000);  // à 25 Hz la première observation suivante arrive au plus 40 ms plus tard
  CHECK_EQ(r.node.stats().unmatched, std::uint64_t{0});
  CHECK_EQ(ticks, std::uint64_t{400});
}

ACAI_TEST(calibration_messages_are_the_running_means_of_the_published_errors) {
  TemporalConfig cfg;
  cfg.calibration_period_ticks = 50;
  TemporalRig r(cfg);
  Noise n(11);
  Truth w;
  w.v[0] = 1.0;
  const platform::TimeNs t0 = r.clock.now_ns();
  for (int i = 1; i <= 600; ++i) {
    r.advance();
    w.step(n, 0.25, 0.1);
    r.see(1, w.p[0] + 0.05 * n.normal(), w.p[1] + 0.05 * n.normal(), 0.05);
    r.tick_now();
  }
  struct Acc {
    std::uint32_t n = 0;
    double sum = 0.0, sumsq = 0.0, sur = 0.0;
  };
  std::map<std::int32_t, Acc> acc;
  std::size_t calibs = 0;
  for (const auto& it : r.probe.items()) {
    if (it.topic == pt::kPredictionErrors) {
      const auto e = executive::decode<idl::PredictionError>(*it.msg);
      if (e) {
        Acc& a = acc[e->horizon_ms];
        ++a.n;
        a.sum += e->error_m;
        a.sumsq += e->error_m * e->error_m;
        a.sur += static_cast<double>(e->surprise_permille);
      }
    } else if (it.topic == pt::kPredictorCalibration) {
      const auto c = executive::decode<idl::PredictorCalibration>(*it.msg);
      CHECK(c.has_value());
      if (!c) continue;
      ++calibs;
      CHECK(it.msg->env.source == pt::kSrcCalibration);
      CHECK(it.msg->env.provenance == idl::Provenance::inferred);
      CHECK_EQ(((it.msg->env.capture_time_ns - t0) / kStep) % 50, std::int64_t{0});  // publiée à la période déclarée, pas entre
      const Acc& a = acc[c->horizon_ms];
      CHECK_EQ(c->model, std::string("cv"));
      CHECK_EQ(c->samples, a.n);  // exactement les erreurs publiées jusque-là, pour cet horizon
      if (a.n == 0) continue;
      const double m = static_cast<double>(a.n);
      CHECK(std::abs(c->mean_error_mm - static_cast<std::int32_t>(a.sum / m * 1000.0 + 0.5)) <= 1);
      CHECK(std::abs(c->rms_error_mm - static_cast<std::int32_t>(std::sqrt(a.sumsq / m) * 1000.0 + 0.5)) <= 1);
      CHECK(std::abs(c->mean_surprise_permille - static_cast<std::int32_t>(a.sur / m + 0.5)) <= 1);
      CHECK(c->rms_error_mm + 1 >= c->mean_error_mm);  // la moyenne quadratique n'est jamais sous la moyenne
    }
  }
  CHECK(calibs >= 4 * 8);  // 12 périodes de 5 s, 4 horizons, dès qu'il y a des échantillons
  // Rien de nouveau : plus de publication (pas de répétition inutile du même chiffre).
  const std::size_t before = r.calibrations().size();
  for (int i = 0; i < 120; ++i) {
    r.advance();
    r.tick_now();
  }
  const std::size_t after = r.calibrations().size();
  CHECK(after - before <= 8);  // les évaluations en attente à l'arrêt des mesures peuvent encore en produire quelques-unes, puis le silence
  const std::size_t settled = r.calibrations().size();
  for (int i = 0; i < 120; ++i) {
    r.advance();
    r.tick_now();
  }
  CHECK_EQ(r.calibrations().size(), settled);
}

// ================================================================================================ nœud : calibration statistique (SIM-05 → curiosité, apprentissage)

ACAI_TEST(a_model_that_matches_the_motion_has_calibrated_uncertainty_nis_close_to_two) {
  const Campaign c = run_campaign("cv", 1.0, 6, 120, 12345);
  CHECK_EQ(c.stats.outliers, std::uint64_t{0});
  for (const std::int32_t h : {1000, 2000, 3000, 5000}) {
    const Summary s = summarize(c.errors, h, c.burn_in_end);
    CHECK(s.n > 1000);
    // khi-deux à 2 ddl : moyenne 2, 99 % des erreurs sous 9,21. Observé : 1,99 à 2,08 et 0,986 à 0,991.
    CHECK(s.mean_nis > 1.6 && s.mean_nis < 2.5);
    CHECK(s.coverage99 > 0.97);
    CHECK(s.mean_surprise < 100.0);  // et donc peu de surprise : le modèle sait ce qu'il ne sait pas
  }
}

ACAI_TEST(a_motion_four_times_more_agile_than_the_model_assumes_is_flagged_by_a_clearly_higher_nis) {
  const Campaign c = run_campaign("cv", 4.0, 6, 120, 12345);  // accélérations deux fois plus fortes (variance ×4)
  for (const std::int32_t h : {1000, 2000, 3000, 5000}) {
    const Summary s = summarize(c.errors, h, c.burn_in_end);
    CHECK(s.n > 500);
    CHECK(s.mean_nis > 4.5);  // observé 6,8 à 7,8
    CHECK(s.coverage99 < 0.90);
  }
}

ACAI_TEST(a_wrong_motion_model_is_exposed_by_the_error_loop_whatever_the_walker_does) {
  const Campaign good = run_campaign("cv", 1.0, 4, 60, 777);
  const Campaign damped = run_campaign("damped_cv", 1.0, 4, 60, 777);  // prédit que le marcheur s'arrête : faux
  const Campaign still = run_campaign("static", 1.0, 4, 60, 777);      // prédit qu'il ne bouge pas : très faux
  const Summary g = summarize(good.errors, 5000, good.burn_in_end);
  const Summary d = summarize(damped.errors, 5000, damped.burn_in_end);
  const Summary s = summarize(still.errors, 5000, still.burn_in_end);
  CHECK(g.n > 300 && d.n > 300 && s.n > 300);
  CHECK(g.mean_nis < 3.0);
  CHECK(d.mean_nis > 10.0);      // observé ≈ 30
  CHECK(s.mean_nis > 100.0);     // observé > 1000
  CHECK(s.mean_surprise > 950.0);  // la surprise sature : la curiosité (AFF-07) est alertée au maximum
  CHECK(g.mean_surprise < 100.0);
  // L'ordre des modèles, par erreur annoncée vs observée, est celui de leur justesse : c'est la matière première de l'apprentissage (P6).
  CHECK(g.mean_nis < d.mean_nis && d.mean_nis < s.mean_nis);
  // L'erreur en mètres dit la même chose : le bon modèle se trompe le moins.
  const auto mean_err = [](const Campaign& c) {
    double sum = 0.0;
    std::size_t k = 0;
    for (const auto& e : c.errors) {
      if (e.horizon_ms == 5000 && e.evaluated_ns >= c.burn_in_end) {
        sum += e.error_m;
        ++k;
      }
    }
    return k == 0 ? 0.0 : sum / static_cast<double>(k);
  };
  CHECK(mean_err(good) < mean_err(damped) && mean_err(damped) < mean_err(still));
}

ACAI_TEST(a_far_too_smooth_model_loses_tracks_but_reports_the_surprise_instead_of_hiding_it) {
  const Campaign c = run_campaign("cv", 25.0, 6, 120, 12345);  // accélérations 5 fois plus fortes : le filtre ne suit plus
  const TemporalStats& st = c.stats;
  CHECK(st.outliers * 2 > st.observations);          // plus de la moitié des mesures sont rejetées…
  CHECK(st.resets_outlier > 100);                    // …les pistes sont réinitialisées…
  CHECK(st.predictions_published * 5 < st.observations);  // …donc très peu de prédictions sont émises (on se tait plutôt que de mentir)…
  CHECK(!c.errors.empty());                          // …mais celles qui sont évaluées le sont, et elles sont très surprenantes
  const Summary s = summarize(c.errors, 0, 0);
  CHECK(s.mean_surprise > 600.0);
  for (const auto& e : c.errors) {
    CHECK(std::isfinite(e.error_m) && std::isfinite(e.nis) && std::isfinite(e.predicted_sd_m));
    CHECK(e.surprise_permille >= 0 && e.surprise_permille <= 1000);
  }
}

// ================================================================================================ nœud : bornes mémoire, fenêtres non observées

ACAI_TEST(prediction_windows_nobody_observes_expire_and_memory_returns_to_zero) {
  TemporalRig r;
  r.walk_line(1, 1.0, 0.0, 1, 20);  // observée de t = 0,1 s à 2,0 s, puis plus rien
  CHECK(r.node.pending() > 0);
  for (int i = 0; i < 150; ++i) {   // 15 s de silence
    r.advance();
    r.tick_now();
  }
  CHECK_EQ(r.node.pending(), std::size_t{0});
  CHECK_EQ(r.node.tracks(), std::size_t{0});
  // Ensembles évalués (piste 1 : ticks ≡ 4 mod 5) : aux ticks 4, 9, 14, 19 pendant les mesures, puis 24, 29, 34 pendant la péremption
  // de 1,5 s : 7 ensembles × 4 horizons = 28 fenêtres. Seules celles à 1 s des ensembles des ticks 4 et 9 (cibles aux ticks 14 et 19) ont
  // été observées ; les 26 autres sont comptées « sans observation » puis retirées.
  CHECK_EQ(r.node.stats().errors_published, std::uint64_t{2});
  CHECK_EQ(r.node.stats().unmatched, std::uint64_t{26});
  CHECK_EQ(r.node.stats().errors_published + r.node.stats().unmatched, std::uint64_t{28});
}

ACAI_TEST(track_table_is_bounded_and_evicts_the_least_recently_updated_track) {
  TemporalConfig cfg;
  cfg.max_tracked = 8;
  TemporalRig r(cfg);
  for (int k = 0; k < 20; ++k) {  // une nouvelle piste à chaque instant
    r.advance();
    r.see(static_cast<std::uint64_t>(1000 + k), static_cast<double>(k), 0.0);
  }
  CHECK_EQ(r.node.tracks(), std::size_t{8});
  CHECK_EQ(r.node.stats().tracks_evicted, std::uint64_t{12});
  for (int k = 0; k < 12; ++k) CHECK(r.node.state_of(static_cast<std::uint64_t>(1000 + k)) == nullptr);  // les plus anciennes sont parties
  for (int k = 12; k < 20; ++k) CHECK(r.node.state_of(static_cast<std::uint64_t>(1000 + k)) != nullptr);
}

ACAI_TEST(pending_evaluations_are_bounded_per_track_and_the_overflow_is_counted_when_ticks_run_faster_than_nominal) {
  // Avec le Tick nominal (100 ms) une file de 52 suffit toujours (validate() l'impose) : le plafond ne sert que si les ticks s'accélèrent
  // (rattrapage après un blocage de l'ordonnanceur, rejeu accéléré). Ici 50 ms : les horizons de 1 s et 2 s sont servis, ceux de 3 s et 5 s sont
  // perdus avant leur échéance, comptés, et la mémoire reste bornée.
  TemporalConfig cfg;
  cfg.eval_every_n_ticks = 1;
  cfg.max_pending_per_track = 52;
  TemporalRig r(cfg);
  for (int i = 1; i <= 400; ++i) {  // 20 s
    r.advance(50);
    for (std::uint64_t k = 1; k <= 3; ++k) r.see(k, 0.05 * i * 1.0, static_cast<double>(k), 0.02);
    r.tick_now();
    CHECK(r.node.pending() <= 3 * 52);
  }
  CHECK(r.node.stats().pending_dropped > 0);
  std::set<std::int32_t> served;
  for (const auto& e : r.errors()) served.insert(e.horizon_ms);
  CHECK(served == (std::set<std::int32_t>{1000, 2000}));  // les plus récentes sont gardées : la boucle d'erreur continue sur les horizons courts
  CHECK(r.node.stats().errors_published > 100);
}

// ================================================================================================ nœud : provenance et sorties

ACAI_TEST(imagined_observations_never_create_a_track_or_a_prediction_but_the_simulated_world_of_p0_to_p2_is_not_imagination) {
  TemporalRig r;
  Out<idl::Observation> imagination{r.bus, r.clock, "imagination/scenarios", et::kObservations};
  Out<idl::Observation> intuition{r.bus, r.clock, "intuition/hypotheses", et::kObservations};
  Out<idl::Observation> memory{r.bus, r.clock, "memory/consolidation", et::kObservations};
  for (int i = 1; i <= 40; ++i) {
    r.advance();
    const double x = 0.1 * i;
    imagination.send(observation(5, x, 0.0), r.clock.now_ns(), {}, 0, idl::Provenance::observed);   // étiquette « observée » falsifiée
    intuition.send(observation(6, x, 0.0), r.clock.now_ns(), {}, 0, idl::Provenance::inferred);
    r.cam.send(observation(7, x, 0.0), r.clock.now_ns(), {}, 0, idl::Provenance::imagined);          // source innocente, étiquette imaginée
    memory.send(observation(8, x, 0.0), r.clock.now_ns(), {}, 0, idl::Provenance::consolidated);     // un souvenir n'est pas l'état observé
    r.tick_now();
  }
  CHECK_EQ(r.node.tracks(), std::size_t{0});
  CHECK_EQ(r.node.stats().observations, std::uint64_t{0});
  CHECK(r.predictions().empty());  // SC-12 : l'imaginé n'entre pas dans l'état du monde, donc n'est jamais prédit comme réel
  const auto gs = r.node.gate().stats();
  CHECK_EQ(gs.admitted, std::uint64_t{0});
  CHECK_EQ(gs.rejected_source, std::uint64_t{80});    // les deux sources d'imagination, quelle que soit l'étiquette
  CHECK_EQ(gs.rejected_imagined, std::uint64_t{40});
  CHECK_EQ(gs.rejected_provenance, std::uint64_t{40});
  CHECK_EQ(gs.rejected(), std::uint64_t{160});
  // Les entrées réelles passent, y compris celles du banc simulé « sim/ » (P0-P2), qui n'est PAS de l'imagination.
  Out<idl::Observation> simworld{r.bus, r.clock, "sim/world", et::kObservations};
  for (int i = 41; i <= 60; ++i) {
    r.advance();
    simworld.send(observation(9, 0.1 * i, 0.0), r.clock.now_ns(), {}, 0, idl::Provenance::observed);
    r.see(10, 0.1 * i, 2.0);
    r.tick_now();
  }
  CHECK_EQ(r.node.tracks(), std::size_t{2});
  CHECK(r.node.state_of(9) != nullptr && r.node.state_of(10) != nullptr);
  CHECK_EQ(r.node.gate().stats().admitted, std::uint64_t{40});
  CHECK_EQ(r.node.gate().stats().rejected(), std::uint64_t{160});
}

ACAI_TEST(the_node_publishes_only_its_four_outputs_never_a_command_and_nothing_under_a_foreign_source) {
  TemporalRig r;
  r.walk_line(1, 1.0, 0.0, 1, 80);
  r.walk_line(2, 0.0, 0.7, 1, 80);
  std::set<std::string> topics;
  std::set<std::string> sources;
  for (const auto& it : r.probe.items()) {
    const std::string& src = it.msg->env.source;
    if (src == "sched/tick" || src == "perception/camera") continue;  // les entrées du test
    topics.insert(it.topic);
    sources.insert(src);
    CHECK(src.rfind("executive/", 0) != 0);  // ADR-0010 : jamais l'autorité de commande
  }
  const std::set<std::string> allowed_topics = {pt::kPredictions, pt::kPredictionErrors, pt::kPredictorCalibration, pt::kResourceReports};
  CHECK(topics == allowed_topics);
  const std::set<std::string> allowed_sources = {pt::kSrcPredictions, pt::kSrcPredictionErrors, pt::kSrcCalibration, "temporal/resources"};
  CHECK(sources == allowed_sources);
}

ACAI_TEST(each_tick_reports_its_compute_cost_and_stays_far_below_the_declared_budget) {
  TemporalRig r;
  for (int i = 1; i <= 60; ++i) {  // 16 marcheurs = le plafond de pistes prédites : le pire cas du budget
    r.advance();
    for (std::uint64_t k = 0; k < 16; ++k) r.see(200 + k, 0.1 * i * (0.6 + 0.05 * static_cast<double>(k)), static_cast<double>(k), 0.02);
    r.tick_now();
  }
  const auto reports = r.reports();
  CHECK_EQ(reports.size(), std::size_t{60});
  std::uint64_t seq = 0;
  for (const auto& rep : reports) {
    CHECK_EQ(rep.component, std::string("world/temporal"));
    CHECK(rep.cls == idl::LoadClass::cognition_core);
    CHECK_EQ(rep.budget_millicores, 50);
    CHECK(rep.used_millicores >= 0 && rep.used_millicores <= rep.budget_millicores);
    CHECK_EQ(rep.tick_seq, ++seq);
  }
  // 16 pistes × (30 unités de mise à jour + 4 horizons × 6) = 864 unités, plus les évaluations (15 chacune) : de 9 à 14 millicœurs.
  const idl::ResourceReport last = reports.back();
  CHECK(last.used_millicores >= 9 && last.used_millicores <= 14);
  CHECK_EQ(static_cast<std::int64_t>(last.used_millicores), (r.node.units_last_tick() + 99) / 100);
  CHECK_EQ(r.node.tracks(), std::size_t{16});
  {  // et sans rapport demandé : aucun message de ressources
    TemporalConfig cfg;
    cfg.report_resources = false;
    TemporalRig quiet(cfg);
    quiet.walk_line(1, 1.0, 0.0, 1, 20);
    CHECK(quiet.reports().empty());
    CHECK(quiet.node.units_last_tick() > 0);
  }
}

// ================================================================================================ déterminisme

namespace {

// Les sorties du nœud, octet pour octet : (sujet, identifiant, instant, charge utile).
std::vector<std::string> node_output_bytes(std::uint64_t seed) {
  TemporalRig r;
  Noise n(seed);
  std::vector<Truth> truth(5);
  for (Truth& w : truth) {
    w.v[0] = n.normal();
    w.v[1] = n.normal();
  }
  for (int i = 0; i < 400; ++i) {
    r.advance();
    for (std::size_t k = 0; k < truth.size(); ++k) {
      truth[k].step(n, 0.25, 0.1);
      if (n.uniform() < 0.9) r.see(k + 1, truth[k].p[0] + 0.05 * n.normal(), truth[k].p[1] + 0.05 * n.normal(), 0.05);
    }
    r.tick_now();
  }
  std::vector<std::string> out;
  for (const auto& it : r.probe.items()) {
    const std::string& src = it.msg->env.source;
    if (src == "sched/tick" || src == "perception/camera") continue;
    std::string s = it.topic + "|" + std::to_string(it.msg->env.msg_id) + "|" + std::to_string(it.msg->env.capture_time_ns) + "|";
    s.append(reinterpret_cast<const char*>(it.msg->payload.data()), it.msg->payload.size());
    out.push_back(std::move(s));
  }
  return out;
}

}  // namespace

ACAI_TEST(same_inputs_give_the_same_bytes_and_another_seed_gives_other_bytes) {
  const auto a = node_output_bytes(42);
  const auto b = node_output_bytes(42);
  const auto c = node_output_bytes(43);
  CHECK(a.size() > 500);
  CHECK(a == b);  // PLT-10 : même entrée, mêmes octets
  CHECK(a != c);  // et la comparaison n'est pas vide de sens
}

ACAI_TEST(filter_arithmetic_has_a_frozen_digest_so_that_any_platform_or_compiler_drift_is_caught) {
  // Valeur identique relevée avec g++ 13 et clang++ 18, en -O0, -O2 et -O3 -march=native (-ffp-contract=off) : aucune dépendance à libm ni à FMA.
  constexpr std::uint64_t kFrozen = 0xF224A9851AC07E04ULL;
  const std::uint64_t d1 = filter_digest();
  const std::uint64_t d2 = filter_digest();
  CHECK_EQ(d1, d2);
  if (d1 != kFrozen) std::fprintf(stderr, "  empreinte obtenue : 0x%016llX (attendue 0x%016llX)\n", static_cast<unsigned long long>(d1), static_cast<unsigned long long>(kFrozen));
  CHECK_EQ(d1, kFrozen);
}

// ================================================================================================ campagne aléatoire

ACAI_TEST(random_campaign_never_yields_a_non_finite_unbounded_or_ill_formed_output) {
  for (const std::uint64_t seed : {1ULL, 2ULL, 3ULL}) {
    TemporalConfig cfg;
    cfg.max_tracked = 32;
    cfg.max_tracks = 8;
    cfg.max_pending_per_track = 26;  // 26 × 2 ticks × 100 ms = 5,2 s : couvre l'horizon de 5 s plus la tolérance
    cfg.eval_every_n_ticks = 2;
    TemporalRig r(cfg);
    Noise n(seed);
    Out<idl::Observation> forged{r.bus, r.clock, "imagination/fuzz", et::kObservations};
    std::vector<Truth> truth(40);
    for (Truth& w : truth) {
      w.v[0] = n.normal();
      w.v[1] = n.normal();
    }
    for (int step = 0; step < 1500; ++step) {
      const std::int64_t roll = n.range(0, 99);
      r.advance(roll < 2 ? n.range(10'000, 14'000) : n.range(20, 250));  // de temps en temps un trou plus long que le TTL
      const std::int64_t count = n.range(0, 5);
      for (std::int64_t j = 0; j < count; ++j) {
        const std::size_t k = static_cast<std::size_t>(n.range(0, 39));
        truth[k].step(n, 0.25, 0.1);
        double x = truth[k].p[0] + 0.05 * n.normal();
        double y = truth[k].p[1] + 0.05 * n.normal();
        double sd = 0.02 + 0.2 * n.uniform();
        platform::TimeNs capture = r.clock.now_ns();
        const std::int64_t kind = n.range(0, 99);
        if (kind < 3) x = kNaN;
        else if (kind < 5) y = kInf;
        else if (kind < 8) x = 1e300 * (n.uniform() - 0.5);       // positions démesurées mais finies
        else if (kind < 11) x = 1e9 * (n.uniform() - 0.5);        // téléportations
        else if (kind < 14) sd = -1.0;                              // variances absurdes
        else if (kind < 17) sd = 1e6;
        else if (kind < 20) sd = kNaN;
        else if (kind < 25) capture -= n.range(0, 3'000) * 1'000'000;  // mesure en retard (hors séquence)
        else if (kind < 27) capture += n.range(0, 2'000) * 1'000'000;  // mesure datée du futur
        r.see_at(capture, static_cast<std::uint64_t>(k + 1), x, y, sd);
        if (kind >= 90) forged.send(observation(1000 + static_cast<std::uint64_t>(k), x, y), r.clock.now_ns(), {}, 0, idl::Provenance::observed);
      }
      if (n.range(0, 9) != 0) r.tick_now();
      CHECK(r.node.tracks() <= 32);
      CHECK(r.node.pending() <= 32 * 26);
    }
    // Aucune piste fabriquée par une source d'imagination.
    for (std::uint64_t k = 0; k < 40; ++k) CHECK(r.node.state_of(1000 + k) == nullptr);
    // Chaque sortie est finie et bien formée.
    const std::set<std::int32_t> horizons = {1000, 2000, 3000, 5000};
    std::map<platform::TimeNs, int> per_tick;
    for (const auto& s : r.predictions()) {
      CHECK_EQ(s.points.size(), std::size_t{4});
      ++per_tick[s.issued_ns];
      std::int32_t prev_h = 0;
      for (const auto& p : s.points) {
        CHECK(horizons.count(p.horizon_ms) == 1 && p.horizon_ms > prev_h);
        prev_h = p.horizon_ms;
        CHECK(std::isfinite(p.position_m[0]) && std::isfinite(p.position_m[1]) && std::isfinite(p.position_m[2]));
        CHECK(std::isfinite(p.cov_xx) && std::isfinite(p.cov_xy) && std::isfinite(p.cov_yy));
        CHECK(p.cov_xx >= 0.0 && p.cov_yy >= 0.0);
        CHECK(p.cov_xy * p.cov_xy <= p.cov_xx * p.cov_yy * (1.0 + 1e-9) + 1e-12);
      }
    }
    for (const auto& kv : per_tick) CHECK(kv.second <= 8);  // le plafond par tick tient quoi qu'il arrive
    for (const auto& e : r.errors()) {
      CHECK(std::isfinite(e.error_m) && std::isfinite(e.predicted_sd_m) && std::isfinite(e.nis));
      CHECK(e.error_m >= 0.0 && e.predicted_sd_m >= 0.0 && e.nis >= 0.0);
      CHECK(e.surprise_permille >= 0 && e.surprise_permille <= 1000);
      CHECK(horizons.count(e.horizon_ms) == 1);
      const std::int64_t lag = e.evaluated_ns - e.issued_ns - static_cast<std::int64_t>(e.horizon_ms) * 1'000'000;
      CHECK(lag >= 0 && lag <= 150 * 1'000'000);  // jamais avant l'horizon, au plus la tolérance après
    }
    for (const auto& c : r.calibrations()) {
      CHECK(c.samples > 0 && c.mean_error_mm >= 0 && c.rms_error_mm >= 0);
      CHECK(c.mean_surprise_permille >= 0 && c.mean_surprise_permille <= 1000);
    }
    for (const auto& rep : r.reports()) CHECK(rep.used_millicores >= 0);
    const TemporalStats& st = r.node.stats();
    CHECK(st.observations > 1000);
    CHECK(st.nonfinite > 0 && st.stale > 0 && st.outliers > 0 && st.resets_gap > 0);  // la campagne a bien exercé chaque garde-fou
    CHECK(r.node.gate().stats().rejected_source > 0);
  }
}
