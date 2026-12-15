// Corpus synthétique de sons pour mesurer la perception sonore (PER-07) : un cas = un son (genre, azimut, distance, variante) dans un fond
// ambiant appris, passé à AudioFrontend ; on mesure détection, classement et direction. Sert aux tests unitaires ET au banc G3.
//
// Honnêteté : ce sont des sons SYNTHÉTIQUES (sim/sound_scene.hpp), sans réverbération ni source concurrente ; les taux mesurés ici bornent
// ce que les règles savent faire sur ce corpus, pas ce qu'elles feront dans une vraie pièce (étalonnage sur robot : P4).
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "acai/audio/audio.hpp"
#include "acai/platform/detmath.hpp"
#include "acai/sim/sound_scene.hpp"

namespace acai::sim {

inline constexpr std::size_t kSweepKinds = 5;  // alarme, voix, impact, rafale de bruit, inconnu

inline idl::SoundKind sweep_kind(std::size_t i) {
  static constexpr idl::SoundKind kKinds[kSweepKinds] = {idl::SoundKind::tonal_alarm, idl::SoundKind::speech, idl::SoundKind::impact,
                                                         idl::SoundKind::noise_burst, idl::SoundKind::unknown};
  return kKinds[i % kSweepKinds];
}
inline std::size_t sweep_index(idl::SoundKind k) {
  for (std::size_t i = 0; i < kSweepKinds; ++i) {
    if (sweep_kind(i) == k) return i;
  }
  return kSweepKinds - 1;
}
inline const char* sweep_name(std::size_t i) {
  static constexpr const char* kNames[kSweepKinds + 1] = {"alarme", "voix", "impact", "bruit", "inconnu", "(rien)"};
  return kNames[std::min(i, kSweepKinds)];
}

struct SweepCase {
  idl::SoundKind truth = idl::SoundKind::unknown;
  double azimuth_deg = 0.0;
  double distance_m = 2.0;
  int variant = 0;  // 0..2 : hauteur/fréquence, graine et fond ambiant différents
};

struct SweepOutcome {
  bool detected = false;
  idl::SoundKind predicted = idl::SoundKind::unknown;
  bool voice_flag = false;
  double az_err_deg = 0.0;
  std::int32_t azimuth_sd_mrad = 0;
  std::int32_t novelty_permille = 0;
  std::int32_t level_permille = 0;
  int events_in_window = 0;   // événements émis pendant le son (doit valoir 1)
  int events_outside = 0;     // événements émis hors du son (fausses alarmes)
  std::int32_t ambient_novelty_max = 0;  // plus forte nouveauté vue avant le son, une fois la référence prête
  std::string why;                       // indices de la décision du premier événement (diagnostic)
};

inline AmbientProfile sweep_ambient(int variant) {
  AmbientProfile a;
  static constexpr double kHum[3] = {100.0, 50.0, 120.0};
  static constexpr double kRms[3] = {60.0, 40.0, 110.0};
  static constexpr double kLp[3] = {0.90, 0.85, 0.94};
  a.hum_hz = kHum[variant % 3];
  a.noise_rms = kRms[variant % 3];
  a.lowpass = kLp[variant % 3];
  a.seed = 7 + static_cast<std::uint64_t>(variant);
  return a;
}

inline SoundSource sweep_source(const SweepCase& c, double start_s) {
  static constexpr double kAlarmHz[3] = {800.0, 1500.0, 2500.0};
  static constexpr double kPitchHz[3] = {100.0, 220.0, 300.0};
  SoundSource s;
  s.kind = c.truth;
  s.azimuth_rad = c.azimuth_deg * platform::detmath::kPi / 180.0;
  s.distance_m = c.distance_m;
  s.start_s = start_s;
  s.seed = 11 + static_cast<std::uint64_t>(c.variant);
  const std::size_t v = static_cast<std::size_t>(c.variant % 3);
  switch (c.truth) {
    case idl::SoundKind::tonal_alarm: s.f0_hz = kAlarmHz[v]; s.duration_s = 0.4; s.amplitude = 5000.0; break;
    case idl::SoundKind::speech: s.f0_hz = kPitchHz[v]; s.duration_s = 0.4; s.amplitude = 5000.0; break;
    case idl::SoundKind::impact: s.f0_hz = 300.0 + 100.0 * static_cast<double>(v); s.duration_s = 0.15; s.amplitude = 9000.0; break;
    case idl::SoundKind::noise_burst: s.f0_hz = 300.0 + 100.0 * static_cast<double>(v); s.duration_s = 0.4; s.amplitude = 5000.0; break;
    default: s.f0_hz = 300.0 + 100.0 * static_cast<double>(v); s.duration_s = 0.4; s.amplitude = 5000.0; break;
  }
  return s;
}

// Écart angulaire signé replié dans (-180, 180], en degrés.
inline double angle_diff_deg(double a_deg, double b_deg) {
  double d = std::fmod(a_deg - b_deg, 360.0);
  if (d > 180.0) d -= 360.0;
  if (d <= -180.0) d += 360.0;
  return d;
}

// État de départ commun à tous les cas d'une variante : 400 trames de fond (6,4 s ; la référence, 300 trames, est prête). Copier cet état
// évite de refaire les 400 trames pour chaque cas (le traitement reste identique : tout l'état est dans les deux objets copiés).
struct SweepWarm {
  SoundScene scene;
  audio::AudioFrontend fe;
  std::int32_t ambient_novelty_max = 0;
  static constexpr int kFrames = 400;
  static constexpr double kFrameS = 0.016;
  double source_start_s() const { return static_cast<double>(kFrames) * kFrameS + 0.3; }
};

inline SweepWarm make_sweep_warm(int variant, const audio::AudioConfig& cfg = audio::AudioConfig{}) {
  SweepWarm w{SoundScene(sweep_ambient(variant)), audio::AudioFrontend(cfg), 0};
  for (int i = 0; i < SweepWarm::kFrames; ++i) {
    const audio::AudioFrontend::Frame r = w.fe.process(w.scene.next(), static_cast<std::int64_t>(i) * 16'000'000);
    if (r.reference_ready) w.ambient_novelty_max = std::max(w.ambient_novelty_max, r.novelty_permille);
  }
  return w;
}

// Un cas depuis un état chaud : le son démarre à 6,7 s ; on traite 120 trames de plus (jusqu'à 8,3 s).
inline SweepOutcome run_sweep_case(const SweepCase& c, const SweepWarm& warm) {
  constexpr int kTotal = 520;
  SoundScene scene = warm.scene;
  audio::AudioFrontend fe = warm.fe;
  const double start_s = warm.source_start_s();
  const SoundSource src = sweep_source(c, start_s);
  scene.add(src);
  SweepOutcome out;
  out.ambient_novelty_max = warm.ambient_novelty_max;
  bool first = true;
  for (int i = SweepWarm::kFrames; i < kTotal; ++i) {
    const audio::AudioFrontend::Frame r = fe.process(scene.next(), static_cast<std::int64_t>(i) * 16'000'000);
    const double t = static_cast<double>(i) * SweepWarm::kFrameS;
    if (r.reference_ready && t < start_s) out.ambient_novelty_max = std::max(out.ambient_novelty_max, r.novelty_permille);
    if (!r.event) continue;
    const bool inside = t >= start_s - 0.05 && t <= start_s + src.duration_s + 0.35;
    if (!inside) {
      ++out.events_outside;
      continue;
    }
    ++out.events_in_window;
    if (!first) continue;
    first = false;
    const audio::AudioFrontend::Detected& d = *r.event;
    out.detected = true;
    out.predicted = d.kind;
    out.voice_flag = d.voice;
    out.az_err_deg = std::fabs(angle_diff_deg(static_cast<double>(d.azimuth_mrad) / 1000.0 * 180.0 / platform::detmath::kPi, c.azimuth_deg));
    out.azimuth_sd_mrad = d.azimuth_sd_mrad;
    out.novelty_permille = d.novelty_permille;
    out.level_permille = d.level_permille;
    out.why = d.why;
  }
  return out;
}

inline SweepOutcome run_sweep_case(const SweepCase& c, const audio::AudioConfig& cfg = audio::AudioConfig{}) {
  return run_sweep_case(c, make_sweep_warm(c.variant, cfg));
}

struct SweepReport {
  static constexpr std::size_t kMaxDist = 8;
  int cases = 0, detected = 0, correct = 0, missed = 0, duplicates = 0, false_events = 0;
  std::array<std::array<int, kSweepKinds + 1>, kSweepKinds> confusion{};  // [vrai][prédit], dernière colonne : non détecté
  std::array<int, kSweepKinds> per_kind_total{}, per_kind_correct{};
  std::array<int, kMaxDist> dist_total{}, dist_correct{}, dist_missed{};  // par distance de la liste fournie
  std::vector<double> az_err_deg;  // sur les événements détectés
  double az_median_deg = 0.0, az_p95_deg = 0.0, az_max_deg = 0.0;
  std::int32_t ambient_novelty_max = 0;
  std::int64_t novelty_sum = 0;
  int novelty_n = 0;
  // Direction et incertitude annoncée : un événement « se dit sûr » quand son écart-type annoncé est d'au plus kSureSdMrad (10 degrés).
  static constexpr std::int32_t kSureSdMrad = 175;
  int sure = 0, unsure = 0;      // événements détectés qui se disent sûrs / incertains de leur direction
  double worst_sure_deg = 0.0;   // pire erreur parmi ceux qui se disent sûrs
  // Pire (erreur - 5 degrés) / écart-type annoncé : mesure si l'incertitude annoncée est crédible (infini si un écart-type nul accompagne une erreur).
  double worst_sd_ratio = 0.0;

  double accuracy() const { return cases == 0 ? 0.0 : static_cast<double>(correct) / cases; }
  double recall(std::size_t k) const { return per_kind_total[k] == 0 ? 0.0 : static_cast<double>(per_kind_correct[k]) / per_kind_total[k]; }
  double dist_accuracy(std::size_t d) const { return dist_total[d] == 0 ? 0.0 : static_cast<double>(dist_correct[d]) / dist_total[d]; }
  double mean_novelty() const { return novelty_n == 0 ? 0.0 : static_cast<double>(novelty_sum) / novelty_n; }
};

inline SweepReport run_sweep(const audio::AudioConfig& cfg, const std::vector<double>& azimuths_deg, const std::vector<double>& distances_m) {
  SweepReport rep;
  const std::array<SweepWarm, 3> warm{make_sweep_warm(0, cfg), make_sweep_warm(1, cfg), make_sweep_warm(2, cfg)};
  for (std::size_t k = 0; k < kSweepKinds; ++k) {
    for (const double az : azimuths_deg) {
      for (std::size_t di = 0; di < distances_m.size() && di < SweepReport::kMaxDist; ++di) {
        for (int v = 0; v < 3; ++v) {
          SweepCase c;
          c.truth = sweep_kind(k);
          c.azimuth_deg = az;
          c.distance_m = distances_m[di];
          c.variant = v;
          const SweepOutcome o = run_sweep_case(c, warm[static_cast<std::size_t>(v)]);
          ++rep.cases;
          ++rep.per_kind_total[k];
          ++rep.dist_total[di];
          rep.false_events += o.events_outside;
          rep.duplicates += o.events_in_window > 1 ? o.events_in_window - 1 : 0;
          rep.ambient_novelty_max = std::max(rep.ambient_novelty_max, o.ambient_novelty_max);
          if (!o.detected) {
            ++rep.missed;
            ++rep.dist_missed[di];
            ++rep.confusion[k][kSweepKinds];
            continue;
          }
          ++rep.detected;
          const std::size_t p = sweep_index(o.predicted);
          ++rep.confusion[k][p];
          if (p == k) {
            ++rep.correct;
            ++rep.per_kind_correct[k];
            ++rep.dist_correct[di];
          }
          rep.az_err_deg.push_back(o.az_err_deg);
          if (o.azimuth_sd_mrad <= SweepReport::kSureSdMrad) {
            ++rep.sure;
            rep.worst_sure_deg = std::max(rep.worst_sure_deg, o.az_err_deg);
          } else {
            ++rep.unsure;
          }
          if (o.az_err_deg > 5.0) {
            const double sd_deg = static_cast<double>(o.azimuth_sd_mrad) / 1000.0 * 180.0 / platform::detmath::kPi;
            rep.worst_sd_ratio = std::max(rep.worst_sd_ratio, sd_deg > 0.0 ? (o.az_err_deg - 5.0) / sd_deg : std::numeric_limits<double>::infinity());
          }
          rep.novelty_sum += o.novelty_permille;
          ++rep.novelty_n;
        }
      }
    }
  }
  if (!rep.az_err_deg.empty()) {
    std::vector<double> e = rep.az_err_deg;
    std::sort(e.begin(), e.end());
    rep.az_median_deg = e[e.size() / 2];
    rep.az_p95_deg = e[std::min(e.size() - 1, e.size() * 95 / 100)];
    rep.az_max_deg = e.back();
  }
  return rep;
}

// Corpus complet : 5 genres x 7 azimuts x 3 distances x 3 variantes = 315 cas.
inline SweepReport run_sweep(const audio::AudioConfig& cfg = audio::AudioConfig{}) {
  return run_sweep(cfg, {-170, -120, -60, -10, 20, 75, 130}, {1.0, 3.0, 6.0});
}

}  // namespace acai::sim
