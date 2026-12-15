// Scène sonore simulée (banc P3) : synthétise les 4 voies d'un réseau de micros à 16 kHz, trames de 256 échantillons (16 ms), à partir de
// sources placées autour du robot (alarme tonale, voix, impact, salve de bruit, son inconnu) sur un fond ambiant stationnaire (ronflement
// + bruit coloré). Chaque source arrive à chaque micro avec son retard de propagation exact (distance / 343 m/s) et son atténuation en 1/d :
// la direction d'arrivée est donc une VÉRITÉ TERRAIN connue, que le test compare à la mesure d'AudioFrontend.
//
// Déterministe : générateur à base de hachage entier, sinus par platform/detmath.hpp, seuls + - * / et sqrt en flottants, arrondi manuel
// à l'entier (mêmes octets partout, golden possible). La géométrie de cette scène (la vérité) est indépendante de celle du récepteur
// (la supposition, AudioConfig) : leur écart est un défaut de montage qu'on peut injecter pour tester la sensibilité.
//
// Limites : pas de réverbération, pas d'obstacles, sources ponctuelles ; c'est un banc, pas une mesure acoustique (voir docs/modules/B-audio.md).
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

#include "acai/idl/idl.hpp"
#include "acai/platform/detmath.hpp"

namespace acai::sim {

namespace sound_detail {
inline std::uint64_t mix64(std::uint64_t z) {
  z += 0x9E3779B97F4A7C15ULL;
  z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
  z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
  return z ^ (z >> 31);
}
// Valeur dans [-1, 1) d'un bruit blanc indexé.
inline double white(std::uint64_t seed, std::int64_t idx) {
  const std::uint64_t h = mix64(seed ^ mix64(static_cast<std::uint64_t>(idx)));
  return static_cast<double>(h >> 11) * (1.0 / 4503599627370496.0) - 1.0;  // 2^-52 : [0,2) - 1
}
// Bruit à temps continu (interpolation linéaire) : permet les retards fractionnaires.
inline double noise_at(std::uint64_t seed, double x) {
  const double fl = static_cast<double>(static_cast<std::int64_t>(x >= 0.0 ? x : x - 1.0));
  const auto i = static_cast<std::int64_t>(fl);
  const double f = x - fl;
  return (1.0 - f) * white(seed, i) + f * white(seed, i + 1);
}
// Sinus d'une phase donnée en radians (`rad`) ET en tours (`cycles`, la même phase). det_sin n'est défini que sur |x| <= 1e4 rad (ADR-0011) et rend 0
// au-delà : sans précaution, un ton de 2 kHz s'éteindrait après 0,8 s et le ronflement du fond après 16 s (3e harmonique : 5 s). Dans le domaine on garde
// le calcul historique (mêmes octets qu'avant la correction) ; au-delà, on réduit la phase en tours (soustraction exacte de la partie entière).
inline double sin_phase(double rad, double cycles) {
  if (rad > -1e4 && rad < 1e4) return platform::detmath::det_sin(rad);
  return platform::detmath::det_sin(platform::detmath::kTwoPi * (cycles - std::floor(cycles)));
}
inline std::int16_t to_i16(double v) {
  const double c = std::clamp(v, -32767.0, 32767.0);
  return static_cast<std::int16_t>(c >= 0.0 ? static_cast<std::int32_t>(c + 0.5) : -static_cast<std::int32_t>(-c + 0.5));
}
}  // namespace sound_detail

struct SoundSource {
  idl::SoundKind kind = idl::SoundKind::noise_burst;
  double azimuth_rad = 0.0;  // base_link : 0 = devant, positif vers la gauche
  double distance_m = 2.0;
  double start_s = 0.0;
  double duration_s = 0.5;
  double amplitude = 6000.0;  // crête, à 1 m (unités de convertisseur)
  double f0_hz = 1000.0;      // alarme : fréquence ; voix : hauteur ; inconnu : fondamentale
  std::uint64_t seed = 1;
};

struct AmbientProfile {
  double hum_hz = 100.0;
  double hum_amp = 250.0;       // ronflement (secteur, ventilateur) : harmoniques 1, 2, 3
  double noise_rms = 60.0;      // bruit coloré passe-bas
  double lowpass = 0.9;         // pôle du filtre : plus proche de 1, plus grave
  std::uint64_t seed = 7;
};

class SoundScene {
 public:
  static constexpr std::size_t kSamples = 256;
  static constexpr double kRate = 16000.0;

  explicit SoundScene(AmbientProfile amb = AmbientProfile{}) : amb_(amb) {
    const double var = (1.0 - amb_.lowpass) / (1.0 + amb_.lowpass) / 3.0;  // variance de la sortie du filtre pour un bruit blanc uniforme
    gain_ = amb_.noise_rms / std::sqrt(var);
    for (std::size_t m = 0; m < 4; ++m) {
      phase_[m] = static_cast<double>(sound_detail::mix64(amb_.seed + m) >> 40) * (platform::detmath::kTwoPi / 16777216.0);
    }
  }
  void set_mics(const std::array<double, 4>& x, const std::array<double, 4>& y) {
    mic_x_ = x;
    mic_y_ = y;
  }
  void set_ambient_enabled(bool on) { ambient_on_ = on; }
  void set_ambient(const AmbientProfile& a) { *this = SoundScene(a); }
  void add(const SoundSource& s) { sources_.push_back(s); }
  void clear_sources() { sources_.clear(); }
  std::uint64_t next_frame_index() const { return frame_; }
  double time_s() const { return static_cast<double>(frame_) * static_cast<double>(kSamples) / kRate; }

  // Trame suivante (entrelacée : échantillon n, voie c → samples[n * 4 + c]).
  idl::MicArrayFrame next() {
    idl::MicArrayFrame f;
    f.sample_rate_hz = 16000;
    f.channels = 4;
    f.frame_index = frame_;
    f.samples.resize(kSamples * 4);
    const std::int64_t base = static_cast<std::int64_t>(frame_ * kSamples);
    for (std::size_t n = 0; n < kSamples; ++n) {
      const std::int64_t gi = base + static_cast<std::int64_t>(n);
      const double t = static_cast<double>(gi) / kRate;
      for (std::size_t m = 0; m < 4; ++m) {
        double v = 0.0;
        if (ambient_on_) v += ambient(m, gi, t);
        for (const SoundSource& s : sources_) v += source_at(s, m, t);
        f.samples[n * 4 + m] = sound_detail::to_i16(v);
      }
    }
    ++frame_;
    return f;
  }

 private:
  double ambient(std::size_t m, std::int64_t gi, double t) {
    namespace dm = platform::detmath;
    const double w = dm::kTwoPi * amb_.hum_hz * t;
    const double c = amb_.hum_hz * t + phase_[m] / dm::kTwoPi;  // même phase, en tours
    namespace sd = sound_detail;
    double v = amb_.hum_amp * (sd::sin_phase(w + phase_[m], c) + 0.5 * sd::sin_phase(2.0 * w + 2.0 * phase_[m], 2.0 * c) +
                               0.25 * sd::sin_phase(3.0 * w + 3.0 * phase_[m], 3.0 * c));
    const double x = sound_detail::white(amb_.seed * 31 + m, gi);
    lp_[m] = amb_.lowpass * lp_[m] + (1.0 - amb_.lowpass) * x;
    v += gain_ * lp_[m];
    return v;
  }

  double source_at(const SoundSource& s, std::size_t m, double t) const {
    namespace dm = platform::detmath;
    const double sx = s.distance_m * dm::det_cos(s.azimuth_rad);
    const double sy = s.distance_m * dm::det_sin(s.azimuth_rad);
    const double dx = sx - mic_x_[m], dy = sy - mic_y_[m];
    const double d = std::sqrt(dx * dx + dy * dy);
    const double u = t - d / 343.0 - s.start_s;
    if (u < 0.0 || u > s.duration_s) return 0.0;
    const double att = s.amplitude / std::max(d, 0.3);
    const double fade = std::min({1.0, u / 0.005, (s.duration_s - u) / 0.005});  // 5 ms d'entrée et de sortie
    const double w = dm::kTwoPi * s.f0_hz * u;
    const double cyc = s.f0_hz * u;  // même phase, en tours
    namespace sd = sound_detail;
    switch (s.kind) {
      case idl::SoundKind::tonal_alarm:
        return att * fade * sd::sin_phase(w, cyc);
      case idl::SoundKind::speech: {
        // harmoniques de f0 pondérées par deux formants (700 et 1 200 Hz), modulées en amplitude (syllabes à 4 Hz)
        double v = 0.0;
        for (int k = 1; k <= 14; ++k) {
          const double fk = s.f0_hz * static_cast<double>(k);
          if (fk > 3800.0) break;
          const double a700 = 1.0 / (1.0 + ((fk - 700.0) / 300.0) * ((fk - 700.0) / 300.0));
          const double a1200 = 0.6 / (1.0 + ((fk - 1200.0) / 400.0) * ((fk - 1200.0) / 400.0));
          v += (a700 + a1200 + 0.03) * sd::sin_phase(w * static_cast<double>(k), cyc * static_cast<double>(k));
        }
        const double syll = 0.55 + 0.45 * sd::sin_phase(dm::kTwoPi * 4.0 * u, 4.0 * u);
        return att * fade * 0.55 * syll * v;
      }
      case idl::SoundKind::impact: {
        const double q = 1.0 - u / s.duration_s;
        const double env = std::min(1.0, u / 0.0005) * q * q;
        return att * env * sound_detail::noise_at(s.seed, u * kRate);
      }
      case idl::SoundKind::noise_burst:
        return att * fade * sound_detail::noise_at(s.seed, u * kRate);
      default: {  // inconnu : grondement (bruit limité à ~400 Hz, interpolé à 800 échantillons/s), modulation lente
        const double mod = 0.6 + 0.4 * sd::sin_phase(dm::kTwoPi * 1.7 * u, 1.7 * u);
        return att * fade * 1.4 * mod * sound_detail::noise_at(s.seed, u * 800.0);
      }
    }
  }

  AmbientProfile amb_;
  double gain_ = 0.0;
  std::array<double, 4> phase_{};
  std::array<double, 4> lp_{};
  std::array<double, 4> mic_x_{{0.06, 0.06, -0.06, -0.06}};
  std::array<double, 4> mic_y_{{0.06, -0.06, -0.06, 0.06}};
  bool ambient_on_ = true;
  std::uint64_t frame_ = 0;
  std::vector<SoundSource> sources_;
};

}  // namespace acai::sim
