// Perception sonore (PER-07) : activité vocale, direction de la source (réseau de 4 micros), classification d'événements et écart à une
// référence apprise (« le bruit inhabituel »). Trames de 16 ms (PRF-01 : 10 à 20 ms), 16 kHz, 4 voies entrelacées.
//
// Traitement par trame (AudioFrontend, pur : ni bus ni horloge) :
//   niveau RMS entier → plancher de bruit adaptatif → spectre (DFT 256 points fenêtrée, tables de det_cos : identique partout) →
//   autocorrélation (hauteur de voix) → intercorrélation des 6 paires de micros (direction d'arrivée par moindres carrés) →
//   règles de classification → écart à la référence apprise.
// Tout ce qui est publié sort d'entiers (mrad, permille) ; les flottants ne servent qu'à calculer (+ - * / sqrt, platform/detmath.hpp).
//
// Limites assumées (docs/modules/B-audio.md) : une source dominante à la fois, pas de réverbération, règles réglées sur des sons
// synthétiques (sim/sound_scene.hpp) : l'étalonnage sur un vrai robot est à faire en P4.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "acai/executive/topics.hpp"
#include "acai/executive/types.hpp"
#include "acai/idl/idl.hpp"
#include "acai/p3/load_governor.hpp"
#include "acai/p3/topics.hpp"
#include "acai/platform/detmath.hpp"

namespace acai::audio {

using platform::TimeNs;
namespace dm = platform::detmath;

inline constexpr std::size_t kFrameSamples = 256;  // 16 ms à 16 kHz
inline constexpr std::size_t kBins = 128;          // résolution 62,5 Hz
inline constexpr std::size_t kBands = 8;
inline constexpr std::array<std::size_t, kBands + 1> kBandEdge{{1, 3, 6, 10, 16, 26, 42, 70, 128}};  // bornes des 8 bandes, en bins
inline constexpr int kMaxLag = 8;                  // décalage maximal entre micros (échantillons) pour une base de 0,17 m à 16 kHz

struct AudioConfig {
  std::uint32_t sample_rate_hz = 16000;
  std::uint8_t channels = 4;
  // Micros dans base_link (x devant, y à gauche), aux coins d'un carré de 0,12 m.
  std::array<double, 4> mic_x{{0.06, 0.06, -0.06, -0.06}};
  std::array<double, 4> mic_y{{0.06, -0.06, -0.06, 0.06}};
  double sound_speed_mps = 343.0;
  // Seuils (rapport au plancher de bruit, en millièmes)
  std::int32_t on_ratio_pm = 2500;   // une trame est active au-delà de 2,5 x le plancher
  std::int32_t off_ratio_pm = 1800;  // hystérésis de fin
  std::int32_t confirm_frames = 2;   // un événement plus court que cela est un parasite, sauf s'il est très fort
  std::int32_t classify_frames = 4;  // l'événement est classé sur ses 4 premières trames (64 ms) : le temps de voir si le son s'éteint
  std::int32_t single_frame_ratio_pm = 4000;  // une seule trame active n'est retenue (claquement) que si elle dépasse 4 x le plancher
  std::int32_t hangover_frames = 4;
  std::int32_t floor_init_frames = 8;
  // Référence apprise
  std::int32_t reference_frames = 300;  // ~4,8 s de fond avant d'être prête
  // Voix
  std::int32_t vad_ac_min_pm = 450;
  std::int32_t vad_hangover_frames = 6;
  std::int32_t max_pending = 64;
  // Parole continue : un nouvel événement « voix » venant de la même direction moins de speech_merge_ms après le précédent n'est pas
  // publié (les syllabes et les pauses d'une phrase ne sont pas autant d'événements) ; voice_active reste vrai dans AudioScene.
  std::int32_t speech_merge_ms = 1000;
  std::int32_t speech_merge_mrad = 500;
};

inline std::string validate(const AudioConfig& c) {
  if (c.sample_rate_hz != 16000) return "fréquence d'échantillonnage : seul 16 kHz est supporté (tables de la DFT)";
  if (c.channels != 4) return "4 micros requis (direction par 6 paires)";
  if (!(c.sound_speed_mps > 300.0 && c.sound_speed_mps < 400.0)) return "vitesse du son hors [300, 400] m/s";
  if (c.on_ratio_pm <= c.off_ratio_pm || c.off_ratio_pm < 1000) return "seuils d'activité : 1000 <= sortie < entrée";
  if (c.confirm_frames < 1 || c.confirm_frames > 8 || c.hangover_frames < 1) return "confirmation ou prolongation hors plage";
  if (c.classify_frames < c.confirm_frames || c.classify_frames > 4) return "fenêtre de classement : confirmation <= fenêtre <= 4 trames";
  if (c.reference_frames < 10) return "référence trop courte";
  if (c.speech_merge_ms < 0 || c.speech_merge_ms > 10'000 || c.speech_merge_mrad < 0 || c.speech_merge_mrad > 3142) return "fusion de la parole hors plage";
  return {};
}

namespace detail {
inline std::int64_t isqrt(std::uint64_t v) {
  if (v == 0) return 0;
  auto r = static_cast<std::uint64_t>(std::sqrt(static_cast<double>(v)));
  while (r * r > v) --r;
  while ((r + 1) * (r + 1) <= v) ++r;
  return static_cast<std::int64_t>(r);
}
inline std::int32_t clamp_pm(std::int64_t v) { return static_cast<std::int32_t>(std::clamp<std::int64_t>(v, 0, 1000)); }
}  // namespace detail

class AudioFrontend {
 public:
  struct Detected {
    idl::SoundKind kind = idl::SoundKind::unknown;
    std::int32_t azimuth_mrad = 0;
    std::int32_t azimuth_sd_mrad = 3141;
    std::int32_t level_permille = 0;
    std::int32_t novelty_permille = 0;
    bool voice = false;
    std::int32_t duration_ms = 0;
    TimeNs onset_ns = 0;
    std::vector<idl::ClassProb> probs;
    std::string why;  // indices de la décision (pour les journaux et les tests ; non publié)
  };
  struct Frame {
    bool accepted = false;
    std::int32_t level_permille = 0;
    std::int32_t noise_floor_permille = 0;
    bool voice_active = false;
    std::int32_t voice_azimuth_mrad = 0;
    std::int32_t novelty_permille = 0;
    bool reference_ready = false;
    bool active = false;
    std::optional<Detected> event;
  };

  explicit AudioFrontend(AudioConfig cfg = AudioConfig{}) : cfg_(cfg) {
    for (std::size_t m = 0; m < kFrameSamples; ++m) {
      const double a = dm::kTwoPi * static_cast<double>(m) / static_cast<double>(kFrameSamples);
      cos_[m] = dm::det_cos(a);
      sin_[m] = dm::det_sin(a);
      const double w = 0.5 - 0.5 * dm::det_cos(dm::kTwoPi * (static_cast<double>(m) + 0.5) / static_cast<double>(kFrameSamples));  // Hann
      win_[m] = w;
    }
    int p = 0;  // paires de micros (i < j)
    for (std::size_t i = 0; i < 4; ++i) {
      for (std::size_t j = i + 1; j < 4; ++j) {
        pair_i_[static_cast<std::size_t>(p)] = i;
        pair_j_[static_cast<std::size_t>(p)] = j;
        ++p;
      }
    }
    const double k = static_cast<double>(cfg_.sample_rate_hz) / cfg_.sound_speed_mps;  // échantillons par mètre de chemin
    for (std::size_t q = 0; q < 6; ++q) {
      dx_[q] = (cfg_.mic_x[pair_i_[q]] - cfg_.mic_x[pair_j_[q]]) * k;
      dy_[q] = (cfg_.mic_y[pair_i_[q]] - cfg_.mic_y[pair_j_[q]]) * k;
    }
    for (std::size_t g = 0; g < kAz; ++g) {
      const double th = static_cast<double>(g) * (dm::kTwoPi / static_cast<double>(kAz)) - dm::kPi;
      cosk_[g] = dm::det_cos(th);
      sink_[g] = dm::det_sin(th);
    }
    ref_mean_.fill(0);
    ref_dev_.fill(40 * 16);
    ref_pow_.fill(0.0);
  }

  // Une trame : nombre de voies et de fréquence conformes, 256 échantillons par voie. Sinon rejetée et comptée (jamais d'exception).
  Frame process(const idl::MicArrayFrame& f, TimeNs capture_ns, bool degraded = false) {
    Frame out;
    if (f.channels != cfg_.channels || f.sample_rate_hz != cfg_.sample_rate_hz || f.samples.size() != kFrameSamples * f.channels) {
      ++rejected_;
      return out;
    }
    out.accepted = true;
    ++frames_;
    // --- désentrelacement, niveau
    std::uint64_t energy = 0;
    for (std::size_t n = 0; n < kFrameSamples; ++n) {
      std::int64_t sum = 0;
      for (std::size_t c = 0; c < 4; ++c) {
        const std::int32_t s = f.samples[n * 4 + c];
        x_[c][n] = s;
        sum += s;
        energy += static_cast<std::uint64_t>(static_cast<std::int64_t>(s) * s);
      }
      mono_[n] = static_cast<double>(sum) / 4.0;
    }
    ops_ += kFrameSamples * 8;
    const std::int64_t rms = detail::isqrt(energy / (kFrameSamples * 4));
    const std::int64_t floor_before = floor_;
    update_floor(rms);
    const std::int64_t ratio = rms * 1000 / std::max<std::int64_t>(floor_before > 0 ? floor_before : floor_, 1);
    const bool was_active = active_;
    active_ = was_active ? ratio >= cfg_.off_ratio_pm : ratio >= cfg_.on_ratio_pm;
    if (floor_frames_ < cfg_.floor_init_frames) active_ = false;  // le plancher n'est pas encore connu
    out.active = active_;
    out.level_permille = static_cast<std::int32_t>(std::min<std::int64_t>(rms * 1000 / 32768, 1000));
    out.noise_floor_permille = static_cast<std::int32_t>(std::min<std::int64_t>(floor_ * 1000 / 32768, 1000));

    const bool analyse = !degraded;  // délestage (PRF-04 étape 4) : niveau et activité seulement
    Features ft;
    if (analyse) {
      ft = spectral_features();
      if (active_) accumulate_xcorr();
    }
    // --- référence apprise : seulement sur des trames calmes, sans événement
    if (analyse && !active_ && !ev_.on) learn_reference(ft);
    out.reference_ready = ref_frames_ >= cfg_.reference_frames;

    // --- activité vocale
    const bool speechlike = analyse && active_ && is_speechlike(ft);
    if (speechlike) {
      speech_hits_ = std::min(speech_hits_ + 1, 8);
      vad_hold_ = cfg_.vad_hangover_frames;
    } else if (vad_hold_ > 0) {
      --vad_hold_;
    }
    if (!active_ && !ev_.on) speech_hits_ = 0;
    voice_ = speech_hits_ >= 2 || (vad_hold_ > 0 && speech_hits_ > 0);
    out.voice_active = voice_;
    if (voice_ && analyse) voice_az_ = doa(ring_sum()).first;
    out.voice_azimuth_mrad = voice_ ? voice_az_ : 0;

    // --- événement
    if (analyse) event_machine(f, ft, ratio, rms, capture_ns, out);
    else ev_ = Event{};
    prev_rms_ = rms;
    const std::int32_t fnov = frame_novelty(ft, ratio);
    nov_ema_ = static_cast<std::int32_t>((static_cast<std::int64_t>(nov_ema_) * 7 + fnov) / 8);
    out.novelty_permille = nov_ema_;
    return out;
  }

  std::uint64_t frames() const { return frames_; }
  std::uint64_t rejected() const { return rejected_; }
  std::uint64_t merged() const { return merged_; }  // événements « voix » fusionnés avec le précédent (non publiés)
  std::uint64_t ops() const { return ops_; }
  bool reference_ready() const { return ref_frames_ >= cfg_.reference_frames; }
  const AudioConfig& config() const { return cfg_; }

 private:
  struct Features {
    std::array<double, kBins> power{};
    double total = 0.0;
    std::array<std::int32_t, kBands> band_pm{};
    std::int32_t peak_ratio_pm = 0;   // part de l'énergie dans le pic spectral et ses voisins
    std::int32_t peak_hz = 0;
    std::int32_t above_mean_pm = 0;   // part des bins au-dessus de la moyenne (bruit ~ 370, voix ~ 150, tonalité ~ 20)
    std::int32_t ac_pm = 0;           // pic d'autocorrélation normalisée (hauteur de voix, 100 à 400 Hz)
    std::int32_t pitch_lag = 0;
    std::int32_t lowmid_pm = 0;       // part de l'énergie sous 3,4 kHz
    std::int32_t mid_pm = 0;          // part de l'énergie entre 500 Hz et 3,4 kHz (un grondement grave n'en a presque pas)
    bool valid = false;
    bool used_excess = false;         // la forme du spectre est celle de l'excès sur le fond appris
  };
  struct Event {
    bool on = false;
    bool confirmed = false;
    std::int32_t frames = 0;
    std::int32_t quiet = 0;
    TimeNs onset = 0;
    std::int64_t pre_rms = 0, rms1 = 0, peak_rms = 0, ratio_peak = 0;
    std::array<std::int64_t, 4> rms_w{};
    bool ended = false;  // l'événement s'est éteint avant la fenêtre de classement
    std::int64_t ratio1 = 0;
    std::array<std::int64_t, kBands> band_sum{};
    std::int64_t peak_ratio_sum = 0, above_sum = 0, ac_sum = 0, lowmid_sum = 0, peak_hz_best = 0, peak_ratio_best = 0;
    std::int32_t speech_frames = 0, tonal_frames = 0;
    std::int32_t pitch_lag_last = 0;
  };
  static constexpr std::size_t kRing = 4;
  struct XC {
    std::array<std::array<std::int64_t, 2 * kMaxLag + 1>, 6> r{};  // intercorrélations des 6 paires, retards -8..+8
    std::array<std::int64_t, 4> e{};                              // énergies des 4 voies (normalisation)
  };
  static constexpr std::size_t kAz = 720;  // pas de 0,5° pour le balayage d'azimut

  void update_floor(std::int64_t rms) {
    if (floor_frames_ < cfg_.floor_init_frames) {  // amorçage : minimum des premières trames
      floor_ = floor_frames_ == 0 ? std::max<std::int64_t>(rms, 1) : std::min(floor_, std::max<std::int64_t>(rms, 1));
      ++floor_frames_;
      return;
    }
    if (active_ || ev_.on) return;  // jamais pendant un événement : un bruit fort ne devient pas le fond
    if (rms < floor_) floor_ += (rms - floor_) / 8;
    else floor_ += std::max<std::int64_t>((rms - floor_) / 2048, rms > floor_ ? 1 : 0) * (rms > floor_ * 3 ? 0 : 1);
    floor_ = std::max<std::int64_t>(floor_, 1);
  }

  // Spectre de puissance par DFT (tables de det_cos/det_sin) ; 128 bins de 62,5 Hz.
  Features spectral_features() {
    Features ft;
    double w[kFrameSamples];
    for (std::size_t n = 0; n < kFrameSamples; ++n) w[n] = mono_[n] * win_[n];
    for (std::size_t k = 1; k < kBins; ++k) {
      double re = 0.0, im = 0.0;
      std::size_t idx = 0;
      for (std::size_t n = 0; n < kFrameSamples; ++n) {
        re += w[n] * cos_[idx];
        im += w[n] * sin_[idx];
        idx = (idx + k) & (kFrameSamples - 1);
      }
      ft.power[k] = re * re + im * im;
      ft.total += ft.power[k];
    }
    ops_ += kBins * kFrameSamples * 2;
    if (!(ft.total > 0.0)) return ft;
    for (std::size_t b = 0; b < kBands; ++b) {
      double s = 0.0;
      for (std::size_t k = kBandEdge[b]; k < kBandEdge[b + 1]; ++k) s += ft.power[k];
      ft.band_pm[b] = static_cast<std::int32_t>(s * 1000.0 / ft.total);
    }
    // Forme du spectre (pic, étalement, zone des formants) : calculée sur l'EXCÈS par rapport au fond appris quand il est connu, pour qu'un
    // son faible ne soit pas noyé dans le ronflement habituel (soustraction spectrale, facteur 2) ; sinon sur le spectre brut.
    std::array<double, kBins> sh = ft.power;
    double sh_total = ft.total;
    if (reference_ready()) {
      double ex_total = 0.0;
      std::array<double, kBins> ex{};
      for (std::size_t k = 1; k < kBins; ++k) {
        const double v = ft.power[k] - 2.0 * ref_pow_[k];
        ex[k] = v > 0.0 ? v : 0.0;
        ex_total += ex[k];
      }
      if (ex_total > 0.25 * ft.total) {  // assez d'excès : le son se distingue du fond ; sinon on garde le brut
        sh = ex;
        sh_total = ex_total;
        ft.used_excess = true;
      }
    }
    double lm = 0.0, md = 0.0;
    for (std::size_t k = 1; k < 55; ++k) lm += sh[k];  // < 3,4 kHz
    for (std::size_t k = 8; k < 55; ++k) md += sh[k];  // 500 Hz à 3,4 kHz : la zone des formants de la voix
    ft.lowmid_pm = static_cast<std::int32_t>(lm * 1000.0 / sh_total);
    ft.mid_pm = static_cast<std::int32_t>(md * 1000.0 / sh_total);
    std::size_t pk = 1;
    for (std::size_t k = 1; k < kBins; ++k) {
      if (sh[k] > sh[pk]) pk = k;
    }
    double pe = 0.0;
    for (std::size_t k = pk > 2 ? pk - 2 : 1; k <= std::min(pk + 2, kBins - 1); ++k) pe += sh[k];
    ft.peak_ratio_pm = static_cast<std::int32_t>(pe * 1000.0 / sh_total);
    ft.peak_hz = static_cast<std::int32_t>(pk * 625 / 10);
    const double mean = sh_total / static_cast<double>(kBins - 1);
    std::int32_t above = 0;
    for (std::size_t k = 1; k < kBins; ++k) above += sh[k] > mean ? 1 : 0;
    ft.above_mean_pm = above * 1000 / static_cast<std::int32_t>(kBins - 1);
    // autocorrélation normalisée, hauteurs de 100 à 400 Hz (retards 40 à 160)
    double best = 0.0;
    std::int32_t best_lag = 0;
    for (std::size_t lag = 40; lag <= 160; ++lag) {
      double r = 0.0, e1 = 0.0, e2 = 0.0;
      for (std::size_t n = lag; n < kFrameSamples; ++n) {
        r += mono_[n] * mono_[n - lag];
        e1 += mono_[n] * mono_[n];
        e2 += mono_[n - lag] * mono_[n - lag];
      }
      const double den = std::sqrt(e1 * e2);
      const double v = den > 0.0 ? r / den : 0.0;
      if (v > best) {
        best = v;
        best_lag = static_cast<std::int32_t>(lag);
      }
    }
    ops_ += 121 * kFrameSamples * 3;
    ft.ac_pm = detail::clamp_pm(static_cast<std::int64_t>(best * 1000.0));
    ft.pitch_lag = best_lag;
    ft.valid = true;
    return ft;
  }

  bool is_tonal(const Features& ft) const {
    // sur l'excès (son faible sur un fond connu) l'autocorrélation brute n'est plus fiable : on exige alors une fréquence d'alarme (>= 400 Hz),
    // sinon un grondement grave, devenu un pic étroit une fois le ronflement retiré, serait pris pour une alarme
    return ft.valid && ft.peak_ratio_pm >= 600 && (ft.used_excess ? ft.peak_hz >= 400 : ft.ac_pm >= 800);
  }
  bool is_speechlike(const Features& ft) const {
    return ft.valid && !is_tonal(ft) && ft.ac_pm >= cfg_.vad_ac_min_pm && ft.pitch_lag >= 40 && ft.pitch_lag <= 160 && ft.lowmid_pm >= 700 && ft.mid_pm >= 250;
  }

  // Intercorrélation r_ij(lag) = sum x_i[n] x_j[n + lag] : le pic est à lag = (fs/c) (p_i - p_j).u, u = direction d'arrivée.
  void accumulate_xcorr() {
    XC cur{};
    for (std::size_t c = 0; c < 4; ++c) {
      std::int64_t e = 0;
      for (std::size_t n = 0; n < kFrameSamples; ++n) e += static_cast<std::int64_t>(x_[c][n]) * x_[c][n];
      cur.e[c] = e;
    }
    for (std::size_t q = 0; q < 6; ++q) {
      const auto& a = x_[pair_i_[q]];
      const auto& b = x_[pair_j_[q]];
      for (int lag = -kMaxLag; lag <= kMaxLag; ++lag) {
        std::int64_t s = 0;
        const int lo = std::max(0, -lag), hi = std::min<int>(static_cast<int>(kFrameSamples), static_cast<int>(kFrameSamples) - lag);
        for (int n = lo; n < hi; ++n) s += static_cast<std::int64_t>(a[static_cast<std::size_t>(n)]) * b[static_cast<std::size_t>(n + lag)];
        cur.r[q][static_cast<std::size_t>(lag + kMaxLag)] = s;
      }
    }
    ops_ += 6 * (2 * kMaxLag + 1) * kFrameSamples + 4 * kFrameSamples;
    ring_[ring_pos_ % kRing] = cur;
    ++ring_pos_;
  }
  XC ring_sum(std::size_t last = kRing) const {
    XC s{};
    const std::size_t n = std::min<std::size_t>({last, kRing, ring_pos_});
    for (std::size_t i = 0; i < n; ++i) {
      const XC& r = ring_[(ring_pos_ - 1 - i) % kRing];
      for (std::size_t c = 0; c < 4; ++c) s.e[c] += r.e[c];
      for (std::size_t q = 0; q < 6; ++q) {
        for (std::size_t l = 0; l < s.r[q].size(); ++l) s.r[q][l] += r.r[q][l];
      }
    }
    return s;
  }

  // Direction d'arrivée par balayage d'azimut (puissance dirigée) : pour chaque azimut candidat (pas de 0,5°), on somme sur les 6 paires la
  // corrélation normalisée au retard que cet azimut impose. Seul le vrai azimut aligne les 6 paires à la fois : un son pur aigu, dont la
  // corrélation d'une paire est périodique (ambiguïté de retard), est levé par la cohérence entre paires de bases différentes.
  // Retourne (azimut mrad, écart-type mrad) ; l'écart-type grandit quand la cohérence baisse ou qu'un second lobe rivalise.
  std::pair<std::int32_t, std::int32_t> doa(const XC& c) const {
    std::array<std::array<double, 2 * kMaxLag + 1>, 6> nr{};
    bool any = false;
    for (std::size_t q = 0; q < 6; ++q) {
      const double den = std::sqrt(static_cast<double>(c.e[pair_i_[q]]) * static_cast<double>(c.e[pair_j_[q]]));
      if (!(den > 0.0)) continue;
      any = true;
      for (std::size_t l = 0; l < nr[q].size(); ++l) nr[q][l] = static_cast<double>(c.r[q][l]) / den;
    }
    if (!any) return {0, 3141};
    std::array<double, kAz> score{};
    std::size_t best = 0;
    for (std::size_t k = 0; k < kAz; ++k) {
      double sum = 0.0;
      for (std::size_t q = 0; q < 6; ++q) {
        const double lag = std::clamp(dx_[q] * cosk_[k] + dy_[q] * sink_[k], -(static_cast<double>(kMaxLag) - 1.0), static_cast<double>(kMaxLag) - 1.0);
        const int i0 = static_cast<int>(lag + 16.0) - 16;  // plancher (lag > -16)
        const double f = lag - static_cast<double>(i0);
        sum += (1.0 - f) * nr[q][static_cast<std::size_t>(i0 + kMaxLag)] + f * nr[q][static_cast<std::size_t>(i0 + 1 + kMaxLag)];
      }
      score[k] = sum;
      if (sum > score[best]) best = k;
    }
    ops_ += kAz * 6 * 8;
    const double a = score[(best + kAz - 1) % kAz], b = score[best], d = score[(best + 1) % kAz];
    const double den = a - 2.0 * b + d;
    const double frac = den < 0.0 ? std::clamp(0.5 * (a - d) / den, -0.5, 0.5) : 0.0;
    const double az = (static_cast<double>(best) + frac) * (dm::kTwoPi / static_cast<double>(kAz)) - dm::kPi;
    double second = -1e9;
    for (std::size_t k = 0; k < kAz; ++k) {
      const std::size_t dist = k > best ? std::min(k - best, kAz - (k - best)) : std::min(best - k, kAz - (best - k));
      if (dist >= 80 && score[k] > second) second = score[k];  // lobe rival à plus de 40°
    }
    const double coh = std::clamp(b / 6.0, 0.0, 1.0);
    const bool rival = b > 0.0 && second > 0.9 * b;
    const double sd = std::clamp(70.0 / std::max(coh, 0.15) + (rival ? 900.0 : 0.0), 70.0, 1500.0);
    return {dm::to_mrad(az), static_cast<std::int32_t>(sd)};
  }

  void learn_reference(const Features& ft) {
    if (!ft.valid) return;
    const bool warm = ref_frames_ < cfg_.reference_frames;
    {
      const std::int64_t divp = warm ? std::min<std::int64_t>(ref_frames_ + 1, 64) : 256;
      for (std::size_t k = 1; k < kBins; ++k) {
        ref_pow_[k] = ref_frames_ == 0 ? ft.power[k] : ref_pow_[k] + (ft.power[k] - ref_pow_[k]) / static_cast<double>(divp);
      }
    }
    for (std::size_t b = 0; b < kBands; ++b) {
      const std::int64_t v = static_cast<std::int64_t>(ft.band_pm[b]) * 16;  // 1/16 permille
      if (ref_frames_ == 0) {
        ref_mean_[b] = v;
      } else {
        const std::int64_t div = warm ? std::min<std::int64_t>(ref_frames_ + 1, 64) : 256;
        const std::int64_t dev = v > ref_mean_[b] ? v - ref_mean_[b] : ref_mean_[b] - v;
        ref_dev_[b] += (dev - ref_dev_[b]) / div;
        ref_mean_[b] += (v - ref_mean_[b]) / div;
      }
      ref_dev_[b] = std::max<std::int64_t>(ref_dev_[b], 10 * 16);
    }
    ++ref_frames_;
  }
  // Écart de forme spectrale à la référence : moyenne des |b - mu| / sigma sur les 8 bandes (en millièmes d'écart-type)
  std::int64_t shape_z_pm(const std::array<std::int32_t, kBands>& bands) const {
    std::int64_t z = 0;
    for (std::size_t b = 0; b < kBands; ++b) {
      const std::int64_t v = static_cast<std::int64_t>(bands[b]) * 16;
      const std::int64_t dev = v > ref_mean_[b] ? v - ref_mean_[b] : ref_mean_[b] - v;
      z += dev * 1000 / ref_dev_[b];
    }
    return z / static_cast<std::int64_t>(kBands);
  }
  // Nouveauté = le plus fort de trois écarts à ce qui est appris : niveau (au-dessus du plancher de bruit), forme spectrale (parts des 8 bandes
  // en écarts habituels) et excès de puissance dans une bande (rapport à la puissance apprise de cette bande).
  std::int32_t novelty_of(std::int64_t ratio_pm, const std::array<std::int32_t, kBands>& bands, std::int32_t excess_term = 0) const {
    const std::int32_t level_term = detail::clamp_pm((ratio_pm - 2500) * 1000 / 5000);
    if (!reference_ready()) return level_term;
    const std::int32_t shape_term = detail::clamp_pm((shape_z_pm(bands) - 4000) * 1000 / 5000);
    return std::max({level_term, shape_term, excess_term});
  }
  // Rapport (en millièmes) entre la puissance d'une bande et celle apprise, pour la pire bande. Le plancher de la puissance apprise (0,2 % du
  // total) évite de diviser par un fond presque vide dans les bandes aiguës. 0 tant qu'il n'y a pas de référence non nulle.
  std::int64_t worst_band_excess_pm(const std::array<double, kBands>& bp) const {
    double ref_total = 0.0;
    for (std::size_t k = 1; k < kBins; ++k) ref_total += ref_pow_[k];
    if (!(ref_total > 0.0)) return 0;
    double worst = 0.0;
    for (std::size_t b = 0; b < kBands; ++b) {
      double rp = 0.0;
      for (std::size_t k = kBandEdge[b]; k < kBandEdge[b + 1]; ++k) rp += ref_pow_[k];
      rp = std::max(rp, 0.002 * ref_total);
      worst = std::max(worst, bp[b] / rp);
    }
    return static_cast<std::int64_t>(std::min(worst, 1.0e6) * 1000.0);
  }
  // Nouveauté d'une trame : la forme spectrale et les puissances par bande d'une seule trame de 16 ms fluctuent trop (bruit de mesure) ; on les
  // compare à la moyenne des 4 dernières trames valides, ce qui évite de signaler « inhabituel » un fond pourtant stationnaire.
  std::int32_t frame_novelty(const Features& ft, std::int64_t ratio) {
    if (!ft.valid) return 0;
    band_hist_[band_hist_pos_] = ft.band_pm;
    for (std::size_t b = 0; b < kBands; ++b) {
      double sum = 0.0;
      for (std::size_t k = kBandEdge[b]; k < kBandEdge[b + 1]; ++k) sum += ft.power[k];
      bpow_hist_[band_hist_pos_][b] = sum;
    }
    band_hist_pos_ = (band_hist_pos_ + 1) % band_hist_.size();
    band_hist_n_ = std::min<std::size_t>(band_hist_n_ + 1, band_hist_.size());
    std::array<std::int32_t, kBands> avg{};
    std::array<double, kBands> avg_pow{};
    for (std::size_t b = 0; b < kBands; ++b) {
      std::int64_t sum = 0;
      double psum = 0.0;
      for (std::size_t i = 0; i < band_hist_n_; ++i) {
        sum += band_hist_[i][b];
        psum += bpow_hist_[i][b];
      }
      avg[b] = static_cast<std::int32_t>(sum / static_cast<std::int64_t>(band_hist_n_));
      avg_pow[b] = psum / static_cast<double>(band_hist_n_);
    }
    const std::int32_t excess_term = reference_ready() ? detail::clamp_pm((worst_band_excess_pm(avg_pow) - 6000) * 1000 / 18000) : 0;
    return novelty_of(ratio, avg, excess_term);
  }

  void event_machine(const idl::MicArrayFrame&, const Features& ft, std::int64_t ratio, std::int64_t rms, TimeNs capture_ns, Frame& out) {
    if (active_) {
      if (!ev_.on) {
        ev_ = Event{};
        ev_.on = true;
        ev_.onset = capture_ns;
        ev_.pre_rms = prev_rms_;
        ev_.rms1 = rms;
        ev_.ratio1 = ratio;
      }
      ev_.quiet = 0;
      ev_.ratio_peak = std::max(ev_.ratio_peak, ratio);
      ++ev_.frames;
      if (ev_.frames <= 4) ev_.rms_w[static_cast<std::size_t>(ev_.frames - 1)] = rms;
      ev_.peak_rms = std::max(ev_.peak_rms, rms);
      if (ft.valid) {
        for (std::size_t b = 0; b < kBands; ++b) ev_.band_sum[b] += ft.band_pm[b];
        ev_.peak_ratio_sum += ft.peak_ratio_pm;
        ev_.above_sum += ft.above_mean_pm;
        ev_.ac_sum += ft.ac_pm;
        ev_.lowmid_sum += ft.lowmid_pm;
        if (ft.peak_ratio_pm > ev_.peak_ratio_best) {
          ev_.peak_ratio_best = ft.peak_ratio_pm;
          ev_.peak_hz_best = ft.peak_hz;
        }
        ev_.speech_frames += is_speechlike(ft) ? 1 : 0;
        ev_.tonal_frames += is_tonal(ft) ? 1 : 0;
      }
      if (!ev_.confirmed && ev_.frames >= cfg_.classify_frames) emit(out);
    } else if (ev_.on) {
      if (!ev_.confirmed && ev_.quiet == 0) {  // première trame calme : le son vient de s'éteindre
        ev_.ended = true;
        const bool strong_single = ev_.frames == 1 && ev_.ratio1 >= cfg_.single_frame_ratio_pm;
        if (ev_.frames >= cfg_.confirm_frames || strong_single) emit(out);
        else ev_.confirmed = true;  // parasite : consommé sans publication
      }
      if (++ev_.quiet >= cfg_.hangover_frames) ev_ = Event{};
    }
  }

  void emit(Frame& out) {
    ev_.confirmed = true;
    const std::int64_t n = std::max<std::int32_t>(ev_.frames, 1);
    std::array<std::int32_t, kBands> bands{};
    for (std::size_t b = 0; b < kBands; ++b) bands[b] = static_cast<std::int32_t>(ev_.band_sum[b] / n);
    const std::int32_t peak_ratio = static_cast<std::int32_t>(ev_.peak_ratio_sum / n);
    const std::int32_t above = static_cast<std::int32_t>(ev_.above_sum / n);
    Detected d;
    d.onset_ns = ev_.onset;
    d.duration_ms = static_cast<std::int32_t>(ev_.frames * 16);
    d.level_permille = static_cast<std::int32_t>(std::min<std::int64_t>(ev_.peak_rms * 1000 / 32768, 1000));
    const bool tonal = ev_.tonal_frames * 2 >= ev_.frames && peak_ratio >= 600;
    const bool speech = !tonal && ev_.speech_frames * 2 >= ev_.frames && ev_.speech_frames > 0 && above < 200;
    const bool steep = ev_.pre_rms > 0 ? ev_.peak_rms * 1000 / std::max<std::int64_t>(ev_.pre_rms, 1) >= 2200 : true;
    const std::int64_t rms_last = ev_.rms_w[static_cast<std::size_t>(std::min<std::int32_t>(ev_.frames, 4) - 1)];
    const bool decaying = ev_.ended ? ev_.frames <= 3 : (ev_.frames >= 3 && rms_last * 1000 <= ev_.peak_rms * 700);
    const bool impact = !tonal && !speech && steep && decaying && ev_.ratio_peak >= 3000;
    const bool noise = !tonal && !speech && !impact && above >= 150;
    std::array<std::int32_t, 5> score{{20, 30, 30, 40, 100}};  // alarme, voix, impact, salve de bruit, inconnu
    d.kind = idl::SoundKind::unknown;
    if (tonal) {
      d.kind = idl::SoundKind::tonal_alarm;
      score[0] = 900;
    } else if (speech) {
      d.kind = idl::SoundKind::speech;
      score[1] = 800;
    } else if (impact) {
      d.kind = idl::SoundKind::impact;
      score[2] = 850;
    } else if (noise) {
      d.kind = idl::SoundKind::noise_burst;
      score[3] = 700;
    } else {
      score[4] = 600;
    }
    std::int32_t total = 0;
    for (const std::int32_t s : score) total += s;
    static constexpr std::array<const char*, 5> names{{"tonal_alarm", "speech", "impact", "noise_burst", "unknown"}};
    std::int32_t given = 0;
    std::size_t top = 0;
    for (std::size_t i = 0; i < 5; ++i) {
      if (score[i] > score[top]) top = i;
    }
    std::vector<idl::ClassProb> probs;
    for (std::size_t i = 0; i < 5; ++i) {
      const std::int32_t p = score[i] * 1000 / total;
      given += p;
      probs.push_back({names[i], static_cast<float>(p) / 1000.0F});
    }
    probs[top].probability += static_cast<float>(1000 - given) / 1000.0F;
    d.probs = std::move(probs);
    d.voice = speech;
    d.why = "tonal=" + std::to_string(tonal) + " speech=" + std::to_string(speech) + " steep=" + std::to_string(steep) + " decay=" + std::to_string(decaying) +
            " ratio1=" + std::to_string(ev_.ratio1) + " peak=" + std::to_string(peak_ratio) + "@" + std::to_string(ev_.peak_hz_best) +
            " above=" + std::to_string(above) + " ac=" + std::to_string(ev_.ac_sum / n) + " lowmid=" + std::to_string(ev_.lowmid_sum / n) +
            " sp=" + std::to_string(ev_.speech_frames) + "/" + std::to_string(ev_.frames) + " pre=" + std::to_string(ev_.pre_rms) + " r1=" +
            std::to_string(ev_.rms1) + " rl=" + std::to_string(rms_last) + " ended=" + std::to_string(ev_.ended) + " n=" + std::to_string(ev_.frames);
    const auto [az, sd] = doa(ring_sum(static_cast<std::size_t>(std::min(ev_.frames, static_cast<std::int32_t>(kRing)))));
    d.azimuth_mrad = az;
    d.azimuth_sd_mrad = std::max<std::int32_t>(sd, static_cast<std::int32_t>(1'200'000 / std::max<std::int64_t>(ev_.ratio1, 1000)));
    d.novelty_permille = novelty_of(ev_.ratio1, bands);
    if (d.kind == idl::SoundKind::speech) {
      const bool recent = have_speech_ && d.onset_ns - last_speech_ns_ <= static_cast<TimeNs>(cfg_.speech_merge_ms) * 1'000'000;
      if (recent && angular_distance_mrad(az, last_speech_az_) <= cfg_.speech_merge_mrad) {
        ++merged_;  // la même parole continue : ni nouvel événement ni nouvelle piste d'attention
        return;
      }
      have_speech_ = true;
      last_speech_ns_ = d.onset_ns;
      last_speech_az_ = az;
    }
    out.event = std::move(d);
  }

  static std::int32_t angular_distance_mrad(std::int32_t a, std::int32_t b) {
    constexpr std::int64_t kFull = 6283;  // 2 pi en mrad
    std::int64_t d = std::abs(static_cast<std::int64_t>(a) - b) % kFull;
    if (d > kFull / 2) d = kFull - d;
    return static_cast<std::int32_t>(d);
  }

  AudioConfig cfg_;
  std::array<double, kFrameSamples> cos_{}, sin_{}, win_{};
  std::array<std::size_t, 6> pair_i_{}, pair_j_{};
  std::array<double, 6> dx_{}, dy_{};
  std::array<std::array<std::int32_t, kFrameSamples>, 4> x_{};
  std::array<double, kFrameSamples> mono_{};
  std::array<XC, kRing> ring_{};
  std::array<double, kAz> cosk_{}, sink_{};
  std::size_t ring_pos_ = 0;
  std::int64_t floor_ = 1;
  std::int32_t floor_frames_ = 0;
  bool active_ = false;
  std::int64_t prev_rms_ = 0;
  Event ev_;
  std::int32_t speech_hits_ = 0, vad_hold_ = 0;
  bool voice_ = false;
  std::int32_t voice_az_ = 0;
  std::int32_t nov_ema_ = 0;
  std::array<std::array<std::int32_t, kBands>, 4> band_hist_{};
  std::array<std::array<double, kBands>, 4> bpow_hist_{};
  std::size_t band_hist_pos_ = 0, band_hist_n_ = 0;
  std::array<std::int64_t, kBands> ref_mean_{}, ref_dev_{};
  std::array<double, kBins> ref_pow_{};  // puissance moyenne par bin du fond appris (soustraction spectrale)
  std::int32_t ref_frames_ = 0;
  std::uint64_t frames_ = 0, rejected_ = 0, merged_ = 0;
  bool have_speech_ = false;
  TimeNs last_speech_ns_ = 0;
  std::int32_t last_speech_az_ = 0;
  mutable std::uint64_t ops_ = 0;  // compteur d'opérations de référence (PRF-03) : aussi incrémenté par les méthodes const d'estimation
};

// ---------------------------------------------------------------------------------------------------------------- composant de bus

class AudioNode {
 public:
  AudioNode(platform::Bus& bus, const platform::Clock& clock, AudioConfig cfg = AudioConfig{})
      : clock_(clock),
        front_(cfg),
        event_out_(bus, clock, p3::topics::kSrcSoundEvents, p3::topics::kSoundEvents),
        scene_out_(bus, clock, p3::topics::kSrcAudioScene, p3::topics::kAudioScene),
        resource_out_(bus, clock, "audio/resources", p3::topics::kResourceReports),
        inbox_([this](executive::Inbound& m) { handle(m); }, 256) {
    const auto post = [this](std::string_view topic, const platform::MessagePtr& m) { inbox_.post(executive::Inbound{std::string(topic), m}); };
    for (const char* t : {p3::topics::kMicFrames, executive::topics::kTick, p3::topics::kShedDirective}) subs_.push_back(bus.subscribe(t, post));
  }
  AudioNode(const AudioNode&) = delete;
  AudioNode& operator=(const AudioNode&) = delete;

  std::uint64_t frames_in() const { return frames_in_; }
  std::uint64_t frames_rejected() const { return front_.rejected(); }
  std::uint64_t events_out() const { return events_out_; }
  std::uint64_t ops_total() const { return front_.ops(); }
  std::uint64_t dropped() const { return inbox_.dropped(); }
  std::uint64_t decode_errors() const { return decode_errors_; }
  bool degraded() const { return degraded_; }
  const AudioFrontend& frontend() const { return front_; }

 private:
  void handle(executive::Inbound& in) {
    const platform::Message& m = *in.msg;
    if (m.env.source.rfind("audio/", 0) == 0) return;
    if (in.topic == p3::topics::kMicFrames) {
      on_frame(m);
    } else if (in.topic == executive::topics::kTick) {
      on_tick(m);
    } else if (in.topic == p3::topics::kShedDirective) {
      const auto d = executive::decode<idl::ShedDirective>(m);
      if (d) degraded_ = p3::allowed_of(*d, idl::LoadClass::perception_extra) == 0;
    }
  }
  void on_frame(const platform::Message& m) {
    ++frames_in_;
    const auto f = executive::decode<idl::MicArrayFrame>(m);
    if (!f) {
      ++decode_errors_;
      return;
    }
    const TimeNs now = clock_.now_ns();
    const AudioFrontend::Frame r = front_.process(*f, m.env.capture_time_ns, degraded_);
    if (!r.accepted) return;
    if (r.event) {
      const AudioFrontend::Detected& d = *r.event;
      idl::SoundEvent e;
      e.event_id = ++next_event_;
      e.kind = d.kind;
      e.azimuth_mrad = d.azimuth_mrad;
      e.azimuth_sd_mrad = d.azimuth_sd_mrad;
      e.level_permille = d.level_permille;
      e.novelty_permille = d.novelty_permille;
      e.voice = d.voice;
      e.duration_ms = d.duration_ms;
      e.onset_ns = d.onset_ns;
      e.class_probs = d.probs;
      event_out_.send(e, d.onset_ns, {m.env.msg_id}, 0, idl::Provenance::observed, "base_link");
      ++events_out_;
    }
    const bool changed = r.voice_active != last_voice_ || std::abs(r.level_permille - last_level_) >= 50 || r.reference_ready != last_ref_;
    if (changed || now - last_scene_ns_ >= 100 * executive::kMs) {
      idl::AudioScene s;
      s.voice_active = r.voice_active;
      s.voice_azimuth_mrad = r.voice_azimuth_mrad;
      s.level_permille = r.level_permille;
      s.noise_floor_permille = r.noise_floor_permille;
      s.novelty_permille = r.novelty_permille;
      s.reference_ready = r.reference_ready;
      s.version = ++scene_version_;
      scene_out_.send(s, m.env.capture_time_ns, {m.env.msg_id}, 0, idl::Provenance::observed, "base_link");
      last_voice_ = r.voice_active;
      last_level_ = r.level_permille;
      last_ref_ = r.reference_ready;
      last_scene_ns_ = now;
    }
  }
  void on_tick(const platform::Message& m) {  // PRF-03 : budget déclaré et usage réel (1 multiplication-accumulation = 1 ns de référence)
    const std::uint64_t ops = front_.ops();
    idl::ResourceReport r;
    r.component = "audio";
    r.cls = idl::LoadClass::perception_extra;  // l'écoute ne fait pas partie de la perception minimale de sécurité
    r.used_millicores = static_cast<std::int32_t>(std::min<std::uint64_t>((ops - last_ops_) / 1000 / 100, 100'000));
    r.budget_millicores = 40;
    r.backlog_ms = static_cast<std::int32_t>(inbox_.depth());
    r.tick_seq = ++tick_seq_;
    last_ops_ = ops;
    resource_out_.send(r, clock_.now_ns(), {m.env.msg_id});
  }

  const platform::Clock& clock_;
  AudioFrontend front_;
  executive::Out<idl::SoundEvent> event_out_;
  executive::Out<idl::AudioScene> scene_out_;
  executive::Out<idl::ResourceReport> resource_out_;
  std::uint64_t frames_in_ = 0, events_out_ = 0, decode_errors_ = 0, next_event_ = 0, scene_version_ = 0, tick_seq_ = 0, last_ops_ = 0;
  bool degraded_ = false, last_voice_ = false, last_ref_ = false;
  std::int32_t last_level_ = 0;
  TimeNs last_scene_ns_ = -1'000'000'000'000;
  executive::Mailbox<executive::Inbound> inbox_;
  std::vector<platform::Subscription> subs_;
};

}  // namespace acai::audio
