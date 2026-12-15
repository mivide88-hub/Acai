// Perception sonore (PER-07) : activité vocale, direction de la source, classification, écart à la référence apprise ; composant de bus.
// Les sons sont synthétiques (sim/sound_scene.hpp, sim/audio_sweep.hpp) : ces tests bornent ce que les règles savent faire sur ce corpus.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <set>
#include <string>
#include <vector>

#include "../testing.hpp"
#include "acai/audio/audio.hpp"
#include "acai/sim/audio_sweep.hpp"
#include "acai/sim/exec_world.hpp"
#include "p3_support.hpp"

using namespace acai;
using acai::executive::Out;
namespace et = acai::executive::topics;
namespace pt = acai::p3::topics;

namespace {

constexpr std::int64_t kFrameNs = 16'000'000;
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

// Fait passer n trames d'une scène par un frontal ; rassemble les événements et les états de trame.
struct Run {
  std::vector<audio::AudioFrontend::Detected> events;
  std::vector<audio::AudioFrontend::Frame> frames;
};
Run feed(audio::AudioFrontend& fe, sim::SoundScene& sc, int n, int& index, bool degraded = false) {
  Run r;
  for (int i = 0; i < n; ++i, ++index) {
    audio::AudioFrontend::Frame f = fe.process(sc.next(), static_cast<std::int64_t>(index) * kFrameNs, degraded);
    if (f.event) r.events.push_back(*f.event);
    r.frames.push_back(std::move(f));
  }
  return r;
}

struct AudRig {
  platform::SimClock clock;
  platform::InMemoryBus bus;
  sim::Probe probe{bus};
  audio::AudioNode node;
  sim::SoundScene scene;
  Out<idl::MicArrayFrame> mic{bus, clock, "hal/mics", pt::kMicFrames};
  Out<idl::Tick> tick{bus, clock, "sched/tick", et::kTick};
  Out<idl::ShedDirective> shed{bus, clock, "sched/shed", pt::kShedDirective};
  std::uint64_t seq = 0, version = 0;
  platform::TimeNs next_tick = 100'000'000;
  std::vector<std::uint64_t> frame_msg_ids;

  explicit AudRig(audio::AudioConfig cfg = audio::AudioConfig{}) : node(bus, clock, cfg) {}

  void frames(int n) {
    for (int i = 0; i < n; ++i) {
      clock.advance_ns(kFrameNs);
      const auto m = mic.send(scene.next(), clock.now_ns(), {}, 0, idl::Provenance::observed, "base_link");
      frame_msg_ids.push_back(m->env.msg_id);
      while (clock.now_ns() >= next_tick) {
        idl::Tick t;
        t.sequence = ++seq;
        t.period_ns = 100'000'000;
        tick.send(t, clock.now_ns());
        next_tick += 100'000'000;
      }
    }
  }
  void shed_perception_extra(bool on) {
    idl::ShedDirective d;
    d.version = ++version;
    d.level = on ? 4 : 0;
    if (on) d.actions = {{idl::LoadClass::perception_extra, 0}};
    shed.send(d, clock.now_ns());
  }
};

sim::SoundSource speech_at(double az_deg, double start_s, double dur_s = 0.8, double dist = 1.5) {
  sim::SweepCase c;
  c.truth = idl::SoundKind::speech;
  c.azimuth_deg = az_deg;
  c.distance_m = dist;
  sim::SoundSource s = sim::sweep_source(c, start_s);
  s.duration_s = dur_s;
  return s;
}

}  // namespace

// ------------------------------------------------------------------------------------------------ configuration et trames invalides

ACAI_TEST(audio_default_config_is_valid_and_bad_ones_are_refused) {
  CHECK(audio::validate(audio::AudioConfig{}).empty());
  const auto bad = [](auto mutate) {
    audio::AudioConfig c;
    mutate(c);
    return !audio::validate(c).empty();
  };
  CHECK(bad([](audio::AudioConfig& c) { c.sample_rate_hz = 8000; }));
  CHECK(bad([](audio::AudioConfig& c) { c.channels = 2; }));
  CHECK(bad([](audio::AudioConfig& c) { c.sound_speed_mps = 0.0; }));
  CHECK(bad([](audio::AudioConfig& c) { c.on_ratio_pm = c.off_ratio_pm; }));
  CHECK(bad([](audio::AudioConfig& c) { c.off_ratio_pm = 900; }));
  CHECK(bad([](audio::AudioConfig& c) { c.confirm_frames = 0; }));
  CHECK(bad([](audio::AudioConfig& c) { c.classify_frames = 5; }));
  CHECK(bad([](audio::AudioConfig& c) { c.reference_frames = 5; }));
  CHECK(bad([](audio::AudioConfig& c) { c.speech_merge_ms = -1; }));
  CHECK(bad([](audio::AudioConfig& c) { c.speech_merge_mrad = 4000; }));
}

ACAI_TEST(audio_malformed_frames_are_rejected_and_counted_without_side_effects) {
  audio::AudioFrontend fe;
  idl::MicArrayFrame f;
  f.sample_rate_hz = 16000;
  f.channels = 4;
  f.samples.assign(256 * 4, 0);
  CHECK(fe.process(f, 0).accepted);
  const auto bad = [&](auto mutate) {
    idl::MicArrayFrame g = f;
    mutate(g);
    return fe.process(g, 0).accepted;
  };
  CHECK(!bad([](idl::MicArrayFrame& g) { g.channels = 2; }));
  CHECK(!bad([](idl::MicArrayFrame& g) { g.channels = 0; }));
  CHECK(!bad([](idl::MicArrayFrame& g) { g.sample_rate_hz = 48000; }));
  CHECK(!bad([](idl::MicArrayFrame& g) { g.samples.resize(100); }));
  CHECK(!bad([](idl::MicArrayFrame& g) { g.samples.clear(); }));
  CHECK(!bad([](idl::MicArrayFrame& g) { g.samples.resize(256 * 4 + 4, 7); }));
  CHECK_EQ(fe.rejected(), std::uint64_t{6});
  CHECK_EQ(fe.frames(), std::uint64_t{1});
  CHECK(fe.process(f, 0).accepted);  // un flux sain continue après les rejets
  CHECK_EQ(fe.frames(), std::uint64_t{2});
}

ACAI_TEST(audio_extreme_samples_do_not_overflow_or_crash) {
  audio::AudioFrontend fe;
  idl::MicArrayFrame f;
  f.sample_rate_hz = 16000;
  f.channels = 4;
  f.samples.resize(256 * 4);
  std::uint64_t events = 0;
  for (int round = 0; round < 40; ++round) {
    for (std::size_t i = 0; i < f.samples.size(); ++i) {
      switch (round % 4) {
        case 0: f.samples[i] = (i / 4) % 2 == 0 ? INT16_MAX : INT16_MIN; break;  // pleine échelle, carré
        case 1: f.samples[i] = INT16_MIN; break;                                  // continu au minimum
        case 2: f.samples[i] = 0; break;                                          // silence numérique
        default: f.samples[i] = static_cast<std::int16_t>((i * 7919U) % 65536U); break;
      }
    }
    const audio::AudioFrontend::Frame r = fe.process(f, round * kFrameNs);
    CHECK(r.accepted);
    CHECK(r.level_permille >= 0 && r.level_permille <= 1000);
    CHECK(r.noise_floor_permille >= 0 && r.noise_floor_permille <= 1000);
    CHECK(r.novelty_permille >= 0 && r.novelty_permille <= 1000);
    if (r.event) {
      ++events;
      CHECK(r.event->azimuth_mrad >= -3142 && r.event->azimuth_mrad <= 3142);
      CHECK(r.event->azimuth_sd_mrad >= 0 && r.event->azimuth_sd_mrad <= 3142);
      CHECK(r.event->level_permille >= 0 && r.event->level_permille <= 1000);
    }
  }
  (void)events;
}

// ------------------------------------------------------------------------------------------------ fausses alarmes

ACAI_TEST(audio_stationary_backgrounds_never_raise_an_event) {
  for (int variant = 0; variant < 3; ++variant) {
    sim::SoundScene sc(sim::sweep_ambient(variant));
    audio::AudioFrontend fe;
    int idx = 0;
    const Run r = feed(fe, sc, 2500, idx);  // 40 s
    CHECK_EQ(r.events.size(), std::size_t{0});
    CHECK(fe.reference_ready());
    std::int32_t worst_novelty = 0;
    for (std::size_t i = 400; i < r.frames.size(); ++i) {
      CHECK(!r.frames[i].active);
      CHECK(!r.frames[i].voice_active);
      worst_novelty = std::max(worst_novelty, r.frames[i].novelty_permille);
    }
    CHECK(worst_novelty <= 150);  // un fond stationnaire appris n'est pas « inhabituel » (mesuré : <= 62 sur le corpus)
  }
}

ACAI_TEST(audio_a_start_from_silence_is_a_real_event_not_a_crash) {
  sim::SoundScene sc;
  sc.set_ambient_enabled(false);
  audio::AudioFrontend fe;
  int idx = 0;
  feed(fe, sc, 200, idx);  // silence numérique
  sc.set_ambient_enabled(true);
  const Run r = feed(fe, sc, 100, idx);  // le fond arrive d'un coup : c'est bien un son qui démarre
  for (const auto& f : r.frames) CHECK(f.novelty_permille >= 0 && f.novelty_permille <= 1000);
  CHECK(r.events.size() <= std::size_t{1});
}

// ------------------------------------------------------------------------------------------------ précision sur le corpus synthétique

ACAI_TEST(audio_sources_within_3m_are_all_detected_classified_and_localised) {
  const sim::SweepReport r = sim::run_sweep(audio::AudioConfig{}, {-120, -10, 75, 170}, {1.0, 3.0});
  CHECK_EQ(r.cases, 5 * 4 * 2 * 3);
  CHECK_EQ(r.missed, 0);
  CHECK_EQ(r.correct, r.cases);  // 100 % à 1 m et 3 m sur ce corpus (mesure : 210 cas sur 210 pour la grille complète)
  CHECK_EQ(r.duplicates, 0);     // un son = un événement (la parole continue est fusionnée)
  CHECK_EQ(r.false_events, 0);
  CHECK(r.az_p95_deg <= 5.0);  // mesure : p95 4,4 deg, max 5,8 deg — les pires cas sont les « inconnus » graves, dont l'écart-type annoncé est de ~56 deg
  CHECK(r.az_max_deg <= 7.0);
  CHECK(r.ambient_novelty_max <= 150);
  CHECK(r.mean_novelty() >= 550.0);  // les événements sont bien « inhabituels » par rapport au fond appris (mesure : 665 sur la grille complète)
}

ACAI_TEST(audio_far_sources_degrade_gracefully_and_say_so) {
  const sim::SweepReport r = sim::run_sweep(audio::AudioConfig{}, {-120, 20}, {6.0});
  CHECK_EQ(r.false_events, 0);
  CHECK_EQ(r.duplicates, 0);
  CHECK(r.accuracy() >= 0.6);  // à 6 m, SNR faible : mesure 69 % sur la grille complète
  // Ce qui est manqué ne l'est que parmi les salves de bruit large bande (faible énergie par trame) ; jamais une voix, une alarme, un inconnu.
  CHECK_EQ(r.confusion[sim::sweep_index(idl::SoundKind::tonal_alarm)][sim::kSweepKinds], 0);
  CHECK_EQ(r.confusion[sim::sweep_index(idl::SoundKind::speech)][sim::kSweepKinds], 0);
  CHECK_EQ(r.confusion[sim::sweep_index(idl::SoundKind::unknown)][sim::kSweepKinds], 0);
  // L'incertitude en direction reflète le rapport signal/bruit : plus large à 6 m qu'à 1 m, pour un même son.
  sim::SweepCase near_c, far_c;
  near_c.truth = far_c.truth = idl::SoundKind::speech;
  near_c.azimuth_deg = far_c.azimuth_deg = 30.0;
  near_c.distance_m = 1.0;
  far_c.distance_m = 6.0;
  const sim::SweepOutcome on = sim::run_sweep_case(near_c), of = sim::run_sweep_case(far_c);
  CHECK(on.detected && of.detected);
  CHECK(of.azimuth_sd_mrad > on.azimuth_sd_mrad);
  CHECK(on.azimuth_sd_mrad >= 0 && of.azimuth_sd_mrad <= 3142);
}

ACAI_TEST(audio_direction_of_a_high_pure_tone_is_wrong_but_never_confidently_wrong) {
  // 2,5 kHz : la longueur d'onde (13,7 cm) est plus courte que deux fois la base du réseau (12 cm) : la phase est ambiguë (repliement). La direction
  // est alors FAUSSE (mesure : 72 degrés d'erreur pour une alarme à 130 degrés) ; le module le sait et annonce environ 56 degrés d'écart-type.
  sim::SweepCase c;
  c.truth = idl::SoundKind::tonal_alarm;
  c.azimuth_deg = 130.0;
  c.distance_m = 1.0;
  c.variant = 2;
  const sim::SweepOutcome bad = sim::run_sweep_case(c);
  CHECK(bad.detected);
  CHECK(bad.predicted == idl::SoundKind::tonal_alarm);  // la classe, elle, est juste
  CHECK(bad.az_err_deg > 30.0);
  CHECK(bad.azimuth_sd_mrad >= 800);
  CHECK(bad.az_err_deg <= 5.0 + 2.5 * (static_cast<double>(bad.azimuth_sd_mrad) / 1000.0 * 180.0 / platform::detmath::kPi));
  // la même alarme à une fréquence plus basse (800 Hz) est localisée au degré près
  c.variant = 0;
  const sim::SweepOutcome good = sim::run_sweep_case(c);
  CHECK(good.detected);
  CHECK(good.az_err_deg <= 7.0);
}

ACAI_TEST(audio_direction_is_resolved_all_around_the_robot) {
  sim::SweepCase c;
  c.truth = idl::SoundKind::speech;
  c.distance_m = 2.0;
  const sim::SweepWarm warm = sim::make_sweep_warm(0);
  double worst = 0.0;
  for (int az = -180; az < 180; az += 15) {
    c.azimuth_deg = az;
    const sim::SweepOutcome o = sim::run_sweep_case(c, warm);
    CHECK(o.detected);
    worst = std::max(worst, o.az_err_deg);
  }
  CHECK(worst <= 6.0);
  // Convention de base_link : 0 = devant, positif vers la gauche (x devant, y à gauche).
  audio::AudioFrontend fe;
  sim::SoundScene sc;
  int idx = 0;
  feed(fe, sc, 400, idx);
  sim::SoundSource left = speech_at(90.0, sc.time_s() + 0.2);
  sc.add(left);
  const Run r = feed(fe, sc, 120, idx);
  CHECK(!r.events.empty());
  if (!r.events.empty()) CHECK(std::abs(r.events[0].azimuth_mrad - 1571) <= 100);
}

// ------------------------------------------------------------------------------------------------ activité vocale

ACAI_TEST(audio_voice_activity_tracks_speech_only_and_points_at_the_speaker) {
  sim::SoundScene sc;
  audio::AudioFrontend fe;
  int idx = 0;
  feed(fe, sc, 400, idx);
  const double t0 = sc.time_s() + 0.3;
  sc.add(speech_at(60.0, t0, 0.8));
  const Run r = feed(fe, sc, 150, idx);
  int voiced = 0, wrong_direction = 0;
  for (std::size_t i = 0; i < r.frames.size(); ++i) {
    const double t = static_cast<double>(400 + i) * 0.016;
    if (r.frames[i].voice_active) {
      ++voiced;
      CHECK(t >= t0 - 0.02 && t <= t0 + 0.8 + 0.3);  // jamais de voix avant ni longtemps après
      const double err = std::fabs(sim::angle_diff_deg(r.frames[i].voice_azimuth_mrad / 1000.0 * kRadToDeg, 60.0));
      if (err > 8.0) ++wrong_direction;
    }
  }
  CHECK(voiced >= 30);  // 0,8 s de parole = 50 trames : la plupart sont reconnues
  CHECK(wrong_direction <= 2);
  CHECK(!r.events.empty() && r.events[0].voice);

  // Les sons non vocaux ne déclenchent jamais l'activité vocale.
  for (const idl::SoundKind k : {idl::SoundKind::tonal_alarm, idl::SoundKind::impact, idl::SoundKind::noise_burst}) {
    sim::SweepCase c;
    c.truth = k;
    c.azimuth_deg = -45.0;
    c.distance_m = 2.0;
    sim::SoundScene s2;
    audio::AudioFrontend f2;
    int i2 = 0;
    feed(f2, s2, 400, i2);
    s2.add(sim::sweep_source(c, s2.time_s() + 0.3));
    const Run r2 = feed(f2, s2, 120, i2);
    for (const auto& f : r2.frames) CHECK(!f.voice_active);
    for (const auto& e : r2.events) CHECK(!e.voice);
  }
}

ACAI_TEST(audio_continuous_speech_is_not_one_event_per_syllable) {
  const auto count_voices = [](const std::vector<sim::SoundSource>& sources, audio::AudioFrontend& fe) {
    sim::SoundScene sc;
    int idx = 0;
    feed(fe, sc, 400, idx);
    const double t0 = sc.time_s();
    for (sim::SoundSource s : sources) {
      s.start_s += t0;
      sc.add(s);
    }
    const Run r = feed(fe, sc, 400, idx);
    int n = 0;
    for (const auto& e : r.events) n += e.kind == idl::SoundKind::speech ? 1 : 0;
    return n;
  };
  {  // deux élans de voix, même direction, 0,3 s d'écart : une seule parole
    audio::AudioFrontend fe;
    CHECK_EQ(count_voices({speech_at(-30.0, 0.3, 0.4), speech_at(-30.0, 1.0, 0.4)}, fe), 1);
    CHECK_EQ(fe.merged(), std::uint64_t{1});
  }
  {  // la même chose 2 s plus tard : une nouvelle parole
    audio::AudioFrontend fe;
    CHECK_EQ(count_voices({speech_at(-30.0, 0.3, 0.4), speech_at(-30.0, 2.7, 0.4)}, fe), 2);
    CHECK_EQ(fe.merged(), std::uint64_t{0});
  }
  {  // une autre direction n'est jamais fusionnée avec la première
    audio::AudioFrontend fe;
    CHECK_EQ(count_voices({speech_at(-90.0, 0.3, 0.4), speech_at(90.0, 1.0, 0.4)}, fe), 2);
  }
  {  // une phrase de 6 s : au plus un événement par seconde et par direction (pas un par syllabe)
    audio::AudioFrontend fe;
    const int n = count_voices({speech_at(-30.0, 0.2, 6.0)}, fe);
    CHECK(n >= 1 && n <= 8);
  }
  {  // fusion désactivée : le comportement brut (un événement par élan) est de nouveau visible
    audio::AudioConfig cfg;
    cfg.speech_merge_ms = 0;
    audio::AudioFrontend fe(cfg);
    CHECK_EQ(count_voices({speech_at(-30.0, 0.3, 0.4), speech_at(-30.0, 1.0, 0.4)}, fe), 2);
  }
}

// ------------------------------------------------------------------------------------------------ nouveauté / référence apprise

ACAI_TEST(audio_a_quiet_new_whine_is_unusual_even_without_being_an_event_then_becomes_normal) {
  sim::AmbientProfile a;
  sim::SoundScene sc(a);
  audio::AudioFrontend fe;
  int idx = 0;
  feed(fe, sc, 400, idx);
  CHECK(fe.reference_ready());
  // Un sifflement continu de 2 kHz, trop faible pour dépasser le seuil d'activité (pas d'événement), mais absent du fond appris.
  sim::SoundSource whine;
  whine.kind = idl::SoundKind::tonal_alarm;
  whine.f0_hz = 2000.0;
  whine.amplitude = 400.0;
  whine.distance_m = 1.0;
  whine.azimuth_rad = 0.5;
  whine.start_s = sc.time_s();
  whine.duration_s = 1000.0;
  sc.add(whine);
  const Run first = feed(fe, sc, 120, idx);
  std::int32_t peak = 0;
  for (const auto& f : first.frames) peak = std::max(peak, f.novelty_permille);
  CHECK_EQ(first.events.size(), std::size_t{0});
  for (const auto& f : first.frames) CHECK(!f.active);
  CHECK(peak >= 400);  // « il y a un son inhabituel » est visible (mesure : 639 pour cette amplitude)
  feed(fe, sc, 6000, idx);  // ~96 s plus tard, la référence a suivi lentement
  const Run later = feed(fe, sc, 60, idx);
  std::int32_t late_peak = 0;
  for (const auto& f : later.frames) late_peak = std::max(late_peak, f.novelty_permille);
  CHECK(late_peak < 100);  // ce qui dure finit par être le nouveau normal
}

ACAI_TEST(audio_a_similar_background_change_is_not_an_alarm) {
  sim::AmbientProfile a;
  sim::SoundScene sc(a);
  audio::AudioFrontend fe;
  int idx = 0;
  feed(fe, sc, 400, idx);
  sim::AmbientProfile b = a;  // autre ronflement, autre couleur, niveau voisin
  b.hum_hz = 190.0;
  b.lowpass = 0.5;
  b.noise_rms = 90.0;
  sc.set_ambient(b);
  const Run r = feed(fe, sc, 400, idx);
  CHECK(r.events.size() <= std::size_t{1});
  for (const auto& f : r.frames) CHECK(f.novelty_permille <= 400);
}

ACAI_TEST(audio_reference_is_not_learned_from_events_or_while_degraded) {
  sim::SoundScene sc;
  audio::AudioFrontend fe;
  int idx = 0;
  feed(fe, sc, 100, idx);
  CHECK(!fe.reference_ready());
  feed(fe, sc, 300, idx, /*degraded=*/true);  // délesté : la référence ne progresse pas
  CHECK(!fe.reference_ready());
  // Un son fort et long (alarme de 2 kHz pendant 6 s = 375 trames) : tant qu'il dure, la référence ne progresse pas non plus. Sinon un bruit fort
  // deviendrait « le bruit habituel » en quelques secondes et cesserait d'être inhabituel (PER-07).
  sim::SoundSource alarm;
  alarm.kind = idl::SoundKind::tonal_alarm;
  alarm.f0_hz = 2000.0;
  alarm.amplitude = 6000.0;
  alarm.distance_m = 1.0;
  alarm.azimuth_rad = 0.5;
  alarm.start_s = sc.time_s();
  alarm.duration_s = 6.0;
  sc.add(alarm);
  const Run loud = feed(fe, sc, 375, idx);
  CHECK_EQ(loud.events.size(), std::size_t{1});
  int active = 0;
  for (const auto& f : loud.frames) active += f.active ? 1 : 0;
  CHECK(active >= 370);  // le son est actif pendant toute sa durée : sans cela, ce test ne prouverait rien
  CHECK(!fe.reference_ready());
  feed(fe, sc, 300, idx);
  CHECK(fe.reference_ready());
}

// Le banc lui-même. det_sin rend 0 au-delà de 1e4 rad (ADR-0011) : avant la correction de la scène, un ton de 2 kHz s'éteignait après 0,8 s et le
// ronflement du fond après 16 s (son 3e harmonique après 5 s), ce qui vidait de sens les tests de « longue durée ». La scène réduit donc ses phases
// en tours : l'énergie du fond et celle d'un ton ne dépendent plus de l'heure.
ACAI_TEST(sound_scene_tones_and_background_hum_do_not_fade_with_time) {
  const auto energy = [](sim::SoundScene& scene, int frames) {
    double e = 0.0;
    for (int i = 0; i < frames; ++i) {
      const idl::MicArrayFrame f = scene.next();
      for (const std::int16_t v : f.samples) e += static_cast<double>(v) * static_cast<double>(v);
    }
    return e / static_cast<double>(frames);
  };
  sim::SoundScene bg;
  const double early = energy(bg, 20);
  for (int i = 0; i < 3000; ++i) bg.next();  // ~ 48 s plus tard
  const double late = energy(bg, 20);
  CHECK(early > 1e6);
  CHECK(late > 0.6 * early && late < 1.6 * early);  // fond stationnaire (avant la correction : ≈ 0,08)
  sim::SoundScene tone;
  tone.set_ambient_enabled(false);
  sim::SoundSource s;
  s.kind = idl::SoundKind::tonal_alarm;
  s.f0_hz = 2000.0;
  s.amplitude = 4000.0;
  s.distance_m = 1.0;
  s.start_s = 0.0;
  s.duration_s = 40.0;
  tone.add(s);
  const double t0 = energy(tone, 20);
  for (int i = 0; i < 2000; ++i) tone.next();  // 32 s plus tard
  const double t1 = energy(tone, 20);
  CHECK(t0 > 1e6);
  CHECK(t1 > 0.9 * t0 && t1 < 1.1 * t0);
  // la réduction de phase est juste de part et d'autre de la limite du domaine (1e4 rad = 1591,5 tours)
  for (const double cycles : {1590.0, 1591.2, 1592.7, 5000.123, 123456.789}) {
    const double rad = platform::detmath::kTwoPi * cycles;
    CHECK(std::fabs(sim::sound_detail::sin_phase(rad, cycles) - std::sin(rad)) < 1e-8);
  }
}

// ------------------------------------------------------------------------------------------------ événement : durée, instant, probabilités

ACAI_TEST(audio_event_timing_and_probabilities_are_consistent) {
  for (const idl::SoundKind k : {idl::SoundKind::tonal_alarm, idl::SoundKind::speech, idl::SoundKind::impact, idl::SoundKind::noise_burst, idl::SoundKind::unknown}) {
    sim::SoundScene sc;
    audio::AudioFrontend fe;
    int idx = 0;
    feed(fe, sc, 400, idx);
    sim::SweepCase c;
    c.truth = k;
    c.azimuth_deg = 100.0;
    c.distance_m = 1.5;
    const double start = sc.time_s() + 0.3;
    const sim::SoundSource src = sim::sweep_source(c, start);
    sc.add(src);
    const Run r = feed(fe, sc, 120, idx);
    CHECK_EQ(r.events.size(), std::size_t{1});
    if (r.events.empty()) continue;
    const auto& e = r.events[0];
    CHECK(e.kind == k);
    CHECK(std::abs(static_cast<double>(e.onset_ns) / 1e9 - start) <= 0.05);  // début à 50 ms près (3 trames)
    // La durée publiée est celle observée au moment du classement (4 trames = 64 ms, ou la fin du son s'il est plus court) : on ne retarde
    // pas l'alerte pour connaître la durée totale. C'est une borne inférieure, documentée comme telle.
    CHECK(e.duration_ms >= 16 && e.duration_ms <= 64);
    CHECK(e.duration_ms <= static_cast<int>(src.duration_s * 1000.0) + 16);
    CHECK_EQ(e.probs.size(), std::size_t{5});
    double sum = 0.0, best = -1.0;
    std::string best_label;
    for (const auto& p : e.probs) {
      CHECK(p.probability >= 0.0F && p.probability <= 1.0F);
      sum += static_cast<double>(p.probability);
      if (static_cast<double>(p.probability) > best) {
        best = static_cast<double>(p.probability);
        best_label = p.label;
      }
    }
    CHECK(std::fabs(sum - 1.0) <= 0.002);
    const char* expected = k == idl::SoundKind::tonal_alarm ? "tonal_alarm" : k == idl::SoundKind::speech ? "speech" : k == idl::SoundKind::impact ? "impact"
                           : k == idl::SoundKind::noise_burst ? "noise_burst" : "unknown";
    CHECK(best_label == expected);  // la classe annoncée est la plus probable
    CHECK(e.novelty_permille >= 300);
    CHECK_EQ(e.voice, k == idl::SoundKind::speech);
  }
}

// ------------------------------------------------------------------------------------------------ délestage, déterminisme

ACAI_TEST(audio_degraded_mode_keeps_level_and_activity_but_drops_analysis) {
  sim::SoundScene sc;
  audio::AudioFrontend fe;
  int idx = 0;
  feed(fe, sc, 400, idx);
  sim::SweepCase c;
  c.truth = idl::SoundKind::impact;
  c.azimuth_deg = 40.0;
  c.distance_m = 1.0;
  sc.add(sim::sweep_source(c, sc.time_s() + 0.3));
  const std::uint64_t ops0 = fe.ops();
  const Run r = feed(fe, sc, 120, idx, /*degraded=*/true);
  const std::uint64_t degraded_cost = fe.ops() - ops0;
  CHECK(r.events.empty());  // pas d'analyse : pas d'événement
  bool loud = false, active = false;
  for (const auto& f : r.frames) {
    loud = loud || f.level_permille > 40;
    active = active || f.active;
  }
  CHECK(loud && active);  // mais le niveau et l'activité restent disponibles (AudioScene)
  sim::SoundScene sc2;
  audio::AudioFrontend f2;
  int i2 = 0;
  feed(f2, sc2, 400, i2);
  sc2.add(sim::sweep_source(c, sc2.time_s() + 0.3));
  const std::uint64_t o2 = f2.ops();
  const Run r2 = feed(f2, sc2, 120, i2);
  CHECK(!r2.events.empty());
  CHECK(degraded_cost * 4 < f2.ops() - o2);  // et le coût déclaré tombe à moins d'un quart
}

ACAI_TEST(audio_is_deterministic_and_independent_of_the_instance) {
  const auto digest = [](int variant) {
    sim::SoundScene sc(sim::sweep_ambient(variant));
    sim::SweepCase c;
    c.truth = idl::SoundKind::speech;
    c.azimuth_deg = -77.0;
    c.distance_m = 2.5;
    c.variant = variant;
    sc.add(sim::sweep_source(c, 7.0));
    sc.add(sim::sweep_source({idl::SoundKind::impact, 33.0, 1.0, 0}, 8.5));
    audio::AudioFrontend fe;
    std::uint64_t h = 1469598103934665603ULL;
    const auto mix = [&h](std::int64_t v) { h = (h ^ static_cast<std::uint64_t>(v)) * 1099511628211ULL; };
    for (int i = 0; i < 700; ++i) {
      const auto f = fe.process(sc.next(), static_cast<std::int64_t>(i) * kFrameNs);
      mix(f.level_permille);
      mix(f.noise_floor_permille);
      mix(f.novelty_permille);
      mix(f.voice_active ? f.voice_azimuth_mrad : -1);
      if (f.event) {
        mix(static_cast<std::int64_t>(f.event->kind));
        mix(f.event->azimuth_mrad);
        mix(f.event->azimuth_sd_mrad);
        mix(f.event->novelty_permille);
        mix(f.event->duration_ms);
        for (const auto& p : f.event->probs) mix(static_cast<std::int64_t>(p.probability * 1000.0F));
      }
    }
    mix(static_cast<std::int64_t>(fe.ops()));
    return h;
  };
  for (int v = 0; v < 3; ++v) CHECK_EQ(digest(v), digest(v));
  CHECK(digest(0) != digest(1));
  // Deux instances entrelacées trame à trame donnent exactement les mêmes sorties qu'une instance seule.
  sim::SoundScene s1, s2;
  audio::AudioFrontend a, b;
  const sim::SoundSource src = speech_at(10.0, 7.0, 0.6);
  s1.add(src);
  s2.add(src);
  for (int i = 0; i < 560; ++i) {
    const auto fa = a.process(s1.next(), i * kFrameNs);
    const auto fb = b.process(s2.next(), i * kFrameNs);
    CHECK(fa.level_permille == fb.level_permille && fa.novelty_permille == fb.novelty_permille && fa.voice_active == fb.voice_active);
    CHECK(fa.event.has_value() == fb.event.has_value());
    if (fa.event && fb.event) CHECK(fa.event->azimuth_mrad == fb.event->azimuth_mrad && fa.event->kind == fb.event->kind);
  }
}

ACAI_TEST(audio_declared_cost_fits_the_budget_with_margin) {
  sim::SoundScene sc;
  audio::AudioFrontend fe;
  int idx = 0;
  feed(fe, sc, 400, idx);
  sim::SoundSource s = speech_at(20.0, sc.time_s() + 0.1, 100.0, 1.0);
  sc.add(s);  // parole continue, forte : le pire cas pour la chaîne
  const std::uint64_t o0 = fe.ops();
  feed(fe, sc, 400, idx);
  const double per_frame = static_cast<double>(fe.ops() - o0) / 400.0;
  const double millicores_per_tick = per_frame * 6.25 / 1000.0 / 100.0;  // 6,25 trames par tick de 100 ms ; 1 op = 1 ns ; 1 mc = 100 µs/tick
  CHECK(millicores_per_tick > 1.0);
  CHECK(millicores_per_tick <= 40.0 * 0.5);  // le budget déclaré (40 mc) est tenu avec au moins 2 fois de marge sur le pire cas simulé
}

// ------------------------------------------------------------------------------------------------ composant de bus

ACAI_TEST(audio_node_publishes_observed_events_scene_and_resource_reports) {
  AudRig r;
  r.frames(400);
  CHECK(r.node.frontend().reference_ready());
  CHECK_EQ(r.node.events_out(), std::uint64_t{0});
  sim::SweepCase c;
  c.truth = idl::SoundKind::tonal_alarm;
  c.azimuth_deg = 120.0;
  c.distance_m = 2.0;
  r.scene.add(sim::sweep_source(c, r.scene.time_s() + 0.2));
  r.frames(100);
  const auto events = r.probe.all<idl::SoundEvent>(pt::kSoundEvents);
  CHECK_EQ(events.size(), std::size_t{1});
  if (!events.empty()) {
    CHECK(events[0].kind == idl::SoundKind::tonal_alarm);
    CHECK(events[0].event_id >= 1);
    CHECK(std::abs(events[0].azimuth_mrad - 2094) <= 100);
    CHECK(events[0].novelty_permille >= 300);
  }
  bool saw_event = false;
  for (const auto& it : r.probe.items()) {
    if (it.topic != pt::kSoundEvents) continue;
    saw_event = true;
    CHECK(it.msg->env.source.rfind("audio/", 0) == 0);
    CHECK(it.msg->env.provenance == idl::Provenance::observed);  // un son entendu est une observation, jamais une imagination
    CHECK(it.msg->env.frame_id == "base_link");
    CHECK(!it.msg->env.cause_ids.empty());
    if (!it.msg->env.cause_ids.empty()) CHECK(std::find(r.frame_msg_ids.begin(), r.frame_msg_ids.end(), it.msg->env.cause_ids[0]) != r.frame_msg_ids.end());
    CHECK(it.msg->env.capture_time_ns <= it.msg->env.publish_time_ns);
  }
  CHECK(saw_event);
  const auto scenes = r.probe.all<idl::AudioScene>(pt::kAudioScene);
  CHECK(!scenes.empty());
  for (std::size_t i = 1; i < scenes.size(); ++i) CHECK(scenes[i].version > scenes[i - 1].version);
  CHECK(scenes.back().reference_ready);
  const auto reports = r.probe.all<idl::ResourceReport>(pt::kResourceReports);
  CHECK(!reports.empty());
  for (const auto& rep : reports) {
    CHECK(rep.component == "audio");
    CHECK(rep.cls == idl::LoadClass::perception_extra);  // jamais « essentielle » : la sécurité ne dépend pas de l'écoute
    CHECK_EQ(rep.budget_millicores, 40);
    CHECK(rep.used_millicores >= 0 && rep.used_millicores <= 40);
  }
  CHECK_EQ(r.node.decode_errors(), std::uint64_t{0});
  CHECK_EQ(r.node.dropped(), std::uint64_t{0});
}

ACAI_TEST(audio_node_ignores_its_own_publications_and_survives_garbage) {
  AudRig r;
  r.frames(50);
  // Charge utile illisible sous le bon schéma : comptée, sans arrêt du flux.
  auto junk = std::make_shared<platform::Message>();
  junk->env.schema = idl::schema_id_of<idl::MicArrayFrame>();
  junk->env.source = "hal/mics";
  junk->env.capture_time_ns = r.clock.now_ns();
  junk->payload = {0xFF, 0x01, 0x02};
  r.bus.publish(pt::kMicFrames, junk);
  r.bus.publish(pt::kMicFrames, std::make_shared<platform::Message>());
  CHECK_EQ(r.node.decode_errors(), std::uint64_t{2});
  // Trame au mauvais format : rejetée par le frontal.
  idl::MicArrayFrame bad;
  bad.sample_rate_hz = 16000;
  bad.channels = 2;
  bad.samples.assign(512, 100);
  r.mic.send(bad, r.clock.now_ns());
  CHECK_EQ(r.node.frames_rejected(), std::uint64_t{1});
  // Un message « audio/… » sur le topic d'entrée (écho de soi-même) n'est pas retraité.
  const std::uint64_t before = r.node.frames_in();
  Out<idl::MicArrayFrame> echo{r.bus, r.clock, "audio/echo", pt::kMicFrames};
  idl::MicArrayFrame f;
  f.sample_rate_hz = 16000;
  f.channels = 4;
  f.samples.assign(256 * 4, 0);
  echo.send(f, r.clock.now_ns());
  CHECK_EQ(r.node.frames_in(), before);
  r.frames(50);  // et le flux sain continue
  CHECK(r.node.frames_in() >= before + 50);
}

ACAI_TEST(audio_node_degrades_on_shed_directive_and_recovers) {
  AudRig r;
  r.frames(400);
  sim::SweepCase c;
  c.truth = idl::SoundKind::impact;
  c.azimuth_deg = -60.0;
  c.distance_m = 1.0;
  r.shed_perception_extra(true);
  CHECK(r.node.degraded());
  r.scene.add(sim::sweep_source(c, r.scene.time_s() + 0.2));
  r.frames(60);
  CHECK_EQ(r.node.events_out(), std::uint64_t{0});  // délesté : pas d'analyse d'événement
  const auto scenes = r.probe.all<idl::AudioScene>(pt::kAudioScene);
  std::int32_t peak = 0;
  for (const auto& s : scenes) peak = std::max(peak, s.level_permille);
  CHECK(peak > 40);  // mais la scène sonore (niveau) continue d'être publiée
  r.shed_perception_extra(false);
  CHECK(!r.node.degraded());
  r.frames(30);
  sim::SweepCase c2 = c;
  c2.truth = idl::SoundKind::tonal_alarm;
  r.scene.add(sim::sweep_source(c2, r.scene.time_s() + 0.2));
  r.frames(60);
  CHECK(r.node.events_out() >= 1);  // l'écoute reprend dès que la charge le permet
}

ACAI_TEST(audio_node_bounded_backlog_when_flooded) {
  AudRig r;
  // 3000 trames sans que le temps avance : la file est bornée (256), le surplus est compté, jamais accumulé sans limite.
  for (int i = 0; i < 3000; ++i) r.mic.send(r.scene.next(), r.clock.now_ns(), {}, 0, idl::Provenance::observed, "base_link");
  CHECK(r.node.frames_in() + r.node.dropped() <= 3000);
  CHECK(r.node.frames_in() >= 1);
}
