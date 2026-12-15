// Gouverneur de charge (PRF-03, PRF-04, SC-6) : lit le budget et l'usage que chaque module déclare à chaque tick (ResourceReport),
// et, en cas de surcharge, ordonne le délestage DANS L'ORDRE de PRF-04 :
//   1) consolidation hors ligne ; 2) simulation spéculative ; 3) rappel profond et service de langage ;
//   4) perception hors zones d'intérêt et hautes résolutions ; 5) fréquence de la cognition.
// Ne sont JAMAIS délestés (classe « essential ») : superviseur de sécurité, boucle temps réel, estimation d'état, perception minimale de
// sécurité, écriture du journal. Le gouverneur ne touche à aucun module : il publie un ShedDirective que chaque module applique à sa part.
//
// Hystérésis : on monte d'un cran quand la charge dépasse `enter` pendant `up_ticks` ticks ; on ne redescend d'un cran que si la charge
// PRÉVUE après le retour de la classe libérée (sa dernière demande connue) resterait sous `exit` pendant `down_ticks` ticks : sans cela,
// délester ferait baisser la charge, donc relâcher, donc surcharger de nouveau (battement).
// Oubli : le gouverneur ne peut pas voir ce que fait une classe délestée. Si la surcharge a disparu pendant le délestage, la dernière demande
// connue serait fausse pour toujours et la classe ne reviendrait jamais. Cette demande est donc OUBLIÉE linéairement en `demand_forget_ticks`
// ticks (60 s par défaut) : une surcharge qui dure est re-testée au plus une fois par minute, au prix d'un tick de surcharge ; une surcharge
// qui a disparu est rendue sans attendre davantage (essai SC-6, G3). 0 = ne jamais oublier (le comportement de la première version).
//
// Intégration : l'ordonnanceur de P1 possède PRF-03/04 ; ce gouverneur en est une implémentation de référence testée en simulation,
// que P1 peut adopter telle quelle ou remplacer (ADR-0013).
#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "acai/executive/topics.hpp"
#include "acai/executive/types.hpp"
#include "acai/p3/topics.hpp"

namespace acai::p3 {

using executive::Inbound;
using executive::Mailbox;
using executive::Out;
using platform::TimeNs;

struct ShedStep {
  std::array<idl::LoadClass, 2> classes;
  int count;
  const char* name_fr;
};

// Source unique de l'ordre de PRF-04 : le gouverneur et les tests s'y réfèrent.
inline const std::array<ShedStep, 5>& shed_steps() {
  static const std::array<ShedStep, 5> steps{{
      {{idl::LoadClass::consolidation, idl::LoadClass::consolidation}, 1, "consolidation hors ligne"},
      {{idl::LoadClass::simulation, idl::LoadClass::simulation}, 1, "simulation spéculative"},
      {{idl::LoadClass::deep_recall, idl::LoadClass::language}, 2, "rappel profond et service de langage"},
      {{idl::LoadClass::perception_extra, idl::LoadClass::perception_extra}, 1, "perception hors zones d'intérêt et hautes résolutions"},
      {{idl::LoadClass::cognition_core, idl::LoadClass::cognition_core}, 1, "fréquence de la cognition"},
  }};
  return steps;
}
inline constexpr int kMaxShedLevel = 5;
inline constexpr std::array<idl::LoadClass, 7> kAllLoadClasses{{idl::LoadClass::consolidation, idl::LoadClass::simulation, idl::LoadClass::deep_recall,
                                                                idl::LoadClass::language, idl::LoadClass::perception_extra, idl::LoadClass::cognition_core,
                                                                idl::LoadClass::essential}};

// Part autorisée (permille) d'une classe à un niveau de délestage : 1000 = libre, 0 = délestée, 500 = fréquence de la cognition divisée par 2.
inline std::int32_t allowed_permille(int level, idl::LoadClass c) {
  const int lv = std::clamp(level, 0, kMaxShedLevel);
  for (int i = 0; i < lv; ++i) {
    const ShedStep& s = shed_steps()[static_cast<std::size_t>(i)];
    for (int k = 0; k < s.count; ++k) {
      if (s.classes[static_cast<std::size_t>(k)] == c) return c == idl::LoadClass::cognition_core ? 500 : 0;
    }
  }
  return 1000;  // dont `essential` : jamais délestée
}

inline std::int32_t allowed_of(const idl::ShedDirective& d, idl::LoadClass c) {
  for (const auto& a : d.actions) {
    if (a.cls == c) return std::clamp(a.allowed_permille, 0, 1000);
  }
  return 1000;
}

struct LoadConfig {
  std::int32_t capacity_millicores = 4000;  // cœurs-équivalents disponibles pour tout ce qui n'a pas de ressources réservées (PRF-03)
  std::int32_t enter_permille = 900;        // charge >= 90 % : un cran de plus
  std::int32_t exit_permille = 700;         // charge prévue < 70 % : un cran de moins
  std::int64_t up_ticks = 1;
  std::int64_t down_ticks = 20;             // 2 s de calme à 10 Hz
  std::int64_t stale_ms = 1000;             // un rapport plus vieux est ignoré (module muet)
  std::size_t max_components = 64;
  std::int64_t republish_ms = 1000;
  std::int64_t demand_forget_ticks = 600;   // oubli linéaire de la demande d'une classe délestée ; 0 = jamais
};

inline std::string validate(const LoadConfig& c) {
  if (c.capacity_millicores <= 0) return "capacité nulle";
  if (!(c.exit_permille > 0 && c.exit_permille < c.enter_permille && c.enter_permille <= 1000)) return "seuils de charge : 0 < sortie < entrée <= 1000";
  if (c.up_ticks < 1 || c.down_ticks < 1) return "durées d'hystérésis < 1 tick";
  if (c.max_components == 0) return "capacités nulles";
  if (c.demand_forget_ticks < 0) return "durée d'oubli négative";
  return {};
}

class LoadGovernor {
 public:
  LoadGovernor(platform::Bus& bus, const platform::Clock& clock, LoadConfig cfg = LoadConfig{})
      : clock_(clock),
        cfg_(cfg),
        out_(bus, clock, p3::topics::kSrcShed, p3::topics::kShedDirective),
        inbox_([this](Inbound& m) { handle(m); }) {
    const auto post = [this](std::string_view topic, const platform::MessagePtr& m) { inbox_.post(Inbound{std::string(topic), m}); };
    subs_.push_back(bus.subscribe(executive::topics::kTick, post));
    subs_.push_back(bus.subscribe(p3::topics::kResourceReports, post));
  }
  LoadGovernor(const LoadGovernor&) = delete;
  LoadGovernor& operator=(const LoadGovernor&) = delete;

  int level() const { return level_; }
  const idl::ShedDirective& directive() const { return last_; }
  std::int32_t load_permille() const { return load_permille_; }
  std::uint64_t directives_sent() const { return sent_; }
  std::uint64_t level_changes() const { return changes_; }
  std::uint64_t decode_errors() const { return decode_errors_; }
  const std::vector<int>& level_history() const { return history_; }  // un niveau par changement, dans l'ordre (preuve de l'ordre de PRF-04)

 private:
  struct Rec {
    idl::LoadClass cls = idl::LoadClass::essential;
    std::int32_t used = 0;
    std::int32_t demand = 0;  // dernière demande connue quand la classe était libre
    std::uint64_t free_tick = 0;  // dernier tick où la classe était libre (âge de `demand`)
    TimeNs last = 0;
  };
  // Demande mémorisée, oubliée linéairement avec l'âge (voir l'en-tête).
  std::int64_t remembered_demand(const Rec& r) const {
    if (cfg_.demand_forget_ticks <= 0) return r.demand;
    const std::int64_t age = static_cast<std::int64_t>(tick_no_ - std::min(tick_no_, r.free_tick));
    const std::int64_t left = std::max<std::int64_t>(cfg_.demand_forget_ticks - age, 0);
    return static_cast<std::int64_t>(r.demand) * left / cfg_.demand_forget_ticks;
  }

  void handle(Inbound& in) {
    const platform::Message& m = *in.msg;
    if (in.topic == p3::topics::kResourceReports) {
      const auto r = executive::decode<idl::ResourceReport>(m);
      if (!r) {
        ++decode_errors_;
        return;
      }
      if (recs_.find(r->component) == recs_.end() && recs_.size() >= cfg_.max_components) return;  // table pleine : rapport ignoré
      Rec& rec = recs_[r->component];
      rec.cls = r->cls;
      rec.used = std::max<std::int32_t>(r->used_millicores, 0);
      rec.last = clock_.now_ns();
      if (allowed_permille(level_, rec.cls) >= 1000) {  // classe libre : sa consommation EST sa demande
        rec.demand = rec.used;
        rec.free_tick = tick_no_;
      }
    } else if (in.topic == executive::topics::kTick) {
      on_tick(m);
    }
  }

  void on_tick(const platform::Message& m) {
    const TimeNs now = clock_.now_ns();
    ++tick_no_;
    std::int64_t used = 0;
    for (auto& [name, r] : recs_) {
      if (now - r.last <= cfg_.stale_ms * executive::kMs) used += r.used;
    }
    load_permille_ = static_cast<std::int32_t>(std::min<std::int64_t>(used * 1000 / cfg_.capacity_millicores, 1'000'000));
    bool changed = false;
    if (level_ < kMaxShedLevel && load_permille_ >= cfg_.enter_permille) {
      calm_ = 0;
      if (++over_ >= cfg_.up_ticks) {
        ++level_;
        over_ = 0;
        changed = true;
      }
    } else {
      over_ = 0;
      if (level_ > 0) {
        // charge prévue si la dernière classe délestée revenait avec sa dernière demande connue
        std::int64_t back = 0;
        const ShedStep& s = shed_steps()[static_cast<std::size_t>(level_ - 1)];
        for (const auto& [name, r] : recs_) {
          for (int k = 0; k < s.count; ++k) {
            if (r.cls == s.classes[static_cast<std::size_t>(k)]) back += std::max<std::int64_t>(remembered_demand(r) - r.used, 0);
          }
        }
        const std::int64_t predicted = (used + back) * 1000 / cfg_.capacity_millicores;
        if (predicted < cfg_.exit_permille) {
          if (++calm_ >= cfg_.down_ticks) {
            --level_;
            calm_ = 0;
            changed = true;
          }
        } else {
          calm_ = 0;
        }
      }
    }
    if (changed) {
      history_.push_back(level_);
      ++changes_;
    }
    if (changed || now - last_pub_ >= cfg_.republish_ms * executive::kMs) publish(now, m.env.msg_id);
  }

  void publish(TimeNs now, std::uint64_t cause) {
    idl::ShedDirective d;
    d.level = static_cast<std::uint8_t>(level_);
    for (const idl::LoadClass c : kAllLoadClasses) d.actions.push_back({c, allowed_permille(level_, c)});
    if (level_ == 0) {
      d.reason = "aucun délestage : charge " + std::to_string(load_permille_ / 10) + " % de la capacité";
    } else {
      d.reason = "charge " + std::to_string(load_permille_ / 10) + " % de la capacité ; délesté jusqu'à l'étape " + std::to_string(level_) + " (";
      for (int i = 0; i < level_; ++i) d.reason += std::string(i > 0 ? ", " : "") + shed_steps()[static_cast<std::size_t>(i)].name_fr;
      d.reason += ")";
    }
    d.version = ++version_;
    last_ = d;
    out_.send(d, now, {cause});
    last_pub_ = now;
    ++sent_;
  }

  const platform::Clock& clock_;
  LoadConfig cfg_;
  Out<idl::ShedDirective> out_;
  std::map<std::string, Rec> recs_;
  int level_ = 0;
  std::int64_t over_ = 0, calm_ = 0;
  std::int32_t load_permille_ = 0;
  idl::ShedDirective last_;
  std::uint64_t version_ = 0, sent_ = 0, changes_ = 0, decode_errors_ = 0, tick_no_ = 0;
  TimeNs last_pub_ = -1'000'000'000'000;
  std::vector<int> history_;
  Mailbox<Inbound> inbox_;
  std::vector<platform::Subscription> subs_;
};

// Capacités de P3 pour le registre de SOI-01 (ajoutées seulement si les composants existent : les sorties de P2 restent inchangées).
inline std::vector<idl::Capability> p3_capabilities(bool hearing_ok, bool simulation_ok, int shed_level) {
  std::vector<idl::Capability> out;
  out.push_back({"hear", hearing_ok, "réseau de micros en service",
                 hearing_ok ? "disponible : voix, direction, événements, bruit inhabituel" : "indisponible : micros muets ou en panne"});
  const bool sim = simulation_ok && allowed_permille(shed_level, idl::LoadClass::simulation) > 0;
  out.push_back({"simulate", sim, "service de simulation en service et charge supportable",
                 sim ? "disponible (spéculatif compris)" : (simulation_ok ? "simulation spéculative délestée : surcharge" : "indisponible : service muet")});
  return out;
}

}  // namespace acai::p3
