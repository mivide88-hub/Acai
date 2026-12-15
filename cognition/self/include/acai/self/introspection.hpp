// Introspection (SOI-04) : ce qui est en cours de traitement, pourquoi (références de décisions), ce qui est suspendu.
//
// Le moteur ne lit RIEN en privé : il se nourrit de messages publiés (buts, foyer d'attention, simulations, délestage, rapports de ressources),
// donc sa réponse est une fonction pure de ce que le journal contient (PLT-10) : rejouable, vérifiable, et jamais plus riche que la réalité
// publiée. Chaque élément cite sa référence de décision (GoalState.decision_id) quand il y en a une ; 0 signifie « aucune décision n'y renvoie »,
// et non « décision inconnue ».
//
//   en cours   : but actif, foyer d'attention, simulations en cours, modules qui consomment du calcul (>= 10 millicœurs, rapport frais) ;
//   suspendu   : buts suspendus ou à revalider, classes de charge délestées (PRF-04), simulations interrompues récemment.
//
// Honnêteté fonctionnelle (PRN-10) : les textes décrivent des traitements, jamais un vécu ; vérifié en test par has_experiential_claim.
// Textes = gabarits français, sans modèle de langage, bornés ; les listes sont triées de façon déterministe.
#pragma once

#include <algorithm>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "acai/executive/topics.hpp"
#include "acai/executive/types.hpp"
#include "acai/p3/load_governor.hpp"
#include "acai/p3/topics.hpp"

namespace acai::self {

using platform::TimeNs;

struct IntrospectionConfig {
  std::size_t max_items = 16;                 // par liste
  std::size_t max_goals = 256;                // buts mémorisés (les terminés sont évincés d'abord)
  std::size_t max_interrupted = 8;            // simulations interrompues gardées en mémoire
  std::int64_t stale_ms = 10'000;             // un rapport de ressources plus vieux est ignoré
  std::int32_t min_busy_millicores = 10;      // en dessous : le module est « au repos »
  std::size_t max_text = 1200;                // octets du texte de synthèse
  std::size_t max_why = 160;
};

namespace introspect_detail {
inline const char* goal_class_fr(idl::GoalClass c) {
  switch (c) {
    case idl::GoalClass::safety: return "sécurité";
    case idl::GoalClass::critical_constraint: return "contrainte critique";
    case idl::GoalClass::human_request: return "demande humaine";
    case idl::GoalClass::social: return "social";
    case idl::GoalClass::exploration: return "exploration";
    case idl::GoalClass::maintenance: return "maintenance";
    default: return "sans classe";
  }
}
inline const char* load_class_fr(idl::LoadClass c) {
  switch (c) {
    case idl::LoadClass::consolidation: return "consolidation de la mémoire";
    case idl::LoadClass::simulation: return "simulation spéculative";
    case idl::LoadClass::deep_recall: return "rappel profond";
    case idl::LoadClass::language: return "langage";
    case idl::LoadClass::perception_extra: return "perception d'appoint";
    case idl::LoadClass::cognition_core: return "cognition";
    case idl::LoadClass::essential: return "fonctions essentielles";
  }
  return "inconnue";
}
// Accord de « suspendu » / « réduit » avec le nom de la classe : « rappel profond suspendu » mais « simulation spéculative suspendue ».
inline std::string load_state_fr(idl::LoadClass c, int allowed_permille) {
  const bool masc = c == idl::LoadClass::deep_recall || c == idl::LoadClass::language;
  const bool plural = c == idl::LoadClass::essential;  // « fonctions essentielles »
  const std::string agree = std::string(masc ? "" : "e") + (plural ? "s" : "");
  if (allowed_permille == 0) return " suspendu" + agree;
  return " réduit" + agree + " à " + std::to_string(allowed_permille / 10) + " %";
}
inline const char* sim_kind_fr(idl::SimKind k) {
  switch (k) {
    case idl::SimKind::perceptive: return "perceptive";
    case idl::SimKind::event: return "événementielle";
    case idl::SimKind::predictive: return "prédictive";
    case idl::SimKind::behavioral: return "comportementale";
    case idl::SimKind::social: return "sociale";
  }
  return "inconnue";
}
inline const char* sim_outcome_fr(idl::SimOutcome o) {
  switch (o) {
    case idl::SimOutcome::completed: return "terminée";
    case idl::SimOutcome::preempted: return "préemptée sur ordre";
    case idl::SimOutcome::budget_exhausted: return "arrêtée, budget épuisé";
    case idl::SimOutcome::shed: return "délestée";
    case idl::SimOutcome::rejected: return "refusée";
    case idl::SimOutcome::failed: return "en échec";
  }
  return "inconnue";
}
inline std::string clip(const std::string& s, std::size_t n) {
  std::string out = s;
  if (out.size() > n) {  // coupe à une frontière de caractère UTF-8 : si le premier octet écarté est une suite, on recule jusqu'au début du caractère
    std::size_t cut = n;
    while (cut > 0 && (static_cast<unsigned char>(out[cut]) & 0xC0) == 0x80) --cut;
    out.resize(cut);
  }
  for (char& ch : out) {
    const auto u = static_cast<unsigned char>(ch);
    if (u < 0x20 || u == 0x7F) ch = ' ';  // pas de caractère de contrôle : le texte vient d'ailleurs
  }
  return out;
}
}  // namespace introspect_detail

class IntrospectionEngine {
 public:
  explicit IntrospectionEngine(IntrospectionConfig cfg = IntrospectionConfig{}) : cfg_(cfg) {}

  void on_goal(const idl::GoalState& g, TimeNs) {
    goals_[g.goal_id] = g;
    if (goals_.size() > cfg_.max_goals) {  // on évince d'abord les buts terminés, puis les plus anciens
      auto victim = goals_.end();
      for (auto it = goals_.begin(); it != goals_.end(); ++it) {
        const bool done = it->second.status == idl::GoalStatus::achieved || it->second.status == idl::GoalStatus::abandoned;
        if (done && (victim == goals_.end() || it->second.created_ns < victim->second.created_ns)) victim = it;
      }
      if (victim == goals_.end()) victim = goals_.begin();
      goals_.erase(victim);
    }
  }
  void on_focus(const idl::AttentionFocus& f, TimeNs now) {
    if (f.version != focus_.version || focus_since_ == 0) focus_since_ = now;
    focus_ = f;
  }
  void on_sim_request(const idl::SimulationRequest& r) {
    reasons_[r.request_id] = introspect_detail::clip(r.reason, cfg_.max_why);
    if (reasons_.size() > 64) reasons_.erase(reasons_.begin());
  }
  void on_sim_status(const idl::SimulationStatus& s, TimeNs now) {
    if (s.running) {
      auto& r = sims_[s.request_id];
      if (r.since == 0) r.since = now;
      r.st = s;
      return;
    }
    const auto it = sims_.find(s.request_id);
    const TimeNs since = it != sims_.end() ? it->second.since : now;
    if (it != sims_.end()) sims_.erase(it);
    if (s.outcome != idl::SimOutcome::completed) {  // une simulation terminée normalement n'est ni en cours ni suspendue
      interrupted_.push_back({s, since, now});
      if (interrupted_.size() > cfg_.max_interrupted) interrupted_.pop_front();
    }
  }
  void on_shed(const idl::ShedDirective& d, TimeNs now) {
    if (d.version != shed_.version || shed_since_ == 0) shed_since_ = now;
    shed_ = d;
  }
  void on_resources(const idl::ResourceReport& r, TimeNs now) {
    Res& x = res_[r.component];
    x.r = r;
    x.t = now;
  }

  idl::IntrospectionReply reply(const idl::IntrospectionRequest& q, TimeNs now) const {
    using namespace introspect_detail;
    idl::IntrospectionReply out;
    // ---- en cours
    std::vector<const idl::GoalState*> active;
    std::vector<const idl::GoalState*> parked;
    for (const auto& [id, g] : goals_) {
      if (g.status == idl::GoalStatus::active) active.push_back(&g);
      else if (g.status == idl::GoalStatus::suspended || g.status == idl::GoalStatus::pending_revalidation) parked.push_back(&g);
    }
    const auto by_class = [](const idl::GoalState* a, const idl::GoalState* b) {
      return a->goal_class != b->goal_class ? static_cast<int>(a->goal_class) < static_cast<int>(b->goal_class) : a->goal_id < b->goal_id;
    };
    std::sort(active.begin(), active.end(), by_class);
    std::sort(parked.begin(), parked.end(), by_class);
    for (const idl::GoalState* g : active) {
      out.processing.push_back({"but actif « " + clip(g->kind, 32) + " » (classe " + goal_class_fr(g->goal_class) + ")",
                                g->reason.empty() ? "proposé par " + clip(g->proposer, 64) : clip(g->reason, cfg_.max_why), g->decision_id,
                                g->committed_since_ns.value_or(g->created_ns)});
    }
    if (!focus_.focus.empty()) {
      const idl::FocusEntry* top = &focus_.focus.front();
      for (const idl::FocusEntry& e : focus_.focus) {
        if (e.saliency_permille > top->saliency_permille) top = &e;
      }
      out.processing.push_back({"attention : " + std::to_string(focus_.focus.size()) + " entité(s) dans le foyer, la plus saillante est la piste " +
                                    std::to_string(top->track_id),
                                "saillance " + std::to_string(top->saliency_permille) + " ‰ : " + clip(top->reason, cfg_.max_why), 0, focus_since_});
    }
    for (const auto& [rid, s] : sims_) {
      const auto rs = reasons_.find(rid);
      out.processing.push_back({std::string("simulation ") + sim_kind_fr(s.st.kind) + " n°" + std::to_string(rid) + (s.st.speculative ? " (spéculative)" : "") +
                                    " : " + std::to_string(s.st.steps) + " pas, " + std::to_string(s.st.units_used) + "/" + std::to_string(s.st.units_budget) + " unités",
                                rs != reasons_.end() && !rs->second.empty() ? rs->second : "motif non déclaré", 0, s.since});
    }
    std::vector<const Res*> busy;
    std::vector<std::string> idle;
    for (const auto& [name, x] : res_) {
      if (now - x.t > cfg_.stale_ms * 1'000'000) continue;
      if (x.r.used_millicores >= cfg_.min_busy_millicores) busy.push_back(&x);
      else idle.push_back(name);
    }
    std::stable_sort(busy.begin(), busy.end(), [](const Res* a, const Res* b) { return a->r.used_millicores > b->r.used_millicores; });
    for (const Res* x : busy) {
      out.processing.push_back({"module « " + clip(x->r.component, 32) + " » : " + std::to_string(x->r.used_millicores) + " millicœurs sur " +
                                    std::to_string(x->r.budget_millicores),
                                std::string("classe ") + load_class_fr(x->r.cls), 0, x->t});
    }
    // ---- suspendu
    for (const idl::GoalState* g : parked) {
      out.suspended.push_back({"but suspendu « " + clip(g->kind, 32) + " » (classe " + goal_class_fr(g->goal_class) + ")",
                               g->reason.empty() ? std::string("préempté ou à revalider") : clip(g->reason, cfg_.max_why), g->decision_id,
                               g->committed_since_ns.value_or(g->created_ns)});
    }
    for (const idl::ShedAction& a : shed_.actions) {
      if (a.allowed_permille >= 1000) continue;
      out.suspended.push_back({std::string(load_class_fr(a.cls)) + load_state_fr(a.cls, a.allowed_permille),
                               "délestage de niveau " + std::to_string(shed_.level) + " : " + clip(shed_.reason, cfg_.max_why), 0, shed_since_});
    }
    for (const Intr& i : interrupted_) {
      const auto rs = reasons_.find(i.st.request_id);
      out.suspended.push_back({std::string("simulation ") + sim_kind_fr(i.st.kind) + " n°" + std::to_string(i.st.request_id) + " " + sim_outcome_fr(i.st.outcome),
                               rs != reasons_.end() && !rs->second.empty() ? rs->second : "motif non déclaré", 0, i.when});
    }
    if (out.processing.size() > cfg_.max_items) out.processing.resize(cfg_.max_items);
    if (out.suspended.size() > cfg_.max_items) out.suspended.resize(cfg_.max_items);
    out.text = compose(out, q.include_idle ? idle : std::vector<std::string>{}, q.include_idle);
    return out;
  }

 private:
  struct Sim {
    idl::SimulationStatus st;
    TimeNs since = 0;
  };
  struct Intr {
    idl::SimulationStatus st;
    TimeNs since = 0, when = 0;
  };
  struct Res {
    idl::ResourceReport r;
    TimeNs t = 0;
  };

  std::string compose(const idl::IntrospectionReply& r, const std::vector<std::string>& idle, bool with_idle) const {
    std::string t;
    const auto list = [&](const std::vector<idl::IntrospectionItem>& v) {
      std::string s;
      for (std::size_t i = 0; i < v.size(); ++i) {
        if (i != 0) s += " ; ";
        s += v[i].what;
        if (v[i].decision_id != 0) s += " (décision n°" + std::to_string(v[i].decision_id) + ")";
      }
      return s;
    };
    t += r.processing.empty() ? "Rien n'est en cours de traitement." : "En cours : " + list(r.processing) + ".";
    t += r.suspended.empty() ? " Rien n'est suspendu." : " Suspendu : " + list(r.suspended) + ".";
    if (with_idle) {
      t += " Au repos :";
      if (idle.empty()) t += " aucun module.";
      for (std::size_t i = 0; i < idle.size(); ++i) t += (i == 0 ? " " : ", ") + introspect_detail::clip(idle[i], 32) + (i + 1 == idle.size() ? "." : "");
    }
    return introspect_detail::clip(t, cfg_.max_text);
  }

  IntrospectionConfig cfg_;
  std::map<std::uint64_t, idl::GoalState> goals_;
  idl::AttentionFocus focus_;
  TimeNs focus_since_ = 0, shed_since_ = 0;
  std::map<std::uint64_t, Sim> sims_;
  std::map<std::uint64_t, std::string> reasons_;
  std::deque<Intr> interrupted_;
  idl::ShedDirective shed_;
  std::map<std::string, Res> res_;
};

// Composant de bus : alimente le moteur depuis les topics publiés et sert « /self/introspect » (requête-réponse, sans diffusion de la requête).
class IntrospectionService {
 public:
  IntrospectionService(platform::Bus& bus, const platform::Clock& clock, IntrospectionConfig cfg = IntrospectionConfig{})
      : clock_(clock),
        engine_(cfg),
        out_(bus, clock, p3::topics::kSrcIntrospection, p3::topics::kIntrospectReplies),
        inbox_([this](executive::Inbound& m) { handle(m); }) {
    const auto post = [this](std::string_view t, const platform::MessagePtr& m) { inbox_.post(executive::Inbound{std::string(t), m}); };
    for (const char* t : {executive::topics::kGoalState, executive::topics::kAttentionFocus, p3::topics::kSimRequests, p3::topics::kSimStatus,
                          p3::topics::kShedDirective, p3::topics::kResourceReports}) {
      subs_.push_back(bus.subscribe(t, post));
    }
    const std::weak_ptr<int> alive = alive_;
    bus.serve(p3::topics::kIntrospectService, [this, alive](const platform::MessagePtr& req) -> platform::MessagePtr {
      return alive.lock() ? serve(req) : nullptr;
    });
  }
  IntrospectionService(const IntrospectionService&) = delete;
  IntrospectionService& operator=(const IntrospectionService&) = delete;
  std::uint64_t answered() const { return answered_.load(); }
  std::uint64_t unreadable() const { return unreadable_.load(); }

 private:
  void handle(executive::Inbound& in) {
    const platform::Message& m = *in.msg;
    const TimeNs now = clock_.now_ns();
    std::lock_guard<std::mutex> lock(mu_);
    if (in.topic == executive::topics::kGoalState) {
      if (const auto g = executive::decode<idl::GoalState>(m)) engine_.on_goal(*g, now);
    } else if (in.topic == executive::topics::kAttentionFocus) {
      if (const auto f = executive::decode<idl::AttentionFocus>(m)) engine_.on_focus(*f, now);
    } else if (in.topic == p3::topics::kSimRequests) {
      if (const auto r = executive::decode<idl::SimulationRequest>(m)) engine_.on_sim_request(*r);
    } else if (in.topic == p3::topics::kSimStatus) {
      if (const auto s = executive::decode<idl::SimulationStatus>(m)) engine_.on_sim_status(*s, now);
    } else if (in.topic == p3::topics::kShedDirective) {
      if (const auto d = executive::decode<idl::ShedDirective>(m)) engine_.on_shed(*d, now);
    } else if (in.topic == p3::topics::kResourceReports) {
      if (const auto r = executive::decode<idl::ResourceReport>(m)) engine_.on_resources(*r, now);
    }
  }
  platform::MessagePtr serve(const platform::MessagePtr& req) {
    const TimeNs now = clock_.now_ns();
    idl::IntrospectionRequest q;
    bool ok = false;
    if (req) {
      if (const auto d = executive::decode<idl::IntrospectionRequest>(*req)) {
        q = *d;
        ok = true;
      }
    }
    std::lock_guard<std::mutex> lock(mu_);
    idl::IntrospectionReply r;
    if (ok) {
      r = engine_.reply(q, now);
    } else {
      unreadable_.fetch_add(1);
      r.text = "Requête d'introspection illisible : aucune réponse sur l'état interne.";
    }
    answered_.fetch_add(1);
    std::vector<std::uint64_t> causes;
    if (req) causes.push_back(req->env.msg_id);
    return out_.send(r, now, std::move(causes), 0, idl::Provenance::inferred);
  }

  const platform::Clock& clock_;
  IntrospectionEngine engine_;
  executive::Out<idl::IntrospectionReply> out_;
  std::mutex mu_;
  std::atomic<std::uint64_t> answered_{0}, unreadable_{0};
  std::shared_ptr<int> alive_ = std::make_shared<int>(0);
  executive::Mailbox<executive::Inbound> inbox_;
  std::vector<platform::Subscription> subs_;
};

}  // namespace acai::self
