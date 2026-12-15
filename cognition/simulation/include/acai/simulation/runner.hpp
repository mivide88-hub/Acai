// Moteur physique 2D minimal et exécuteur préemptible de la simulation (SIM-03, SIM-04).
//
// Physique (« un moteur physique sert les mouvements et les interactions », SIM-04) : disques à pas fixe, intégration d'Euler semi-implicite,
// collisions disque-disque par impulsion (restitution configurable), correction de pénétration. Déterministe : + - * / et sqrt seulement,
// ordre des paires fixé (i < j). Ce n'est PAS un moteur de simulation haute fidélité : il sert à anticiper des contacts, pas à les reproduire.
//
// Exécuteur (SIM-03) : une simulation est une SimJob que QuantumRunner avance par quanta d'au plus `quantum_units` unités de calcul
// (1 unité = 1 µs de référence, PRF-03) ; entre deux quanta il lit un drapeau d'annulation atomique. Le temps d'arrêt est donc borné par
// la durée d'UN pas indivisible de la tâche (quelques dizaines de microsecondes à quelques millisecondes), très en dessous des 50 ms exigés ;
// la consommation (unités) est comptabilisée à chaque quantum, annulée ou non.
#pragma once

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <memory>
#include <utility>
#include <vector>

#include "acai/idl/idl.hpp"

namespace acai::simulation {

struct Body {
  std::uint64_t id = 0;
  double x = 0.0, y = 0.0, vx = 0.0, vy = 0.0;
  double radius = 0.3;
  double mass = 1.0;
  bool fixed = false;  // masse infinie (mur, meuble)
};

struct Contact {
  std::int32_t t_ms = 0;
  std::uint64_t a = 0, b = 0;
  double closing_speed = 0.0;  // m/s, vitesse d'approche au moment du contact
};

class Physics2D {
 public:
  explicit Physics2D(double restitution = 0.4, double damping_per_s = 0.0) : e_(restitution), damping_(damping_per_s) {}
  std::vector<Body>& bodies() { return bodies_; }
  const std::vector<Body>& bodies() const { return bodies_; }
  void add(const Body& b) {
    bodies_.push_back(b);
    touch_.assign(bodies_.size() * bodies_.size(), 0);
  }

  // Avance de dt secondes. Retourne les unités de calcul de ce pas (coût déclaré : valeur initiale à calibrer, PRF-03).
  std::int64_t step(double dt, std::int32_t t_ms, std::vector<Contact>* contacts) {
    const std::size_t n = bodies_.size();
    for (Body& b : bodies_) {
      if (b.fixed) continue;
      b.x += b.vx * dt;
      b.y += b.vy * dt;
      if (damping_ > 0.0) {
        const double f = std::max(0.0, 1.0 - damping_ * dt);
        b.vx *= f;
        b.vy *= f;
      }
    }
    for (std::size_t i = 0; i < n; ++i) {
      for (std::size_t j = i + 1; j < n; ++j) {
        Body& a = bodies_[i];
        Body& b = bodies_[j];
        if (a.fixed && b.fixed) continue;
        const double dx = b.x - a.x, dy = b.y - a.y, rr = a.radius + b.radius, d2 = dx * dx + dy * dy;
        std::uint8_t& touching = touch_[i * n + j];
        if (!(d2 < rr * rr)) {
          touching = 0;
          continue;
        }
        const double d = std::sqrt(d2);
        const double nx = d > 1e-9 ? dx / d : 1.0, ny = d > 1e-9 ? dy / d : 0.0;
        const double vn = (b.vx - a.vx) * nx + (b.vy - a.vy) * ny;
        const double ia = a.fixed ? 0.0 : 1.0 / a.mass, ib = b.fixed ? 0.0 : 1.0 / b.mass;
        const double isum = ia + ib;
        if (!(isum > 0.0)) continue;
        if (vn < 0.0) {
          const double j_imp = -(1.0 + e_) * vn / isum;
          a.vx -= j_imp * ia * nx;
          a.vy -= j_imp * ia * ny;
          b.vx += j_imp * ib * nx;
          b.vy += j_imp * ib * ny;
        }
        const double corr = (rr - d) / isum * 0.8;
        a.x -= corr * ia * nx;
        a.y -= corr * ia * ny;
        b.x += corr * ib * nx;
        b.y += corr * ib * ny;
        if (touching == 0) {
          touching = 1;
          if (contacts != nullptr) contacts->push_back({t_ms, a.id, b.id, vn < 0.0 ? -vn : 0.0});
        }
      }
    }
    return 1 + static_cast<std::int64_t>(n) / 2 + static_cast<std::int64_t>(n * n) / 128;
  }

 private:
  std::vector<Body> bodies_;
  std::vector<std::uint8_t> touch_;
  double e_, damping_;
};

// ---------------------------------------------------------------------------------------------------------------- exécuteur

class SimJob {
 public:
  virtual ~SimJob() = default;
  // Avance d'au plus `max_units` unités (au moins un pas, indivisible : le dépassement est borné par le coût d'un pas). Retourne les unités consommées.
  virtual std::int64_t advance(std::int64_t max_units) = 0;
  virtual bool done() const = 0;
  virtual std::uint64_t steps() const = 0;
};

struct SimTask {
  std::unique_ptr<SimJob> job;
  std::int64_t budget_units = 0;
  std::int64_t used_units = 0;
  std::atomic<bool> cancel{false};  // écrit par n'importe quel fil (ordre de l'ordonnanceur), lu entre deux quanta
};

class QuantumRunner {
 public:
  struct Pass {
    bool finished = false;
    idl::SimOutcome outcome = idl::SimOutcome::completed;
    std::int64_t units = 0;  // unités consommées pendant CE passage
  };
  explicit QuantumRunner(std::int64_t quantum_units = 500) : quantum_(std::max<std::int64_t>(quantum_units, 1)) {}
  std::int64_t quantum_units() const { return quantum_; }

  // Exécute la tâche jusqu'à : fin, annulation, épuisement du budget total, ou `max_units_now` unités dans ce passage (budget du tick).
  Pass run(SimTask& t, std::int64_t max_units_now) const {
    Pass r;
    for (;;) {
      if (t.cancel.load(std::memory_order_acquire)) return finish(r, idl::SimOutcome::preempted);
      if (t.job->done()) return finish(r, idl::SimOutcome::completed);
      const std::int64_t left_budget = t.budget_units - t.used_units;
      if (left_budget <= 0) return finish(r, idl::SimOutcome::budget_exhausted);
      if (r.units >= max_units_now) return r;  // part du tick consommée : on reprendra au tick suivant
      const std::int64_t q = std::min({quantum_, max_units_now - r.units, left_budget});
      const std::int64_t used = std::max<std::int64_t>(t.job->advance(q), 1);
      t.used_units += used;
      r.units += used;
    }
  }

 private:
  static Pass finish(Pass r, idl::SimOutcome o) {
    r.finished = true;
    r.outcome = o;
    return r;
  }
  std::int64_t quantum_;
};

}  // namespace acai::simulation
