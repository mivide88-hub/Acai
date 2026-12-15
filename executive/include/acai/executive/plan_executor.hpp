// Exécution d'un plan (EXE-06) : une action à la fois, déléguée à la locomotion par ActionRequest, annulable (ActionCancel),
// avec retour d'état (ActionFeedback), délai d'accusé et délai par étape. Aucun mouvement n'est produit ici : on demande.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "acai/executive/planner.hpp"
#include "acai/executive/types.hpp"

namespace acai::executive {

class PlanExecutor {
 public:
  enum class State : std::uint8_t { idle, running, succeeded, failed };

  PlanExecutor(const ExecConfig& cfg, Out<idl::ActionRequest>& requests, Out<idl::ActionCancel>& cancels)
      : cfg_(cfg), requests_(requests), cancels_(cancels) {}

  void start(Plan plan, TimeNs now, std::vector<std::uint64_t> causes) {
    cancel("replaced", now, causes);
    plan_ = std::move(plan);
    causes_ = std::move(causes);
    step_ = 0;
    failure_code_.clear();
    state_ = State::running;
    begin_step(now);
  }

  // Annule l'action en vol (si elle existe) et revient à idle.
  void cancel(const std::string& reason, TimeNs now, const std::vector<std::uint64_t>& causes) {
    if (in_flight_ != 0) {
      idl::ActionCancel c;
      c.action_id = in_flight_;
      c.reason = reason;
      cancels_.send(c, now, causes, 0, idl::Provenance::inferred);
      ++cancels_sent_;
      in_flight_ = 0;
    }
    if (state_ == State::running) state_ = State::idle;
  }

  // Remet à idle après qu'on a pris acte d'un succès ou d'un échec.
  void acknowledge() {
    if (state_ == State::succeeded || state_ == State::failed) state_ = State::idle;
  }

  void on_feedback(const idl::ActionFeedback& fb, TimeNs now) {
    if (state_ != State::running || fb.action_id != in_flight_ || in_flight_ == 0) return;
    switch (fb.status) {
      case idl::ActionStatus::accepted:
      case idl::ActionStatus::running: acked_ = true; break;
      case idl::ActionStatus::succeeded:
        in_flight_ = 0;
        ++step_;
        begin_step(now);
        break;
      case idl::ActionStatus::failed: fail("action_failed", fb.note, now); break;
      case idl::ActionStatus::rejected: fail("action_rejected", fb.note, now); break;
      case idl::ActionStatus::canceled: fail("canceled_by_locomotion", fb.note, now); break;
    }
  }

  // Délais : pas d'accusé de la locomotion, ou étape trop longue.
  void tick(TimeNs now) {
    if (state_ != State::running || in_flight_ == 0) return;
    if (!acked_ && now - step_started_ > cfg_.ack_timeout_ms * kMs) {
      fail("no_ack", "la locomotion n'a pas accusé réception", now);
      return;
    }
    const std::int64_t limit =
        plan_.steps[step_].action == idl::ActionKind::navigate_to ? cfg_.nav_timeout_ms : cfg_.short_action_timeout_ms;
    if (now - step_started_ > limit * kMs) fail("step_timeout", "étape plus longue que " + std::to_string(limit) + " ms", now);
  }

  State state() const { return state_; }
  std::uint64_t goal_id() const { return plan_.goal_id; }
  const std::string& failure_code() const { return failure_code_; }
  const std::string& failure_detail() const { return failure_detail_; }
  std::size_t step() const { return step_; }
  std::size_t steps() const { return plan_.steps.size(); }
  std::uint64_t requests_sent() const { return requests_sent_; }
  std::uint64_t cancels_sent() const { return cancels_sent_; }
  std::uint64_t in_flight() const { return in_flight_; }
  // Nature de l'action en vol (pour tenir à jour les faits dès qu'un arrimage réussit, sans attendre la mesure suivante).
  std::optional<idl::ActionKind> in_flight_kind() const {
    if (state_ != State::running || in_flight_ == 0 || step_ >= plan_.steps.size()) return std::nullopt;
    return plan_.steps[step_].action;
  }

 private:
  void begin_step(TimeNs now) {
    if (step_ >= plan_.steps.size()) {
      state_ = State::succeeded;
      in_flight_ = 0;
      return;
    }
    const PlanStep& s = plan_.steps[step_];
    idl::ActionRequest r;
    r.action_id = ++next_action_id_;
    r.action = s.action;
    r.target = s.target;
    r.max_speed_mps = s.max_speed_mps;
    r.goal_id = plan_.goal_id;
    in_flight_ = r.action_id;
    acked_ = false;
    step_started_ = now;
    ++requests_sent_;
    const auto validity = static_cast<std::uint32_t>(s.action == idl::ActionKind::navigate_to ? cfg_.nav_timeout_ms : cfg_.short_action_timeout_ms);
    requests_.send(r, now, causes_, validity, idl::Provenance::inferred);
  }

  void fail(const std::string& code, const std::string& detail, TimeNs now) {
    if (in_flight_ != 0 && code != "canceled_by_locomotion" && code != "action_failed" && code != "action_rejected") {
      idl::ActionCancel c;  // on libère la locomotion de l'action restée sans réponse
      c.action_id = in_flight_;
      c.reason = code;
      cancels_.send(c, now, causes_, 0, idl::Provenance::inferred);
      ++cancels_sent_;
    }
    in_flight_ = 0;
    failure_code_ = code;
    failure_detail_ = detail;
    state_ = State::failed;
  }

  ExecConfig cfg_;
  Out<idl::ActionRequest>& requests_;
  Out<idl::ActionCancel>& cancels_;
  Plan plan_;
  std::vector<std::uint64_t> causes_;
  std::size_t step_ = 0;
  State state_ = State::idle;
  std::uint64_t in_flight_ = 0;
  std::uint64_t next_action_id_ = 0;
  bool acked_ = false;
  TimeNs step_started_ = 0;
  std::string failure_code_;
  std::string failure_detail_;
  std::uint64_t requests_sent_ = 0;
  std::uint64_t cancels_sent_ = 0;
};

}  // namespace acai::executive
