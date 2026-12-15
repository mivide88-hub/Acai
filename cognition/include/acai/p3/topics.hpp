// Topics et sources de P3 (affect, simulation, prédiction, perception sonore, délestage, soi étendu).
// Même convention que P2 : topic = /domaine/nom ; source = module/sortie (une source par éditeur : le msg_id est unique par source).
// Les entrées déjà définies par P2 (Tick, batterie, sécurité, buts, observations...) se lisent dans acai/executive/topics.hpp.
//
// Règle d'imagination (SIM-01/02, ADR-0012) : tout ce qui est imaginé est publié sous /imagination/ par une source « imagination/... ».
// Le préfixe « imagination/ » (et « intuition/ ») ne peut jamais désigner une observation ; la barrière de provenance le vérifie
// (platform/provenance.hpp). Il est volontairement distinct de « sim/ », qui est dans P0-P2 le monde SIMULÉ de test (capteurs, sécurité simulés) :
// ces sources-là publient des observations de substitution, pas des imaginations.
#pragma once

namespace acai::p3::topics {

// --- Affect (D) -----------------------------------------------------------------------------------------------------------
inline constexpr const char* kAppraisal = "/affect/appraisal";             // AppraisalNote (étage 1)
inline constexpr const char* kAffectState = "/affect/state";               // AffectState (étage 3 ; un seul éditeur)
inline constexpr const char* kNeedSamples = "/needs/samples";              // NeedSample (usure, connectivité, maintenance)
inline constexpr const char* kNeedsState = "/affect/needs";                // NeedsState (étage 2)
inline constexpr const char* kAffectModulation = "/affect/modulation";     // AffectModulation (étage 5 : paramètres, jamais un ordre)
inline constexpr const char* kExpression = "/affect/expression";           // ExpressionIntent (étage 6)
inline constexpr const char* kAffectExplainService = "/affect/explain";    // service : AffectExplainRequest -> AffectExplainReply
inline constexpr const char* kAffectExplainReplies = "/affect/explanations";

// --- Simulation, prédiction, intuition (C, D) ------------------------------------------------------------------------------
inline constexpr const char* kSimRequests = "/imagination/requests";               // SimulationRequest (jamais une commande motrice)
inline constexpr const char* kSimCancel = "/imagination/cancel";                   // SimulationCancel (ordre de l'ordonnanceur, SIM-03)
inline constexpr const char* kSimStatus = "/imagination/status";                   // SimulationStatus
inline constexpr const char* kSimScenarios = "/imagination/scenarios";             // ImaginedScenario : provenance imaginée, jamais une observation
inline constexpr const char* kPredictions = "/world/predictions";          // PredictionSet (MON-10)
inline constexpr const char* kPredictionErrors = "/world/prediction_errors";  // PredictionError (SIM-05)
inline constexpr const char* kPredictorCalibration = "/world/predictor_calibration";  // PredictorCalibration
inline constexpr const char* kIntuition = "/intuition/hypotheses";         // IntuitionHypothesis (SIM-06)

// --- Perception sonore (B) -----------------------------------------------------------------------------------------------
inline constexpr const char* kMicFrames = "/audio/mic_frames";             // MicArrayFrame (flux)
inline constexpr const char* kSoundEvents = "/audio/events";               // SoundEvent
inline constexpr const char* kAudioScene = "/audio/scene";                 // AudioScene

// --- Estimation d'état (A) -----------------------------------------------------------------------------------------------
inline constexpr const char* kRobotPose = "/state/pose";                   // RobotPose : « où suis-je ? » (entrée de l'attention et de l'affect)

// --- Ressources et délestage (PRF-03, PRF-04) ------------------------------------------------------------------------------
inline constexpr const char* kResourceReports = "/sched/resources";        // ResourceReport (un par module et par tick)
inline constexpr const char* kShedDirective = "/sched/shed";               // ShedDirective

// --- Soi étendu (SOI-03, SOI-04) -----------------------------------------------------------------------------------------
inline constexpr const char* kAskService = "/self/ask";                    // service : KnowledgeQuery -> KnowledgeAnswer
inline constexpr const char* kAskAnswers = "/self/answers";
inline constexpr const char* kIntrospectService = "/self/introspect";      // service : IntrospectionRequest -> IntrospectionReply
inline constexpr const char* kIntrospectReplies = "/self/introspection";

// --- Sources -------------------------------------------------------------------------------------------------------------
inline constexpr const char* kSrcAppraisal = "affect/appraisal";
inline constexpr const char* kSrcAffectState = "affect/state";
inline constexpr const char* kSrcNeeds = "affect/needs";
inline constexpr const char* kSrcModulation = "affect/modulation";
inline constexpr const char* kSrcExpression = "affect/expression";
inline constexpr const char* kSrcAffectExplain = "affect/explain";
inline constexpr const char* kSrcCuriosity = "affect/curiosity";           // propose des buts (GoalProposal), ne commande jamais
inline constexpr const char* kSrcMotivation = "affect/motivation";         // idem
inline constexpr const char* kSrcSimStatus = "imagination/status";
inline constexpr const char* kSrcSimScenarios = "imagination/scenarios";
inline constexpr const char* kSrcPredictions = "world/predictions";
inline constexpr const char* kSrcPredictionErrors = "world/prediction_errors";
inline constexpr const char* kSrcCalibration = "world/predictor_calibration";
inline constexpr const char* kSrcIntuition = "intuition/hypotheses";
inline constexpr const char* kSrcIntuitionGoals = "intuition/proposals";    // propose des buts, ne commande jamais
inline constexpr const char* kSrcSoundEvents = "audio/events";
inline constexpr const char* kSrcAudioScene = "audio/scene";
inline constexpr const char* kSrcShed = "sched/shed";
inline constexpr const char* kSrcKnowledge = "self/knowledge";
inline constexpr const char* kSrcIntrospection = "self/introspection";
inline constexpr const char* kSrcPoseFeed = "hal/pose";                    // ENTRÉE : le double de l'estimation d'état (produite par P1 en production)

}  // namespace acai::p3::topics
