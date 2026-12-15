// Topics et noms de sources de P2. Un seul endroit à changer si P1 adopte d'autres noms (voir docs/modules/F-executif.md, §Adaptation).
// Convention : topic = /domaine/nom ; source = module/sortie. EXE-09 : seules les sources « executive/... » émettent des commandes.
#pragma once

namespace acai::executive::topics {

// --- Entrées (jamais produites par l'exécutif, de l'attention ni du modèle de soi) ---
inline constexpr const char* kTick = "/sched/tick";                    // Tick (ordonnanceur, PLT-08)
inline constexpr const char* kBattery = "/hal/battery";                // BatteryState (HAL)
inline constexpr const char* kSafetyStatus = "/safety/status";         // SafetyStatus (pont A3)
inline constexpr const char* kHumanOrders = "/human/orders";           // HumanOrder (bouton, voix, télécommande)
inline constexpr const char* kGoalProposals = "/goals/proposals";      // GoalProposal (tout module : il propose, il ne commande pas)
inline constexpr const char* kActionFeedback = "/locomotion/feedback"; // ActionFeedback (A2)
inline constexpr const char* kCommandAcks = "/locomotion/acks";        // CommandAck (A2)
inline constexpr const char* kHealth = "/health";                      // ModuleHealth (tous les modules, PLT-09)
inline constexpr const char* kObservations = "/perception/observations";  // Observation (P0)
inline constexpr const char* kWorldEvents = "/world/events";           // ChangeEvent (P0)

// --- Sorties de l'exécutif ---
inline constexpr const char* kGoalState = "/executive/goals";          // GoalState
inline constexpr const char* kDecisions = "/executive/decisions";      // Decision (registre, EXE-04)
inline constexpr const char* kModes = "/executive/modes";              // ModeTransition
inline constexpr const char* kHeartbeat = "/executive/heartbeat";      // CognitionHeartbeat (vers HB_COG)
inline constexpr const char* kExplainService = "/executive/explain";   // service : ExplainRequest -> ExplainReply
inline constexpr const char* kExplainReplies = "/executive/explanations";
inline constexpr const char* kActionRequests = "/locomotion/actions";  // ActionRequest
inline constexpr const char* kActionCancel = "/locomotion/cancel";     // ActionCancel
inline constexpr const char* kLocoCommands = "/locomotion/commands";   // LocomotionCommand
inline constexpr const char* kSafetyRequests = "/safety/requests";     // SafetyRequest

// --- Attention et modèle de soi ---
inline constexpr const char* kAttentionFocus = "/attention/focus";
inline constexpr const char* kAttentionRequests = "/attention/requests";
inline constexpr const char* kImportance = "/attention/importance";
inline constexpr const char* kSelfState = "/self/state";
inline constexpr const char* kCapabilities = "/self/capabilities";

// --- Sources (une par éditeur : le msg_id est unique par source) ---
inline constexpr const char* kSrcPrefixExecutive = "executive/";       // EXE-09 : préfixe d'autorité
inline constexpr const char* kSrcGoals = "executive/goals";
inline constexpr const char* kSrcDecisions = "executive/decisions";
inline constexpr const char* kSrcModes = "executive/modes";
inline constexpr const char* kSrcHeartbeat = "executive/heartbeat";
inline constexpr const char* kSrcHealth = "executive/health";
inline constexpr const char* kSrcExplain = "executive/explain";
inline constexpr const char* kSrcActions = "executive/actions";
inline constexpr const char* kSrcCancel = "executive/cancel";
inline constexpr const char* kSrcLoco = "executive/loco";
inline constexpr const char* kSrcSafetyReq = "executive/safety_req";

}  // namespace acai::executive::topics
