#!/usr/bin/env python3
"""Tests du fragment IDL de P3 (tools/idl_apply_fragment.py) et invariants IDL de P3 (AFF, SIM, PRF, ATT-04, SC-12)."""
import json
import shutil
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import idl_apply_fragment as app  # noqa: E402
import idl_gen  # noqa: E402

P2 = ROOT / "interfaces" / "fragments" / "p2.idl.json"
P3 = ROOT / "interfaces" / "fragments" / "p3.idl.json"
BASE = ROOT / "tests" / "golden" / "idl_p0_base.json"  # IDL de P0 avant tout fragment
REAL = ROOT / "interfaces" / "acai.idl.json"


def definitions(doc):
    out = {}
    for key in ("enums", "structs", "messages"):
        for d in doc.get(key, []):
            out[d["name"]] = (key, d)
    return out


class FragmentTests(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        self.idl = self.tmp / "acai.idl.json"
        shutil.copy(BASE, self.idl)

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def run_tool(self, fragment, *extra):
        return app.main([str(fragment), "--idl", str(self.idl), *extra])

    def test_p3_builds_on_p2_and_is_refused_without_it_without_writing_anything(self):
        before = self.idl.read_text(encoding="utf-8")
        self.assertEqual(self.run_tool(P3), 1)  # SimulationRequest.target est une PlanarPose, définie par P2
        self.assertEqual(self.idl.read_text(encoding="utf-8"), before)

    def test_p2_then_p3_rebuilds_the_frozen_idl_text_exactly(self):
        # l'IDL gelé du dépôt est EXACTEMENT « base de P0 + fragment P2 + fragment P3 » : rien n'a été retouché à la main
        self.assertEqual(self.run_tool(P2), 0)
        self.assertEqual(self.run_tool(P3), 0)
        self.assertEqual(self.idl.read_text(encoding="utf-8"), REAL.read_text(encoding="utf-8"))
        _, table = idl_gen.load(self.idl)
        frag = json.loads(P3.read_text(encoding="utf-8"))
        n3 = sum(len(frag.get(k, [])) for k in ("enums", "structs", "messages"))
        self.assertEqual(len(table), 12 + 43 + n3)

    def test_p3_is_idempotent_and_check_passes(self):
        self.assertEqual(self.run_tool(P2), 0)
        self.assertEqual(self.run_tool(P3), 0)
        once = self.idl.read_text(encoding="utf-8")
        self.assertEqual(self.run_tool(P3), 0)
        self.assertEqual(self.idl.read_text(encoding="utf-8"), once)
        self.assertEqual(self.run_tool(P3, "--check"), 0)

    def test_p3_only_adds_and_never_modifies_an_existing_definition(self):
        self.assertEqual(self.run_tool(P2), 0)
        with_p2 = definitions(json.loads(self.idl.read_text(encoding="utf-8")))
        self.assertEqual(self.run_tool(P3), 0)
        with_p3 = definitions(json.loads(self.idl.read_text(encoding="utf-8")))
        for name, (kind, d) in with_p2.items():
            self.assertEqual(with_p3[name], (kind, d), name)
        frag = definitions(json.loads(P3.read_text(encoding="utf-8")))
        self.assertEqual(set(with_p3) - set(with_p2), set(frag))
        self.assertFalse(set(frag) & set(with_p2))  # aucune collision de nom avec P0 ni P2

    def test_check_fails_when_p3_is_not_applied(self):
        self.assertEqual(self.run_tool(P2), 0)
        self.assertEqual(self.run_tool(P3, "--check"), 1)

    def test_a_colliding_definition_is_refused_and_nothing_is_written(self):
        self.assertEqual(self.run_tool(P2), 0)
        self.assertEqual(self.run_tool(P3), 0)
        frag = json.loads(P3.read_text(encoding="utf-8"))
        for m in frag["messages"]:
            if m["name"] == "AffectModulation":
                m["fields"].append(["extra", "i32"])
        bad = self.tmp / "bad.json"
        bad.write_text(json.dumps(frag), encoding="utf-8")
        snapshot = self.idl.read_text(encoding="utf-8")
        self.assertEqual(self.run_tool(bad), 1)
        self.assertEqual(self.idl.read_text(encoding="utf-8"), snapshot)


class InvariantTests(unittest.TestCase):
    """Invariants sur l'IDL réel du dépôt (celui que le générateur gèle)."""

    @classmethod
    def setUpClass(cls):
        cls.doc = json.loads(REAL.read_text(encoding="utf-8"))
        cls.defs = definitions(cls.doc)
        cls.frag = json.loads(P3.read_text(encoding="utf-8"))
        cls.p3_names = {d["name"] for k in ("enums", "structs", "messages") for d in cls.frag[k]}

    def fields_of(self, name):
        kind, d = self.defs[name]
        return [f[0] for f in d["fields"]]

    def qos_of(self, name):
        return self.defs[name][1]["qos"]

    def values_of(self, enum):
        # une énumération : [[nom, code], ...] ; les codes se suivent à partir de 0 (le format sur le fil les fige)
        values = self.defs[enum][1]["values"]
        self.assertEqual([code for _, code in values], list(range(len(values))), enum)
        return [name for name, _ in values]

    def test_the_fragment_is_fully_present_and_every_definition_is_documented(self):
        self.assertEqual(app.main([str(P3), "--check"]), 0)
        for name in self.p3_names:
            self.assertTrue(self.defs[name][1].get("doc"), "définition sans doc : " + name)

    def test_importance_is_computed_by_evaluators_never_carried_by_a_producer(self):
        # ATT-04 : « annotation calculée par l'évaluation (ATT, AFF) ; les producteurs ne la fixent pas ».
        # Deux évaluateurs : l'attention (ImportanceNote, P2) et l'affect (AppraisalNote, P3). Aucun producteur d'événement n'en porte.
        holders = {n for n, (k, d) in self.defs.items() if k != "enums" and any("importance" in f[0] for f in d["fields"])}
        self.assertEqual(holders, {"ImportanceNote", "AppraisalNote"})
        for producer in ("Observation", "ChangeEvent", "SoundEvent", "PredictionSet", "PredictionError", "IntuitionHypothesis", "NeedSample",
                         "ImaginedScenario", "MicArrayFrame", "AudioScene"):
            self.assertNotIn("importance", " ".join(self.fields_of(producer)), producer)

    def test_imagined_things_are_labelled_and_cannot_be_mistaken_for_tracks(self):
        # SC-12 : ce que la simulation invente porte sa provenance et n'a aucun identifiant de piste réelle
        self.assertTrue({"provenance", "label", "hypotheses"} <= set(self.fields_of("ImaginedScenario")))
        entity = self.fields_of("ImaginedEntity")
        self.assertIn("virtual_id", entity)
        self.assertNotIn("track_id", entity)  # seulement « from_track_id » : l'entité réelle dont elle est dérivée
        self.assertTrue({"origin", "confidence_permille"} <= set(self.fields_of("SimHypothesis")))
        self.assertEqual(self.values_of("HypothesisOrigin"), ["assumed", "invented", "prior"])

    def test_the_modulation_has_the_twelve_bounded_knobs_and_a_version(self):
        # AFF-05 : influence sur les autres systèmes ; AFF-06 : chaque bouton est borné par fuzzing (bornes littérales dans g3_scenarios.hpp)
        expected = {"novelty_mult", "goal_mult", "uncertainty_mult", "risk_mult", "social_mult", "perception_boost", "risk_tolerance_permille",
                    "exploration_permille", "memory_encoding_permille", "simulation_budget_permille", "speed_scale_permille",
                    "safety_margin_permille", "version"}
        self.assertEqual(set(self.fields_of("AffectModulation")), expected)
        self.assertEqual(self.qos_of("AffectModulation"), "state")

    def test_every_module_can_declare_budget_and_real_usage(self):
        # PRF-03 : budget déclaré et usage réel publiés ; PRF-04 : classes de charge et part autorisée
        self.assertTrue({"component", "cls", "used_millicores", "budget_millicores"} <= set(self.fields_of("ResourceReport")))
        self.assertTrue({"level", "actions", "reason", "version"} <= set(self.fields_of("ShedDirective")))
        self.assertEqual(self.fields_of("ShedAction"), ["cls", "allowed_permille"])
        classes = self.values_of("LoadClass")
        self.assertEqual(classes[0], "consolidation")  # l'ordre de PRF-04 : la première classe est la première délestée
        self.assertEqual(classes[-1], "essential")      # et celle qu'on ne délaisse jamais est la dernière

    def test_requests_to_services_are_commands_and_answers_are_events(self):
        for name in ("SimulationRequest", "SimulationCancel", "KnowledgeQuery", "IntrospectionRequest", "AffectExplainRequest"):
            self.assertEqual(self.qos_of(name), "command", name)
        for name in ("KnowledgeAnswer", "IntrospectionReply", "AffectExplainReply", "ImaginedScenario"):
            self.assertEqual(self.qos_of(name), "event", name)

    def test_p3_never_defines_an_actuator_command(self):
        # PRN-2 : la cognition propose, la sécurité dispose. Aucun message de P3 n'a la forme d'un ordre aux actionneurs.
        for name in self.p3_names:
            kind, d = self.defs[name]
            if kind == "enums":
                continue
            for f in d["fields"]:
                for word in ("torque", "joint", "motor", "actuator", "cmd_vel", "velocity_command"):
                    self.assertNotIn(word, f[0], name + "." + f[0])

    def test_the_knowledge_answer_distinguishes_knowing_from_not_knowing(self):
        # SOI-03 : « je sais / je ne sais pas / je suis incertain », avec la couverture de l'observation
        self.assertEqual(self.values_of("KnowledgeStatus"), ["know", "uncertain", "unknown"])
        self.assertTrue({"status", "confidence_permille", "coverage_permille", "cited_ids"} <= set(self.fields_of("KnowledgeAnswer")))


if __name__ == "__main__":
    sys.exit(unittest.main(verbosity=1))
