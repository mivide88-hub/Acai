#!/usr/bin/env python3
"""Tests de tools/idl_apply_fragment.py et invariants IDL de P2 (ATT-04, SOI/EXE)."""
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

FRAGMENT = ROOT / "interfaces" / "fragments" / "p2.idl.json"
BASE = ROOT / "tests" / "golden" / "idl_p0_base.json"  # IDL de P0 avant tout fragment


class FragmentTests(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        self.idl = self.tmp / "acai.idl.json"
        shutil.copy(BASE, self.idl)

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def run_tool(self, fragment=FRAGMENT, *extra):
        return app.main([str(fragment), "--idl", str(self.idl), *extra])

    def test_apply_adds_everything_and_preserves_the_original_text(self):
        before = BASE.read_text(encoding="utf-8").splitlines()
        self.assertEqual(self.run_tool(), 0)
        after = self.idl.read_text(encoding="utf-8").splitlines()
        _, table = idl_gen.load(self.idl)  # l'IDL fusionné est valide pour le générateur
        self.assertEqual(len(table), 12 + 43)
        # le texte d'origine reste, dans l'ordre ; seules quelques lignes changent (version, virgules de fin de tableau)
        kept, j = 0, 0
        for line in before:  # sous-suite ordonnée : une ligne modifiée ne fait pas perdre les suivantes
            k = j
            while k < len(after) and after[k].rstrip(",") != line.rstrip(","):
                k += 1
            if k < len(after):
                kept += 1
                j = k + 1
        self.assertGreaterEqual(kept, len(before) - 6)
        self.assertIn('"idl_version": "0.2.0"', "\n".join(after))

    def test_apply_is_idempotent_and_check_passes(self):
        self.assertEqual(self.run_tool(), 0)
        once = self.idl.read_text(encoding="utf-8")
        self.assertEqual(self.run_tool(), 0)
        self.assertEqual(self.idl.read_text(encoding="utf-8"), once)
        self.assertEqual(self.run_tool(FRAGMENT, "--check"), 0)

    def test_check_fails_when_not_applied(self):
        self.assertEqual(self.run_tool(FRAGMENT, "--check"), 1)

    def test_collision_with_a_different_definition_is_refused_and_nothing_is_written(self):
        self.assertEqual(self.run_tool(), 0)
        frag = json.loads(FRAGMENT.read_text(encoding="utf-8"))
        for m in frag["messages"]:
            if m["name"] == "Tick":
                m["fields"].append(["extra", "u8"])
        bad = self.tmp / "bad.json"
        bad.write_text(json.dumps(frag), encoding="utf-8")
        snapshot = self.idl.read_text(encoding="utf-8")
        self.assertEqual(self.run_tool(bad), 1)
        self.assertEqual(self.idl.read_text(encoding="utf-8"), snapshot)

    def test_invalid_fragment_is_refused_before_writing(self):
        frag = {"fragment": "oops", "messages": [{"name": "Broken", "version": "0.1.0", "qos": "event", "fields": [["x", "type_inconnu"]]}]}
        bad = self.tmp / "broken.json"
        bad.write_text(json.dumps(frag), encoding="utf-8")
        snapshot = self.idl.read_text(encoding="utf-8")
        self.assertEqual(self.run_tool(bad), 1)
        self.assertEqual(self.idl.read_text(encoding="utf-8"), snapshot)

    def test_a_higher_existing_version_is_never_lowered(self):
        text = self.idl.read_text(encoding="utf-8").replace('"idl_version": "0.1.0"', '"idl_version": "0.5.0"')
        self.idl.write_text(text, encoding="utf-8")
        self.assertEqual(self.run_tool(), 0)
        self.assertIn('"idl_version": "0.5.0"', self.idl.read_text(encoding="utf-8"))

    def test_two_fragments_can_be_applied_in_any_order(self):
        other = {"fragment": "p1", "min_idl_version": "0.2.0", "messages": [
            {"name": "WorldProbe", "version": "0.1.0", "qos": "state", "fields": [["track_id", "u64"]]}]}
        p1 = self.tmp / "p1.json"
        p1.write_text(json.dumps(other), encoding="utf-8")
        self.assertEqual(self.run_tool(p1), 0)
        self.assertEqual(self.run_tool(), 0)
        _, table = idl_gen.load(self.idl)
        names = {n for n, (kind, _) in table.items() if kind == "message"}
        self.assertTrue({"WorldProbe", "Tick", "Decision"} <= names)


class InvariantTests(unittest.TestCase):
    """Invariants sur l'IDL réel du dépôt (celui que le générateur gèle)."""

    @classmethod
    def setUpClass(cls):
        cls.doc = json.loads((ROOT / "interfaces" / "acai.idl.json").read_text(encoding="utf-8"))

    def fields_of(self, name):
        for key in ("structs", "messages"):
            for d in self.doc[key]:
                if d["name"] == name:
                    return [f[0] for f in d["fields"]]
        self.fail("définition absente : " + name)

    def test_importance_is_never_set_by_producers(self):
        # ATT-04 : l'importance est une annotation calculée par l'évaluation ; aucun message producteur n'en porte.
        # Les évaluateurs : l'attention (ImportanceNote, P2) et, depuis P3, l'affect (AppraisalNote : résultat de l'évaluation sur sept dimensions).
        holders = [d["name"] for key in ("structs", "messages") for d in self.doc[key] if any("importance" in f[0] for f in d["fields"])]
        self.assertIn("ImportanceNote", holders)
        self.assertTrue(set(holders) <= {"ImportanceNote", "AppraisalNote"}, holders)
        self.assertNotIn("importance", " ".join(self.fields_of("Observation") + self.fields_of("ChangeEvent")))

    def test_the_fragment_is_fully_present(self):
        self.assertEqual(app.main([str(FRAGMENT), "--check"]), 0)

    def test_every_decision_message_carries_what_the_registry_needs(self):
        # EXE-04 : entrées, options et scores, contraintes, choix, proposants
        need = {"input_ids", "options", "constraints", "chosen", "proposers"}
        self.assertTrue(need <= set(self.fields_of("Decision")))

    def test_commands_are_typed_as_commands(self):
        qos = {m["name"]: m["qos"] for m in self.doc["messages"]}
        for name in ("ActionRequest", "ActionCancel", "LocomotionCommand", "SafetyRequest", "GoalProposal", "HumanOrder"):
            self.assertEqual(qos[name], "command", name)


if __name__ == "__main__":
    sys.exit(unittest.main(verbosity=1))
