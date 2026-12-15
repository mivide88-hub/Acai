#!/usr/bin/env python3
"""Tests Python du contrat IDL (compatible Python 3.9).

  python3 tests/py/test_idl.py [--demo-log fichier.acailog]   lance les tests
  python3 tests/py/test_idl.py --make-golden                  (ré)écrit les octets d'or

Les valeurs d'exemple sont dupliquées dans tests/test_codec.cpp : les octets d'or sont produits ici
(implémentation Python) et relus par le test C++ ; les deux implémentations doivent donc s'accorder
sur le même encodage.
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "interfaces" / "python"))
sys.path.insert(0, str(ROOT / "tools"))

from acai_idl import codec, messages as m  # noqa: E402
import acai_log  # noqa: E402

GOLDEN = ROOT / "tests" / "golden"
GEN = ROOT / "tools" / "idl_gen.py"
DEMO_LOG = None


def sample_envelope():
    return m.Envelope(
        schema=m.SchemaId(name="acai.Observation", version_major=0, version_minor=1, version_patch=0),
        msg_id=0x0123456789ABCDEF, source="sim/camera", capture_time_ns=1_000_000_000,
        publish_time_ns=1_000_500_000, frame_id="map", cause_ids=[1, 2, 3], confidence=0.75,
        provenance=m.Provenance.inferred, validity_ms=250, qos=m.Qos.event)


def sample_observation():
    cov = [0.0] * 36
    cov[0] = cov[7] = cov[14] = 0.25
    return m.Observation(
        track_id=7,
        class_probs=[m.ClassProb(label="cup", probability=0.5), m.ClassProb(label="bottle", probability=0.25)],
        pose=m.PoseWithCovariance(position_m=[1.0, 0.5, 0.0], orientation_xyzw=[0.0, 0.0, 0.0, 1.0],
                                  covariance_6x6=cov),
        source_sensors=["camera_link"], quality=0.5)


class CodecTests(unittest.TestCase):
    def test_golden_files_match_the_python_encoder(self):
        self.assertEqual(codec.encode(sample_envelope()), (GOLDEN / "envelope_v0_1.bin").read_bytes())
        self.assertEqual(codec.encode(sample_observation()), (GOLDEN / "observation_v0_1.bin").read_bytes())

    def test_roundtrip_every_message_type(self):
        samples = [
            sample_envelope(), sample_observation(), m.Envelope(), m.Observation(),
            m.ImuSample(accel_mps2=[0.0, -0.5, 9.80665], gyro_radps=[1e-3, -2e-3, 0.0]),
            m.ChangeEvent(kind=m.ChangeKind.displacement, track_id=1,
                          previous_position_m=[0.7, 0.5, 0.0], new_position_m=[1.0, 0.5, 0.0]),
            m.ChangeEvent(),
            m.ModuleHealth(module_name="world", state=m.HealthState.degraded, cycle_time_ns=1234567,
                           queue_depth=3, dropped_count=9),
        ]
        for s in samples:
            self.assertEqual(codec.decode(type(s), codec.encode(s)), s)

    def test_every_truncation_is_rejected(self):
        data = codec.encode(sample_observation())
        for n in range(len(data)):
            with self.assertRaises(codec.DecodeError):
                codec.decode(m.Observation, data[:n])

    def test_trailing_bytes_are_rejected_unless_allowed(self):
        data = codec.encode(sample_observation()) + b"\x00"
        with self.assertRaises(codec.DecodeError):
            codec.decode(m.Observation, data)
        self.assertEqual(codec.decode(m.Observation, data, allow_trailing=True), sample_observation())

    def test_registry_lists_every_message(self):
        # Le registre généré liste exactement les messages de l'IDL courant (qui grandit avec les phases : P1, P2...),
        # et contient toujours ceux de P0.
        idl = json.loads((Path(__file__).resolve().parent.parent.parent / "interfaces" / "acai.idl.json").read_text(encoding="utf-8"))
        self.assertEqual(sorted(m.MESSAGES), sorted("acai." + d["name"] for d in idl["messages"]))
        self.assertTrue({"acai.ChangeEvent", "acai.ImuSample", "acai.ModuleHealth", "acai.Observation"} <= set(m.MESSAGES))


class FreezeTests(unittest.TestCase):
    """Le gel des contrats (G0) : un changement non versionné doit être refusé."""

    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp(prefix="acai_idl_"))
        self.idl = self.tmp / "idl.json"
        self.idl.write_text((ROOT / "interfaces" / "acai.idl.json").read_text(encoding="utf-8"), encoding="utf-8")

    def gen(self, *flags):
        cmd = [sys.executable, str(GEN), "--idl", str(self.idl), "--lock", str(self.tmp / "lock.json"),
               "--out-cpp", str(self.tmp / "idl.hpp"), "--out-py", str(self.tmp / "messages.py")] + list(flags)
        return subprocess.run(cmd, capture_output=True, text=True)

    def edit(self, fn):
        doc = json.loads(self.idl.read_text(encoding="utf-8"))
        fn(doc)
        self.idl.write_text(json.dumps(doc, indent=2), encoding="utf-8")

    @staticmethod
    def find(doc, kind, name):
        return next(x for x in doc[kind] if x["name"] == name)

    def test_frozen_idl_passes_the_check(self):
        self.assertEqual(self.gen("--freeze").returncode, 0)
        self.assertEqual(self.gen("--check").returncode, 0)

    def test_a_message_change_needs_a_version_bump(self):
        self.assertEqual(self.gen("--freeze").returncode, 0)
        self.edit(lambda d: self.find(d, "messages", "ImuSample")["fields"].append(["temperature_c", "f32"]))
        self.assertEqual(self.gen().returncode, 0)                 # régénérer reste possible
        self.assertNotEqual(self.gen("--check").returncode, 0)     # mais le contrat n'est plus gelé
        refused = self.gen("--freeze")
        self.assertNotEqual(refused.returncode, 0)
        self.assertIn("ImuSample", refused.stderr)
        self.edit(lambda d: self.find(d, "messages", "ImuSample").update(version="0.2.0"))
        self.assertEqual(self.gen("--freeze").returncode, 0)
        self.assertEqual(self.gen("--check").returncode, 0)

    def test_a_nested_struct_change_propagates_to_dependent_messages(self):
        self.assertEqual(self.gen("--freeze").returncode, 0)
        self.edit(lambda d: self.find(d, "structs", "PoseWithCovariance")["fields"].append(["frame_hint", "string"]))
        refused = self.gen("--freeze")
        self.assertNotEqual(refused.returncode, 0)
        self.assertIn("PoseWithCovariance", refused.stderr)
        self.assertIn("Observation", refused.stderr)
        def bump_minor(d):  # incrément RELATIF : l'IDL a déjà pu être versionné par une phase précédente
            major, minor, patch = (int(x) for x in d["idl_version"].split("."))
            d.update(idl_version="%d.%d.%d" % (major, minor + 1, patch))
        self.edit(bump_minor)
        refused = self.gen("--freeze")
        self.assertNotEqual(refused.returncode, 0)
        self.assertNotIn("PoseWithCovariance", refused.stderr)
        self.assertIn("Observation", refused.stderr)               # sa version n'a pas bougé
        self.edit(lambda d: self.find(d, "messages", "Observation").update(version="0.2.0"))
        self.assertEqual(self.gen("--freeze").returncode, 0)

    def test_an_unknown_type_is_refused(self):
        self.edit(lambda d: self.find(d, "messages", "ImuSample")["fields"].append(["x", "list<nope>"]))
        bad = self.gen()
        self.assertNotEqual(bad.returncode, 0)
        self.assertIn("nope", bad.stderr)


class DemoLogTests(unittest.TestCase):
    def test_python_reads_the_cpp_recording(self):
        if not DEMO_LOG:
            self.skipTest("pas de --demo-log")
        records, status = acai_log.read_log(DEMO_LOG)
        self.assertEqual(status, "end")
        counts = {}
        for r in records:
            counts[r.topic] = counts.get(r.topic, 0) + 1
        self.assertEqual(counts, {"/sensors/imu": 1000, "/perception/observations": 80, "/world/events": 2})
        for r in records:
            self.assertIsNotNone(acai_log.decode_payload(r))
        events = [acai_log.decode_payload(r) for r in records if r.topic == "/world/events"]
        self.assertEqual([e.kind for e in events], [m.ChangeKind.appearance, m.ChangeKind.displacement])


def main():
    global DEMO_LOG
    ap = argparse.ArgumentParser(add_help=False)
    ap.add_argument("--demo-log")
    ap.add_argument("--make-golden", action="store_true")
    args, rest = ap.parse_known_args()
    if args.make_golden:
        GOLDEN.mkdir(parents=True, exist_ok=True)
        (GOLDEN / "envelope_v0_1.bin").write_bytes(codec.encode(sample_envelope()))
        (GOLDEN / "observation_v0_1.bin").write_bytes(codec.encode(sample_observation()))
        print("octets d'or écrits dans", GOLDEN)
        return 0
    DEMO_LOG = args.demo_log
    unittest.main(argv=[sys.argv[0]] + rest, verbosity=1)


if __name__ == "__main__":
    sys.exit(main())
