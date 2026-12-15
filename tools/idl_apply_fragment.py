#!/usr/bin/env python3
"""Applique un fragment IDL (ajouts seulement) à interfaces/acai.idl.json sans reformater le reste du fichier.

  python3 tools/idl_apply_fragment.py interfaces/fragments/p2.idl.json            applique le fragment
  python3 tools/idl_apply_fragment.py interfaces/fragments/p2.idl.json --check    échoue si le fragment n'est pas déjà appliqué tel quel

Pourquoi : plusieurs phases ajoutent des messages en parallèle (P1, P2, ...). Un fragment s'insère dans l'IDL quel que soit
son état, et une collision de nom (même nom, définition différente) est refusée au lieu d'écraser quoi que ce soit.
Ensuite, comme d'habitude : python3 tools/idl_gen.py --freeze   (puis cmake --build).

Code retour : 0 = fait (ou déjà fait) ; 1 = collision, fragment invalide ou IDL invalide après fusion ; 2 = usage.
"""
from __future__ import annotations

import argparse
import json
import re
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(Path(__file__).resolve().parent))
import idl_gen  # noqa: E402  (même dossier)

KEYS = (("enums", "enum"), ("structs", "struct"), ("messages", "message"))


def comparable(defn):
    """Contenu qui compte pour l'identité d'une définition (la documentation n'en fait pas partie)."""
    out = {k: v for k, v in defn.items() if k != "doc"}
    if "fields" in out:
        out["fields"] = [[f[0], f[1].replace(" ", "")] for f in out["fields"]]
    return out


def render(defn):
    """Même style que le fichier existant : champs un par ligne, valeurs d'enum regroupées."""
    js = lambda v: json.dumps(v, ensure_ascii=False)  # noqa: E731
    head = ", ".join("%s: %s" % (js(k), js(v)) for k, v in defn.items() if k not in ("fields", "values"))
    if "values" in defn:
        items = [js(v) for v in defn["values"]]
        lines, cur = [], ""
        for it in items:
            if cur and len(cur) + len(it) > 100:
                lines.append(cur)
                cur = ""
            cur += (", " if cur else "") + it
        lines.append(cur)
        return "{ %s,\n      \"values\": [%s] }" % (head, (",\n                 ").join(lines))
    fields = (",\n        ").join(js(f) for f in defn["fields"])
    return "{ %s,\n      \"fields\": [\n        %s] }" % (head, fields)


def array_end(text, key):
    """Position du ']' qui ferme le tableau de premier niveau \"key\" (parcours conscient des chaînes)."""
    m = re.search(r'"%s"\s*:\s*\[' % re.escape(key), text)
    if not m:
        raise idl_gen.IdlError("clé absente de l'IDL : %s" % key)
    depth, i, in_str = 1, m.end(), False
    while i < len(text):
        c = text[i]
        if in_str:
            if c == "\\":
                i += 1
            elif c == '"':
                in_str = False
        elif c == '"':
            in_str = True
        elif c == "[":
            depth += 1
        elif c == "]":
            depth -= 1
            if depth == 0:
                return i
        i += 1
    raise idl_gen.IdlError("tableau non fermé : %s" % key)


def plan(base_doc, frag):
    """-> (à ajouter {clé: [définitions]}, collisions [str])."""
    existing = {}
    for key, _ in KEYS:
        for d in base_doc.get(key, []):
            existing[d["name"]] = d
    to_add, collisions = {k: [] for k, _ in KEYS}, []
    for key, _ in KEYS:
        for d in frag.get(key, []):
            old = existing.get(d["name"])
            if old is None:
                to_add[key].append(d)
            elif comparable(old) != comparable(d):
                collisions.append("%s : existe déjà avec une définition différente (renommer dans le fragment)" % d["name"])
    return to_add, collisions


def merged_text(text, to_add, min_version):
    for key, _ in KEYS:
        if not to_add[key]:
            continue
        end = array_end(text, key)
        j = end
        while text[j - 1].isspace():
            j -= 1
        text = text[:j] + ",\n    " + ",\n    ".join(render(d) for d in to_add[key]) + text[j:]
    doc = json.loads(text)
    if min_version and idl_gen.semver(min_version) > idl_gen.semver(doc["idl_version"]):
        text = re.sub(r'("idl_version"\s*:\s*")[^"]*(")', r"\g<1>%s\g<2>" % min_version, text, count=1)
    return text


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("fragment")
    ap.add_argument("--idl", default=str(idl_gen.DEFAULT_IDL))
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args(argv)
    try:
        frag = json.loads(Path(args.fragment).read_text(encoding="utf-8"))
        idl_path = Path(args.idl)
        text = idl_path.read_text(encoding="utf-8")
        base = json.loads(text)
        to_add, collisions = plan(base, frag)
        if collisions:
            print("\n".join("COLLISION " + c for c in collisions), file=sys.stderr)
            return 1
        count = sum(len(v) for v in to_add.values())
        if args.check:
            if count:
                print("fragment %s non appliqué (%d définitions manquantes)" % (frag.get("fragment"), count), file=sys.stderr)
                return 1
            print("fragment %s : présent dans l'IDL" % frag.get("fragment"))
            return 0
        new_text = merged_text(text, to_add, frag.get("min_idl_version"))
        if new_text == text:
            print("fragment %s : déjà appliqué, rien à faire" % frag.get("fragment"))
            return 0
        with tempfile.TemporaryDirectory() as tmp:  # on valide AVANT d'écrire
            probe = Path(tmp) / "probe.idl.json"
            probe.write_text(new_text, encoding="utf-8")
            idl_gen.load(probe)
        idl_path.write_text(new_text, encoding="utf-8")
        print("fragment %s : %d définitions ajoutées. Étape suivante : python3 tools/idl_gen.py --freeze" % (frag.get("fragment"), count))
        return 0
    except (OSError, ValueError, KeyError, idl_gen.IdlError) as exc:
        print("erreur : %s" % exc, file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
