#!/usr/bin/env python3
"""Générateur IDL ACAI : interfaces/acai.idl.json -> en-tête C++ + module Python (Python >= 3.9, sans dépendance).

  python3 tools/idl_gen.py            régénère les fichiers générés
  python3 tools/idl_gen.py --check    échoue si les fichiers générés sont périmés ou si le contrat gelé a changé
  python3 tools/idl_gen.py --freeze   régénère puis met à jour interfaces/acai.idl.lock.json ;
                                      refuse tout changement non versionné (gel des contrats, porte G0)

Règles de gel : un message dont le contenu (ou celui d'une dépendance) change doit changer de version ;
un enum ou un struct qui change impose d'incrémenter idl_version.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_IDL = ROOT / "interfaces" / "acai.idl.json"
DEFAULT_LOCK = ROOT / "interfaces" / "acai.idl.lock.json"
DEFAULT_CPP = ROOT / "interfaces" / "generated" / "cpp" / "acai" / "idl" / "idl.hpp"
DEFAULT_PY = ROOT / "interfaces" / "python" / "acai_idl" / "messages.py"

CPP_SCALAR = {"u8": "std::uint8_t", "u16": "std::uint16_t", "u32": "std::uint32_t", "u64": "std::uint64_t",
              "i8": "std::int8_t", "i16": "std::int16_t", "i32": "std::int32_t", "i64": "std::int64_t",
              "f32": "float", "f64": "double", "bool": "bool", "string": "std::string"}
INT_RANGE = {"u8": (0, 2**8 - 1), "u16": (0, 2**16 - 1), "u32": (0, 2**32 - 1), "u64": (0, 2**64 - 1),
             "i8": (-2**7, 2**7 - 1), "i16": (-2**15, 2**15 - 1), "i32": (-2**31, 2**31 - 1),
             "i64": (-2**63, 2**63 - 1)}
QOS_VALUES = ("stream", "event", "state", "command")
RESERVED = {"alignas", "alignof", "and", "asm", "auto", "bool", "break", "case", "catch", "char", "class", "concept",
            "const", "constexpr", "continue", "decltype", "default", "delete", "do", "double", "else", "enum",
            "explicit", "export", "extern", "false", "float", "for", "friend", "goto", "if", "import", "inline",
            "int", "long", "major", "minor", "module", "mutable", "namespace", "new", "noexcept", "not", "nullptr",
            "operator", "or", "private", "protected", "public", "register", "requires", "return", "short",
            "signed", "sizeof", "static", "struct", "switch", "template", "this", "throw", "true", "try",
            "typedef", "typename", "union", "unsigned", "using", "virtual", "void", "volatile", "while", "xor"}
TYPE_NAME = re.compile(r"[A-Z][A-Za-z0-9]*$")
FIELD_NAME = re.compile(r"[a-z][a-z0-9_]*$")
SEMVER = re.compile(r"(\d+)\.(\d+)\.(\d+)$")


class IdlError(Exception):
    pass


def semver(text):
    m = SEMVER.match(str(text))
    if not m:
        raise IdlError("version invalide (attendu X.Y.Z) : %r" % (text,))
    return tuple(int(x) for x in m.groups())


def parse_type(text):
    text = text.strip()
    for kind in ("list", "optional"):
        m = re.fullmatch(kind + r"<(.+)>", text)
        if m:
            return (kind, parse_type(m.group(1)))
    m = re.fullmatch(r"array<(.+),\s*(\d+)>", text)
    if m:
        return ("array", parse_type(m.group(1)), int(m.group(2)))
    if re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", text):
        return ("name", text)
    raise IdlError("type illisible : %r" % text)


def named_types(ty):
    """Noms (hors scalaires) référencés par un type."""
    if ty[0] == "name":
        return set() if ty[1] in CPP_SCALAR else {ty[1]}
    return named_types(ty[1])


# ---------------------------------------------------------------- chargement et validation

def load(path):
    try:
        doc = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise IdlError("%s : %s" % (path, exc))
    semver(doc.get("idl_version", ""))
    table = {}
    for kind, key in (("enum", "enums"), ("struct", "structs"), ("message", "messages")):
        for d in doc.get(key, []):
            name = d.get("name", "")
            if not TYPE_NAME.match(name):
                raise IdlError("nom de type invalide : %r" % name)
            if name in table:
                raise IdlError("type défini deux fois : %s" % name)
            table[name] = (kind, d)
    for name, (kind, d) in table.items():
        if kind == "enum":
            check_enum(name, d)
        else:
            check_fields(name, d, table)
        if kind == "message":
            semver(d.get("version", ""))
            if d.get("qos") not in QOS_VALUES:
                raise IdlError("%s : qos doit être l'un de %s" % (name, QOS_VALUES))
    check_cycles(table)
    if any(k == "message" for k, _ in table.values()):
        if "SchemaId" not in table or table["SchemaId"][0] != "struct":
            raise IdlError("le struct SchemaId est requis par les messages")
        qos = table.get("Qos")
        if qos is None or qos[0] != "enum" or [v[0] for v in qos[1]["values"]][:4] != list(QOS_VALUES):
            raise IdlError("l'enum Qos (stream, event, state, command) est requis par les messages")
    return doc, table


def check_enum(name, d):
    repr_ = d.get("repr")
    if repr_ not in INT_RANGE:
        raise IdlError("%s : repr doit être un entier (u8, u16, ...)" % name)
    values = d.get("values") or []
    if not values:
        raise IdlError("%s : enum vide" % name)
    names, ints = set(), set()
    for entry in values:
        vname, vint = entry[0], entry[1]
        lo, hi = INT_RANGE[repr_]
        if not FIELD_NAME.match(vname) or vname in RESERVED:
            raise IdlError("%s : nom de valeur invalide %r" % (name, vname))
        if vname in names or vint in ints:
            raise IdlError("%s : valeur en double (%s = %s)" % (name, vname, vint))
        if not (lo <= vint <= hi):
            raise IdlError("%s.%s : %s hors de %s" % (name, vname, vint, repr_))
        names.add(vname)
        ints.add(vint)
    if 0 not in ints:
        raise IdlError("%s : une valeur 0 est requise (valeur par défaut C++ et Python)" % name)


def check_fields(name, d, table):
    fields = d.get("fields") or []
    if not fields:
        raise IdlError("%s : aucun champ" % name)
    seen = set()
    for f in fields:
        if len(f) not in (2, 3):
            raise IdlError("%s : champ mal formé %r" % (name, f))
        fname = f[0]
        if not FIELD_NAME.match(fname) or fname in RESERVED:
            raise IdlError("%s : nom de champ invalide %r" % (name, fname))
        if fname in seen:
            raise IdlError("%s : champ en double %r" % (name, fname))
        seen.add(fname)
        for ref in named_types(parse_type(f[1])):
            if ref not in table or table[ref][0] == "message":
                raise IdlError("%s.%s : type inconnu ou interdit %r" % (name, fname, ref))


def struct_deps(name, table):
    kind, d = table[name]
    deps = set()
    for f in d.get("fields", []):
        deps |= {r for r in named_types(parse_type(f[1])) if table[r][0] == "struct"}
    return deps


def check_cycles(table):
    state = {}

    def visit(n):
        if state.get(n) == 1:
            raise IdlError("cycle de types autour de %s" % n)
        if state.get(n) == 2:
            return
        state[n] = 1
        if table[n][0] != "enum":
            for dep in sorted(struct_deps(n, table)):
                visit(dep)
        state[n] = 2

    for n in table:
        visit(n)


def struct_order(table):
    order, seen = [], set()

    def visit(n):
        if n in seen:
            return
        seen.add(n)
        for dep in sorted(struct_deps(n, table)):
            visit(dep)
        order.append(n)

    for n, (kind, _) in table.items():
        if kind == "struct":
            visit(n)
    return order


# ---------------------------------------------------------------- empreintes et gel

def closure(name, table):
    names, todo = set(), [name]
    while todo:
        n = todo.pop()
        if n in names:
            continue
        names.add(n)
        kind, d = table[n]
        if kind != "enum":
            for f in d["fields"]:
                todo.extend(named_types(parse_type(f[1])))
    return names


def fingerprint(name, table):
    payload = {}
    for n in sorted(closure(name, table)):
        kind, d = table[n]
        content = {k: v for k, v in d.items() if k not in ("doc", "version")}
        if "fields" in content:
            content["fields"] = [[f[0], f[1].replace(" ", "")] for f in content["fields"]]
        payload[n] = [kind, content]
    text = json.dumps(payload, sort_keys=True, separators=(",", ":"))
    return hashlib.sha256(text.encode("utf-8")).hexdigest()[:16]


def make_lock(doc, table):
    defs = {}
    for name, (kind, d) in sorted(table.items()):
        entry = {"kind": kind, "fingerprint": fingerprint(name, table)}
        if kind == "message":
            entry["version"] = d["version"]
        defs[name] = entry
    return {"idl_version": doc["idl_version"], "definitions": defs}


def freeze_problems(old, new):
    problems = []
    old_v, new_v = semver(old["idl_version"]), semver(new["idl_version"])
    if new_v < old_v:
        problems.append("idl_version décrémentée (%s -> %s)" % (old["idl_version"], new["idl_version"]))
    idl_bumped = new_v > old_v
    for name, o in sorted(old["definitions"].items()):
        n = new["definitions"].get(name)
        if n is None:
            if not idl_bumped:
                problems.append("%s : supprimé sans incrément de idl_version (%s)" % (name, old["idl_version"]))
        elif n["fingerprint"] != o["fingerprint"]:
            if n["kind"] == "message":
                if semver(n["version"]) <= semver(o["version"]):
                    problems.append("%s : contenu modifié (ou dépendance modifiée) sans incrément de sa version (%s)"
                                    % (name, o["version"]))
            elif not idl_bumped:
                problems.append("%s : %s modifié sans incrément de idl_version (%s)"
                                % (name, n["kind"], old["idl_version"]))
    return problems


def lock_diff(old, new):
    names = set(old["definitions"]) | set(new["definitions"])
    changed = [n for n in sorted(names) if old["definitions"].get(n) != new["definitions"].get(n)]
    if old["idl_version"] != new["idl_version"]:
        changed.append("idl_version")
    return changed


# ---------------------------------------------------------------- génération C++

def cpp_type(ty):
    kind = ty[0]
    if kind == "list":
        return "std::vector<%s>" % cpp_type(ty[1])
    if kind == "optional":
        return "std::optional<%s>" % cpp_type(ty[1])
    if kind == "array":
        return "std::array<%s, %d>" % (cpp_type(ty[1]), ty[2])
    return CPP_SCALAR.get(ty[1], ty[1])


def emit_cpp(doc, table):
    out = []
    add = out.append
    add("// GENERATED by tools/idl_gen.py from interfaces/acai.idl.json -- DO NOT EDIT.")
    add("// IDL version %s." % doc["idl_version"])
    add("#pragma once")
    add("")
    for inc in ("<array>", "<cstdint>", "<optional>", "<string>", "<string_view>", "<vector>"):
        add("#include " + inc)
    add("")
    add('#include "acai/idl/codec.hpp"')
    add("")
    add("namespace acai::idl {")
    add("")
    add('inline constexpr std::string_view kIdlVersion = "%s";' % doc["idl_version"])
    add("")
    for name, (kind, d) in table.items():
        if kind != "enum":
            continue
        if d.get("doc"):
            add("// " + d["doc"])
        add("enum class %s : %s {" % (name, CPP_SCALAR[d["repr"]]))
        for vname, vint in d["values"]:
            add("  %s = %d," % (vname, vint))
        add("};")
        add("inline constexpr const char* to_string(%s v) {" % name)
        add("  switch (v) {")
        for vname, _ in d["values"]:
            add('    case %s::%s: return "%s";' % (name, vname, vname))
        add("  }")
        add('  return "unknown";')
        add("}")
        add("")
    ordered = struct_order(table) + [n for n, (k, _) in table.items() if k == "message"]
    for name in ordered:
        kind, d = table[name]
        if d.get("doc"):
            add("// " + d["doc"])
        add("struct %s {" % name)
        for f in d["fields"]:
            comment = "  // " + f[2] if len(f) > 2 else ""
            add("  %s %s{};%s" % (cpp_type(parse_type(f[1])), f[0], comment))
        add("  bool operator==(const %s&) const = default;" % name)
        add("};")
        add("inline void put(ByteWriter& w, const %s& v) {" % name)
        for f in d["fields"]:
            add("  put(w, v.%s);" % f[0])
        add("}")
        add("inline void get(ByteReader& r, %s& v) {" % name)
        for f in d["fields"]:
            add("  get(r, v.%s);" % f[0])
        add("}")
        add("")
    add("// Métadonnées de schéma de chaque message (nom, version, classe de données).")
    add("template <class T>")
    add("struct SchemaTraits;")
    add("")
    for name, (kind, d) in table.items():
        if kind != "message":
            continue
        major, minor, patch = semver(d["version"])
        add("template <>")
        add("struct SchemaTraits<%s> {" % name)
        add('  static constexpr std::string_view name = "acai.%s";' % name)
        add("  static constexpr std::uint16_t version_major = %d;" % major)
        add("  static constexpr std::uint16_t version_minor = %d;" % minor)
        add("  static constexpr std::uint16_t version_patch = %d;" % patch)
        add("  static constexpr Qos qos = Qos::%s;" % d["qos"])
        add("};")
        add("")
    add("template <class T>")
    add("SchemaId schema_id_of() {")
    add("  return SchemaId{std::string(SchemaTraits<T>::name), SchemaTraits<T>::version_major,")
    add("                  SchemaTraits<T>::version_minor, SchemaTraits<T>::version_patch};")
    add("}")
    add("")
    add("}  // namespace acai::idl")
    return "\n".join(out) + "\n"


# ---------------------------------------------------------------- génération Python

def py_annotation(ty):
    kind = ty[0]
    if kind in ("list", "array"):
        return "List[%s]" % py_annotation(ty[1])
    if kind == "optional":
        return "Optional[%s]" % py_annotation(ty[1])
    name = ty[1]
    if name in ("f32", "f64"):
        return "float"
    if name == "bool":
        return "bool"
    if name == "string":
        return "str"
    if name in CPP_SCALAR:
        return "int"
    return name


def py_value(ty, table):
    """Expression Python de la valeur par défaut d'un type (équivalent de `{}` en C++)."""
    kind = ty[0]
    if kind == "list":
        return "[]"
    if kind == "optional":
        return "None"
    if kind == "array":
        return "[%s for _ in range(%d)]" % (py_value(ty[1], table), ty[2])
    name = ty[1]
    if name in ("f32", "f64"):
        return "0.0"
    if name == "bool":
        return "False"
    if name == "string":
        return '""'
    if name in CPP_SCALAR:
        return "0"
    if table[name][0] == "enum":
        zero = [v[0] for v in table[name][1]["values"] if v[1] == 0][0]
        return "%s.%s" % (name, zero)
    return "%s()" % name


def py_default(ty, table):
    kind = ty[0]
    if kind == "optional":
        return "None"
    if kind in ("list", "array") or (kind == "name" and ty[1] in table and table[ty[1]][0] == "struct"):
        return "field(default_factory=lambda: %s)" % py_value(ty, table)
    return py_value(ty, table)


def emit_py(doc, table):
    out = []
    add = out.append
    add('"""GENERATED by tools/idl_gen.py from interfaces/acai.idl.json -- DO NOT EDIT."""')
    add("from dataclasses import dataclass, field")
    add("from enum import IntEnum")
    add("from typing import List, Optional")
    add("")
    add("from .codec import register_enum, register_struct")
    add("")
    add('IDL_VERSION = "%s"' % doc["idl_version"])
    add("")
    for name, (kind, d) in table.items():
        if kind != "enum":
            continue
        add("")
        add("class %s(IntEnum):" % name)
        if d.get("doc"):
            add('    """%s"""' % d["doc"])
        for vname, vint in d["values"]:
            add("    %s = %d" % (vname, vint))
        add("")
        add('register_enum(%s, "%s")' % (name, d["repr"]))
    ordered = struct_order(table) + [n for n, (k, _) in table.items() if k == "message"]
    for name in ordered:
        kind, d = table[name]
        add("")
        add("")
        add("@dataclass")
        add("class %s:" % name)
        if d.get("doc"):
            add('    """%s"""' % d["doc"])
        for f in d["fields"]:
            ty = parse_type(f[1])
            comment = "  # " + f[2] if len(f) > 2 else ""
            add("    %s: %s = %s%s" % (f[0], py_annotation(ty), py_default(ty, table), comment))
        add("")
        add("")
        add("register_struct(%s, [%s])" % (name, ", ".join('("%s", "%s")' % (f[0], f[1].replace(" ", ""))
                                                           for f in d["fields"])))
    messages = [(n, d) for n, (k, d) in table.items() if k == "message"]
    add("")
    add("")
    add("MESSAGES = {")
    for name, _ in messages:
        add('    "acai.%s": %s,' % (name, name))
    add("}")
    add("MESSAGE_INFO = {")
    for name, d in messages:
        add('    "acai.%s": {"version": "%s", "qos": "%s"},' % (name, d["version"], d["qos"]))
    add("}")
    return "\n".join(out) + "\n"


# ---------------------------------------------------------------- programme principal

def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--check", action="store_true", help="vérifie fichiers générés et gel, sans rien écrire")
    ap.add_argument("--freeze", action="store_true", help="met à jour le fichier de gel (refuse les changements non versionnés)")
    ap.add_argument("--idl", default=str(DEFAULT_IDL))
    ap.add_argument("--lock", default=str(DEFAULT_LOCK))
    ap.add_argument("--out-cpp", default=str(DEFAULT_CPP))
    ap.add_argument("--out-py", default=str(DEFAULT_PY))
    args = ap.parse_args(argv)

    try:
        doc, table = load(args.idl)
    except IdlError as exc:
        print("idl_gen : %s" % exc, file=sys.stderr)
        return 2
    outputs = [(Path(args.out_cpp), emit_cpp(doc, table)), (Path(args.out_py), emit_py(doc, table))]
    new_lock = make_lock(doc, table)
    lock_path = Path(args.lock)
    old_lock = json.loads(lock_path.read_text(encoding="utf-8")) if lock_path.exists() else None

    if args.check:
        problems = []
        for path, text in outputs:
            if not path.exists() or path.read_text(encoding="utf-8") != text:
                problems.append("%s est périmé : lancer tools/idl_gen.py" % path)
        if old_lock is None:
            problems.append("%s absent : lancer tools/idl_gen.py --freeze" % lock_path)
        elif old_lock != new_lock:
            problems.append("contrat modifié depuis le gel : %s (incrémenter les versions puis --freeze)"
                            % ", ".join(lock_diff(old_lock, new_lock)))
        for p in problems:
            print("idl_gen --check : " + p, file=sys.stderr)
        return 1 if problems else 0

    if args.freeze and old_lock is not None:
        problems = freeze_problems(old_lock, new_lock)
        if problems:
            print("idl_gen --freeze refusé (versionner le changement d'abord) :", file=sys.stderr)
            for p in problems:
                print("  - " + p, file=sys.stderr)
            return 2

    for path, text in outputs:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(text.encode("utf-8"))
    if args.freeze:
        lock_path.parent.mkdir(parents=True, exist_ok=True)
        lock_path.write_bytes((json.dumps(new_lock, indent=2, sort_keys=True) + "\n").encode("utf-8"))
        print("contrats gelés : idl_version %s, %d définitions" % (doc["idl_version"], len(new_lock["definitions"])))
    else:
        print("fichiers générés (gel non mis à jour)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
