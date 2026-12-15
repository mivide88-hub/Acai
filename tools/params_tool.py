#!/usr/bin/env python3
"""params_tool.py — paramètres de sécurité du superviseur A3 (SEC-07).

Commandes
  genkey <fichier> [--force]          clé HMAC de 32 octets (hexadécimal, droits 0600) — ne jamais la versionner
  template                            gabarit JSON du profil « banc, robot suspendu » (EXEMPLE non calibré)
  pack <json> <clé> <sortie.bin>      bloc binaire scellé HMAC-SHA256
  verify <bloc.bin> <clé>             contrôle du sceau (code 1 si invalide)
  show <bloc.bin>                     décode le bloc en JSON (sans vérifier le sceau)

La disposition binaire est lue dans robot/safety-firmware/include/sv/sv_params_fields.def, source unique
partagée avec le firmware C : little-endian, champs dans l'ordre du fichier, puis HMAC-SHA256 (32 octets).
Ce script ne valide PAS la cohérence métier : le firmware (sv_params_validate) est l'autorité.
"""
import argparse
import hashlib
import hmac
import json
import os
import re
import secrets
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
DEF_PATH = os.path.join(HERE, "..", "robot", "safety-firmware", "include", "sv", "sv_params_fields.def")
MAGIC = 0x31505653          # "SVP1"
LAYOUT_VERSION = 1
MAC_LEN = 32
FMT = {"U8": ("B", 1, 0, 0xFF), "U16": ("H", 2, 0, 0xFFFF), "U32": ("I", 4, 0, 0xFFFFFFFF), "F32": ("f", 4, None, None)}


class ToolError(Exception):
    pass


def parse_def(path=DEF_PATH):
    consts, fields = {}, []
    with open(path, encoding="utf-8") as fh:
        for raw in fh:
            line = raw.strip()
            m = re.match(r"SV_CONST\((\w+),\s*(\d+)\)", line)
            if m:
                consts[m.group(1)] = int(m.group(2))
                continue
            m = re.match(r"SV_(U8|U16|U32|F32)(A?)\((\w+)(?:,\s*(\w+))?\)", line)
            if m:
                typ, arr, name, cnt = m.groups()
                fields.append((name, typ, consts[cnt] if arr else None))
    return consts, fields


def expected_size(fields):
    return sum(FMT[t][1] * (c if c else 1) for _, t, c in fields) + MAC_LEN


def default_profile(consts):
    """Profil « banc, robot suspendu » : EXEMPLE de valeurs initiales prudentes, NON calibrées."""
    J, n = consts["SV_MAX_JOINTS"], 12

    def per_joint(vals):
        return list(vals) + [0] * (J - len(vals))

    leg_min, leg_max = [-0.8, -1.6, 0.2], [0.8, 1.6, 2.6]       # rad : abduction, hanche, genou (exemple)
    return {
        "_comment": [
            "EXEMPLE — valeurs initiales NON calibrées du profil banc/robot suspendu (cahier des charges §2, H3).",
            "Interdit sur robot réel tant que SEC-06 (analyse puissance coupée), DO-3 et DO-7 ne sont pas fermés.",
            "Les valeurs chiffrées seront calibrées par mesure, puis figées (cahier des charges §0).",
            "Unités : s/us, rad, rad/s, N.m, A, degC, V, W. Indices de fault_* = ordre de sv_fault_t."],
        "magic": MAGIC, "layout_version": LAYOUT_VERSION, "profile_id": 1, "n_joints": n,
        "tick_period_us": 1000, "tick_overrun_us": 5000,
        "loco_timeout_us": 50000, "cog_soft_us": 500000, "cog_hard_us": 5000000,
        "max_consecutive_rejects": 5, "cmd_validity_max_ms": 50,
        "recover_stable_us": 2000000, "recover_req_ttl_us": 500000,
        "cs_stable_us": 500000, "cs_timeout_us": 5000000,
        "ack_hold_us": 300000, "ack_min_release_us": 100000,
        "estop_cut_max_us": 100000, "power_on_timeout_us": 500000, "power_off_timeout_us": 200000,
        "protection_policy": 1, "require_estop_proof": 1,
        "vbus_warn_v": 22.0, "vbus_crit_v": 20.0,
        "tilt_soft_rad": 0.45, "tilt_hard_rad": 0.9, "rate_hard_rad_s": 8.0,
        "shock_accel_ms2": 60.0, "stop_vel_thresh": 0.05, "meas_invalid_scale": 0.5,
        "state_vel_scale": [1.0, 0.5, 0.25, 0.0],
        "state_eff_scale": [1.0, 0.6, 0.5, 0.0],
        "state_level_scale": [1.0, 0.5, 0.25, 0.0],
        "state_power_max_w": [300.0, 120.0, 60.0, 0.0],
        #                 ESTOP DISC LOCO CSFT CHRD CMD OCH OCS OTW OTC UVW UVC SHK TLS TLH MEAS PWR PRM INT CST
        "fault_target":     [3,    3,   3,   1,   2,   2,  3,  1,  1,  2,  1,  2,  3,  2,  3,  2,   3,  3,  3,  3],
        "fault_debounce_us": [0, 50000, 0,   0,   0,   0, 3000, 200000, 100000, 5000, 100000, 10000, 2000, 10000, 5000, 50000, 0, 0, 0, 0],
        "joint_type": per_joint([0] * n),
        "joint_level_max": per_joint([0] * n),
        "joint_level_rate": per_joint([0.0] * n),
        "joint_pos_min": per_joint(leg_min * 4),
        "joint_pos_max": per_joint(leg_max * 4),
        "joint_margin": per_joint([0.05] * n),
        "joint_vel_max": per_joint([6.0] * n),
        "joint_eff_max": per_joint([12.0] * n),
        "joint_cur_soft": per_joint([12.0] * n),
        "joint_cur_hard": per_joint([25.0] * n),
        "joint_temp_warn": per_joint([70.0] * n),
        "joint_temp_crit": per_joint([85.0] * n),
    }


def convert(typ, v, name):
    code, _, lo, hi = FMT[typ]
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        raise ToolError(f"{name} : nombre attendu, reçu {v!r}")
    if typ == "F32":
        return float(v)
    if int(v) != v or not (lo <= v <= hi):
        raise ToolError(f"{name} : entier hors de [{lo}, {hi}] : {v!r}")
    return int(v)


def pack_body(fields, values):
    known = {f[0] for f in fields}
    extra = [k for k in values if not k.startswith("_") and k not in known]
    if extra:
        raise ToolError("champ(s) inconnu(s) (faute de frappe ?) : " + ", ".join(extra))
    out = bytearray()
    for name, typ, count in fields:
        if name not in values:
            raise ToolError(f"champ manquant : {name}")
        code = FMT[typ][0]
        v = values[name]
        try:
            if count is None:
                out += struct.pack("<" + code, convert(typ, v, name))
            else:
                if not isinstance(v, list) or len(v) > count:
                    raise ToolError(f"{name} : liste de {count} valeurs au plus attendue")
                for x in list(v) + [0] * (count - len(v)):
                    out += struct.pack("<" + code, convert(typ, x, name))
        except (struct.error, OverflowError) as exc:
            raise ToolError(f"{name} : valeur non représentable ({exc})")
    return bytes(out)


def load_key(path):
    try:
        key = bytes.fromhex(open(path, encoding="utf-8").read().strip())
    except (OSError, ValueError) as exc:
        raise ToolError(f"clé illisible ({path}) : {exc}")
    if len(key) < 16:
        raise ToolError("clé trop courte (16 octets minimum)")
    return key


def decode(blob, fields):
    vals, off = {}, 0
    for name, typ, count in fields:
        code, size, _, _ = FMT[typ]
        n = count if count else 1
        items = []
        for _i in range(n):
            (x,) = struct.unpack_from("<" + code, blob, off)
            off += size
            items.append(float("%.7g" % x) if typ == "F32" else x)
        vals[name] = items if count else items[0]
    return vals


def cmd_genkey(a):
    flags = os.O_WRONLY | os.O_CREAT | (os.O_TRUNC if a.force else os.O_EXCL)
    try:
        fd = os.open(a.file, flags, 0o600)
    except FileExistsError:
        raise ToolError(f"{a.file} existe déjà (--force pour écraser) ; écraser une clé invalide les blocs déjà scellés")
    with os.fdopen(fd, "w") as fh:
        fh.write(secrets.token_bytes(32).hex() + "\n")
    os.chmod(a.file, 0o600)
    print(f"clé écrite dans {a.file} (droits 0600). Ne la versionnez jamais.", file=sys.stderr)


def cmd_template(_a):
    consts, _ = parse_def()
    print(json.dumps(default_profile(consts), indent=2, ensure_ascii=False))


def cmd_pack(a):
    _, fields = parse_def()
    with open(a.json, encoding="utf-8") as fh:
        values = json.load(fh)
    body = pack_body(fields, values)
    mac = hmac.new(load_key(a.key), body, hashlib.sha256).digest()
    with open(a.out, "wb") as fh:
        fh.write(body + mac)
    print(f"{a.out} : {len(body) + MAC_LEN} octets scellés (HMAC-SHA256)", file=sys.stderr)


def cmd_verify(a):
    _, fields = parse_def()
    blob = open(a.bin, "rb").read()
    if len(blob) != expected_size(fields):
        print(f"INVALIDE : taille {len(blob)} au lieu de {expected_size(fields)}", file=sys.stderr)
        return 1
    mac = hmac.new(load_key(a.key), blob[:-MAC_LEN], hashlib.sha256).digest()
    if not hmac.compare_digest(mac, blob[-MAC_LEN:]):
        print("INVALIDE : sceau HMAC incorrect (bloc falsifié ou mauvaise clé)", file=sys.stderr)
        return 1
    print("OK : sceau valide", file=sys.stderr)
    return 0


def cmd_show(a):
    _, fields = parse_def()
    blob = open(a.bin, "rb").read()
    if len(blob) != expected_size(fields):
        raise ToolError(f"taille {len(blob)} au lieu de {expected_size(fields)}")
    print(json.dumps(decode(blob, fields), indent=2))


def main(argv=None):
    ap = argparse.ArgumentParser(description="Paramètres de sécurité A3 (SEC-07)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("genkey"); s.add_argument("file"); s.add_argument("--force", action="store_true"); s.set_defaults(fn=cmd_genkey)
    s = sub.add_parser("template"); s.set_defaults(fn=cmd_template)
    s = sub.add_parser("pack"); s.add_argument("json"); s.add_argument("key"); s.add_argument("out"); s.set_defaults(fn=cmd_pack)
    s = sub.add_parser("verify"); s.add_argument("bin"); s.add_argument("key"); s.set_defaults(fn=cmd_verify)
    s = sub.add_parser("show"); s.add_argument("bin"); s.set_defaults(fn=cmd_show)
    a = ap.parse_args(argv)
    try:
        return a.fn(a) or 0
    except ToolError as exc:
        print("erreur : " + str(exc), file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
