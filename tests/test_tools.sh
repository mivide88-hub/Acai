#!/bin/sh
# Tests de l'outillage de paramètres (SEC-07) : disposition Python <-> C, sceau, falsification, validation.
# Nécessite build/sv_params_check (make test-tools).
B=build; T=$B/tooltest; CHK=$B/sv_params_check; PT="python3 tools/params_tool.py"
rm -rf "$T"; mkdir -p "$T"; fail=0
ok() { echo "PASS $1"; }
ko() { echo "FAIL $1"; fail=1; }
expect_ok() { d=$1; shift; if "$@" >"$T/out.txt" 2>&1; then ok "$d"; else ko "$d"; sed 's/^/    /' "$T/out.txt"; fi; }
expect_fail() { d=$1; shift; if "$@" >"$T/out.txt" 2>&1; then ko "$d (devait echouer)"; else ok "$d"; fi; }

expect_ok "genkey cree une cle" $PT genkey "$T/k.key"
[ "$(wc -c < "$T/k.key" | tr -d ' ')" = 65 ] && ok "cle de 32 octets en hexadecimal" || ko "taille de cle"
[ "$(stat -c %a "$T/k.key" 2>/dev/null || stat -f %Lp "$T/k.key")" = 600 ] && ok "cle en droits 0600" || ko "droits de la cle"
expect_fail "genkey refuse d'ecraser une cle existante" $PT genkey "$T/k.key"
$PT genkey "$T/k2.key" 2>/dev/null
$PT template > "$T/p.json"
expect_ok "pack produit un bloc scelle" $PT pack "$T/p.json" "$T/k.key" "$T/p.bin"
expect_ok "verify accepte le bloc" $PT verify "$T/p.bin" "$T/k.key"
expect_fail "verify refuse une autre cle" $PT verify "$T/p.bin" "$T/k2.key"
expect_ok "le firmware C accepte le bloc Python (meme disposition)" $CHK "$T/p.bin" "$T/k.key"
grep -q "n_joints=12" "$T/out.txt" && ok "le firmware lit n_joints=12" || ko "n_joints lu par le firmware"
expect_ok "show decode le bloc" $PT show "$T/p.bin"
grep -q '"n_joints": 12' "$T/out.txt" && ok "show restitue n_joints" || ko "show n_joints"

python3 - "$T/p.bin" "$T/t.bin" <<'PY'
import sys
b = bytearray(open(sys.argv[1], 'rb').read()); b[200] ^= 1
open(sys.argv[2], 'wb').write(b)
PY
expect_fail "verify detecte un octet falsifie" $PT verify "$T/t.bin" "$T/k.key"
$CHK "$T/t.bin" "$T/k.key" > "$T/out.txt"; rc=$?
{ [ $rc -eq 1 ] && grep -q "statut=2" "$T/out.txt"; } && ok "le firmware refuse le bloc falsifie (sceau)" || ko "firmware sur bloc falsifie"

python3 - "$T/p.json" "$T" <<'PY'
import json, sys
j = json.load(open(sys.argv[1])); t = sys.argv[2]
a = dict(j); a["loco_timout_us"] = 1; json.dump(a, open(t + "/typo.json", "w"))
b = dict(j); del b["cog_soft_us"]; json.dump(b, open(t + "/missing.json", "w"))
c = dict(j); c["fault_target"] = [300] + j["fault_target"][1:]; json.dump(c, open(t + "/range.json", "w"))
d = dict(j); d["loco_timeout_us"] = 60000; json.dump(d, open(t + "/semantic.json", "w"))
PY
expect_fail "pack refuse un champ inconnu (faute de frappe)" $PT pack "$T/typo.json" "$T/k.key" "$T/x.bin"
expect_fail "pack refuse un champ manquant" $PT pack "$T/missing.json" "$T/k.key" "$T/x.bin"
expect_fail "pack refuse un entier hors plage" $PT pack "$T/range.json" "$T/k.key" "$T/x.bin"
expect_ok "pack accepte un bloc semantiquement faux (l'outil ne valide pas le metier)" $PT pack "$T/semantic.json" "$T/k.key" "$T/s.bin"
$CHK "$T/s.bin" "$T/k.key" > "$T/out.txt"; rc=$?
{ [ $rc -eq 1 ] && grep -q "loco_timeout_us" "$T/out.txt"; } && ok "le firmware refuse loco_timeout_us > 50 ms (SEC-04)" || ko "firmware sur loco_timeout_us"

# ---- boîte noire : image produite par le vrai code C, décodée par l'outil Python (CRC zlib : oracle indépendant) ----
$B/bb_image_gen "$T/nv.bin" > "$T/gen.txt"
exp_count=$(sed -n 's/.*count=\([0-9]*\).*/\1/p' "$T/gen.txt"); exp_first=$(sed -n 's/.*first_t=\([0-9]*\).*/\1/p' "$T/gen.txt"); exp_last=$(sed -n 's/.*last_t=\([0-9]*\).*/\1/p' "$T/gen.txt")
expect_ok "bbx_decode lit l'image (2 emplacements, CRC verifie)" python3 tools/bbx_decode.py "$T/nv.bin" --csv "$T/bb.csv"
grep -q "retenue : emplacement 1 (seq 2)" "$T/out.txt" && ok "retient la sauvegarde la plus recente (emplacement 1, seq 2)" || ko "choix de la sauvegarde"
[ "$(wc -l < "$T/bb.csv" | tr -d ' ')" = "$((exp_count + 1))" ] && ok "CSV : $exp_count enregistrements + en-tete" || ko "nombre de lignes du CSV"
[ "$(sed -n 2p "$T/bb.csv" | cut -d, -f1)" = "$exp_first" ] && [ "$(tail -n 1 "$T/bb.csv" | cut -d, -f1)" = "$exp_last" ] && ok "CSV : premier et dernier instants conformes (60 s avant, 2 s apres)" || ko "bornes temporelles du CSV"
[ "$(tail -n 1 "$T/bb.csv" | cut -d, -f3)" = "3" ] && ok "CSV : dernier etat = ARRET DE PROTECTION" || ko "etat final du CSV"
python3 - "$T/nv.bin" "$T/nv_bad.bin" <<'PY'
import sys
b = bytearray(open(sys.argv[1], 'rb').read()); slot = 32 + 3500 * 40 + 8
b[slot + 32 + 40 * 1000 + 13] ^= 0x01          # un bit retourne dans un enregistrement de l'emplacement 1
open(sys.argv[2], 'wb').write(b)
PY
expect_ok "bbx_decode survit a un emplacement corrompu" python3 tools/bbx_decode.py "$T/nv_bad.bin"
{ grep -q "emplacement 1 : CRC INVALIDE" "$T/out.txt" && grep -q "retenue : emplacement 0 (seq 1)" "$T/out.txt"; } && ok "emplacement corrompu detecte, repli sur la sauvegarde precedente" || ko "repli sur l'emplacement precedent"
python3 - "$T/nv.bin" "$T/nv_cut.bin" <<'PY'
import sys
b = bytearray(open(sys.argv[1], 'rb').read()); slot = 32 + 3500 * 40 + 8
end = slot + 32 + 3100 * 40
b[end:end + 8] = b'\xff' * 8                    # marque de fin absente : ecriture interrompue
open(sys.argv[2], 'wb').write(b)
PY
python3 tools/bbx_decode.py "$T/nv_cut.bin" > "$T/out.txt" 2>&1
{ grep -q "pas de marque de fin" "$T/out.txt" && grep -q "retenue : emplacement 0" "$T/out.txt"; } && ok "ecriture interrompue detectee (pas de marque de fin), emplacement precedent retenu" || ko "ecriture interrompue"
exit $fail
