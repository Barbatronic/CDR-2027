#!/usr/bin/env bash
# Export officiel KiCad (Gerbers + perçages) de main-board-2027.
# Lancer depuis n'importe où :  bash export-fabrication.sh
set -euo pipefail
ici="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
pcb="$ici/../main-board-2027.kicad_pcb"
if command -v kicad-cli >/dev/null; then cli=(kicad-cli)
elif command -v flatpak >/dev/null && flatpak info org.kicad.KiCad >/dev/null 2>&1; then
  cli=(flatpak run --command=kicad-cli org.kicad.KiCad)
else echo "kicad-cli introuvable : KiCad est-il installé ?" >&2; exit 1; fi
sortie="$ici/gerbers-kicad"
mkdir -p "$sortie"
"${cli[@]}" pcb export gerbers --output "$sortie/" \
  --layers F.Cu,B.Cu,F.Paste,B.Paste,F.SilkS,B.SilkS,F.Mask,B.Mask,Edge.Cuts \
  --subtract-soldermask "$pcb"
"${cli[@]}" pcb export drill --output "$sortie/" --format excellon \
  --drill-origin absolute --excellon-units mm --excellon-separate-th "$pcb"
python3 - "$sortie" "$ici/main-board-2027-gerbers-KICAD.zip" <<'PY'
import sys, os, zipfile
src, dst = sys.argv[1:]
with zipfile.ZipFile(dst, "w", zipfile.ZIP_DEFLATED) as z:
    for n in sorted(os.listdir(src)):
        z.write(os.path.join(src, n), n)
print("Archive créée :", dst)
PY
