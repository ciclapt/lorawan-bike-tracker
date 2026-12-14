#!/usr/bin/env bash
# Author: Eduardo S. Ferreira (ISEL), 2026
# =========================================================
# Exporta cada peca do tracker_case.scad para um STL separado
# =========================================================
#
# Utilizacao:
#   cd hardware/enclosure
#   bash exportar_pecas.sh
#
# Gera 4 ficheiros STL:
#   caixa.stl
#   tampa.stl
#   bracadeira_superior.stl
#   bracadeira_inferior.stl
#
# Cada um pronto para abrir no slicer (Cura, PrusaSlicer, etc.)
# =========================================================

set -euo pipefail

SCAD_FILE="tracker_case.scad"
PECAS=("caixa" "tampa" "bracadeira_superior" "bracadeira_inferior")

# Detecta o executavel do OpenSCAD (PATH, macOS, Linux)
if command -v openscad >/dev/null 2>&1; then
    OPENSCAD="openscad"
elif [ -x "/Applications/OpenSCAD.app/Contents/MacOS/OpenSCAD" ]; then
    OPENSCAD="/Applications/OpenSCAD.app/Contents/MacOS/OpenSCAD"
else
    echo "Erro: OpenSCAD nao encontrado."
    echo "Instalar a partir de https://openscad.org/downloads.html"
    exit 1
fi

# Verifica que o .scad existe
if [ ! -f "$SCAD_FILE" ]; then
    echo "Erro: $SCAD_FILE nao existe na pasta actual."
    echo "Corre o script a partir da pasta hardware/enclosure"
    exit 1
fi

echo "A usar: $OPENSCAD"
echo "A processar $SCAD_FILE"
echo ""

# Exporta cada peca
for peca in "${PECAS[@]}"; do
    echo "==> A gerar ${peca}.stl ..."
    "$OPENSCAD" \
        -o "${peca}.stl" \
        -D "peca=\"${peca}\"" \
        "$SCAD_FILE"
done

echo ""
echo "Pronto. Ficheiros gerados:"
ls -lh *.stl | awk '{printf "  %s  (%s)\n", $9, $5}'
