#!/usr/bin/env bash
# Comentario 39: roda cppcheck (e clang-tidy, se instalado) no codigo REAL dos modulos da segunda campanha, onde ha defeitos conhecidos.
# Uso:  bash rodadas_orientador_2026-12/05_cppcheck_clangtidy_segunda.sh ~/PX4-Autopilot    (commit 8be2590c15)
# Tempo esperado: 5 a 20 min. Instalar, se faltar:  sudo apt install -y cppcheck clang-tidy
source "$(dirname "$0")/comum.sh"; cd "$RAIZ"
PX4="${1:?informe o caminho do PX4-Autopilot}"; D="$OUT/estatica_segunda"; mkdir -p "$D"
{ date -u +%FT%TZ; echo "px4: $(git -C "$PX4" rev-parse --short=10 HEAD)"; cppcheck --version; clang-tidy --version 2>&1 | head -2; } > "$D/ambiente.txt"
ARQ='Roboclaw.cpp|batmon.cpp|sumd.cpp|MicroStrain.cpp|externalChecks.cpp|ft7_technologies.cpp|IridiumSBD.cpp|bst.cpp|logger.cpp|Common.cpp'
FLAGS="--enable=warning,performance,portability --inconclusive --inline-suppr --suppress=missingInclude --suppress=missingIncludeSystem -q --max-configs=2 --template={file}:{line}:{severity}:{id}:{message}"
for a in $(echo "$ARQ" | tr '|' ' '); do
  for f in $(find "$PX4/src" -name "$a" -not -path '*/test*' | head -3); do
    n=$(echo "$f" | sed "s#$PX4/src/##; s#/#_#g")
    echo "# $f" > "$D/cppcheck_$n.txt"; timeout 600 cppcheck $FLAGS "$f" >> "$D/cppcheck_$n.txt" 2>&1
    c=$(grep -c ':\(error\|warning\|performance\|portability\):' "$D/cppcheck_$n.txt")
    printf 'cppcheck | %s | achados=%s\n' "${f#$PX4/src/}" "$c" | tee -a "$D/RESUMO.txt"
    if command -v clang-tidy >/dev/null; then
      timeout 600 clang-tidy "$f" --quiet -checks='-*,clang-analyzer-*,bugprone-*' -- -std=c++17 -I"$PX4/src" -I"$PX4/src/include" -I"$PX4/platforms/common/include" -I"$(dirname "$f")" > "$D/clangtidy_$n.txt" 2>&1
      printf 'clang-tidy | %s | avisos=%s\n' "${f#$PX4/src/}" "$(grep -c 'warning:' "$D/clangtidy_$n.txt")" | tee -a "$D/RESUMO.txt"
    fi
  done
done
echo "Pronto. Envie:  tar czf estatica.tgz rodadas_orientador_2026-12/logs/estatica_segunda"
