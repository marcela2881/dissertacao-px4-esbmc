#!/usr/bin/env bash
# Comentario 36: mede, nos harnesses da SEGUNDA campanha, quantas linhas coincidem com o PX4 (mesmo criterio da primeira).
# Uso:  bash rodadas_orientador_2026-12/03_fidelidade_segunda_campanha.sh ~/PX4-Autopilot
# O PX4 precisa estar no commit 8be2590c15 (cd ~/PX4-Autopilot && git checkout 8be2590c15). Tempo esperado: 1 a 3 min.
source "$(dirname "$0")/comum.sh"; cd "$RAIZ"
PX4="${1:?informe o caminho do PX4-Autopilot}"
echo "commit do PX4: $(git -C "$PX4" rev-parse --short=10 HEAD)"
T=$(mktemp -d)
for d in candidatos_extras_v5/candidatos/*/; do n=$(basename "$d"); [ -f "$d/harness.cpp" ] && { mkdir -p "$T/$n"; cp "$d/harness.cpp" "$T/$n/test_$n.cpp"; }; done
[ -f novo_achado_batmon/harness.cpp ] && { mkdir -p "$T/batmon"; cp novo_achado_batmon/harness.cpp "$T/batmon/test_batmon.cpp"; }
git show origin/claude/brave-euler-o09lja:saida/modulos/02_roboclaw/test_roboclaw.cpp > /tmp/rc.cpp 2>/dev/null && { mkdir -p "$T/roboclaw"; cp /tmp/rc.cpp "$T/roboclaw/test_roboclaw.cpp"; } || echo "AVISO: harness do RoboClaw nao encontrado (git fetch origin claude/brave-euler-o09lja)"
ls "$T"
D="$OUT/fidelidade"; mkdir -p "$D"
python3 contagem_linhas_extraidas_2026-11/contar_linhas_extraidas.py "$PX4" "$T" | tee "$D/contagem_segunda_campanha_$(date +%F).txt"
echo "Pronto. Envie o arquivo: rodadas_orientador_2026-12/logs/fidelidade/"
