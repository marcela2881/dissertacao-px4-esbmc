#!/usr/bin/env bash
# Roda tudo em sequencia (cerca de 1 a 2,5 horas). Uso: bash rodadas_orientador_2026-12/rodar_tudo.sh ~/PX4-Autopilot
PX4="${1:?informe o caminho do PX4-Autopilot}"; cd "$(dirname "$0")/.."
bash rodadas_orientador_2026-12/01_rc_update_faixas_reais.sh
bash rodadas_orientador_2026-12/04_k_induction_gps.sh
bash rodadas_orientador_2026-12/03_fidelidade_segunda_campanha.sh "$PX4"
bash rodadas_orientador_2026-12/05_cppcheck_clangtidy_segunda.sh "$PX4"
bash rodadas_orientador_2026-12/02_gps_79_bytes.sh
cd rodadas_orientador_2026-12 && tar czf ../rodadas_orientador_2026-12.tgz logs && echo "Envie: rodadas_orientador_2026-12.tgz"
