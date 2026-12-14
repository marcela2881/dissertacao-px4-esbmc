#!/usr/bin/env bash
# reteste_logger_8524.sh — reteste do logger com um ESBMC que contem a correcao
# do modelo de snprintf (esbmc/esbmc PR #8563, issue #8524).
#
# Uso (no WSL, dentro de candidatos_extras_v5/):
#   ESBMC=/caminho/do/esbmc_novo ./reteste_logger_8524.sh
# Se ESBMC nao for definido, usa o "esbmc" do PATH.
#
# Grava tudo em ./reteste_logger_<data>/ (um log por comando + RESUMO.txt).
# Nao altera nada do repositorio alem dessa pasta de saida.

set -uo pipefail
AQUI="$(cd "$(dirname "$0")" && pwd)"
ESBMC="${ESBMC:-esbmc}"
CBMC="${CBMC:-cbmc}"
OUT="$AQUI/reteste_logger_$(date +%Y%m%d_%H%M)"
D="$AQUI/candidatos/5_logger"
mkdir -p "$OUT"

{
  echo "data: $(date -Is)"
  echo "maquina: $(uname -a)"
  echo "esbmc: $(command -v "$ESBMC")"
  "$ESBMC" --version 2>&1 | head -2
  command -v "$CBMC" >/dev/null && { echo "cbmc: $("$CBMC" --version 2>&1 | head -1)"; }
} | tee "$OUT/versoes.txt"

roda() { # <nome> -- comando...
  local nome="$1"; shift; shift
  echo "== $nome: $*" | tee -a "$OUT/RESUMO.txt"
  ( cd "$D" && { echo "# $*"; date -Is; "$@"; echo "# codigo de saida: $?"; date -Is; } ) > "$OUT/$nome.txt" 2>&1
  tail -n 3 "$OUT/$nome.txt" | tee -a "$OUT/RESUMO.txt"
  echo | tee -a "$OUT/RESUMO.txt"
}

roda esbmc            -- "$ESBMC" harness.cpp --incremental-bmc --max-k-step 320 --overflow-check --timeout 600 --quiet
roda esbmc_key_len    -- "$ESBMC" harness.cpp -DMODELO_KEY_LEN_NONDET --unwind 10 --multi-property --overflow-check
roda esbmc_sondagem   -- "$ESBMC" sondagem_snprintf.c
command -v "$CBMC" >/dev/null && roda cbmc_sondagem -- "$CBMC" sondagem_snprintf.c --unwind 12
( cd "$D" && cc -x c sondagem_snprintf.c -o "$OUT/sondagem_libc" 2>/dev/null && "$OUT/sondagem_libc" ) > "$OUT/sondagem_libc.txt" 2>&1
echo "sondagem com a libc real (deve imprimir 10): $(cat "$OUT/sondagem_libc.txt")" | tee -a "$OUT/RESUMO.txt"
echo "Pronto. Resultados em: $OUT"
