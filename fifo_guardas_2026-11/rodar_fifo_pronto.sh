#!/usr/bin/env bash
# Comentario 42: caminho "dado pronto" do FIFO (samples = _fifo_samples). 2 propriedades x 2 hipoteses x ESBMC.
# Uso (na raiz do repositorio):  SOLVER=z3 bash fifo_guardas_2026-11/rodar_fifo_pronto.sh      Tempo esperado: 1 a 10 min.
set -u; cd "$(dirname "$0")/.."
SOLVER=${SOLVER:-z3}; OUT=fifo_guardas_2026-11/logs_pronto; mkdir -p "$OUT"
{ date -u +%FT%TZ; hostname; esbmc --version | head -1; echo "solver: $SOLVER"; } > "$OUT/ambiente.txt" 2>&1
printf '%-14s %-6s | %s\n' hipotese prop ESBMC | tee "$OUT/MATRIZ.txt"
for d in "" "-DCFG_LIVRE"; do for p in 2 3; do
  nome=${d:-"fifo<=32"}; log="$OUT/$(echo "$nome" | tr -d '<=-')_prop$p.log"
  { echo "# comando: esbmc test_fifo_pronto.c $d -DPROP=$p --unwind 230 --overflow-check --default-solver $SOLVER"; } > "$log"
  timeout 900 esbmc fifo_guardas_2026-11/test_fifo_pronto.c $d -DPROP=$p --unwind 230 --overflow-check --default-solver $SOLVER >> "$log" 2>&1
  v=$(grep -aoE 'VERIFICATION (SUCCESSFUL|FAILED)' "$log" | tail -1)
  printf '%-14s %-6s | %s\n' "$nome" "prop$p" "${v:-SEM VEREDITO}" | tee -a "$OUT/MATRIZ.txt"
done; done
echo "Pronto. Envie: tar czf fifo_pronto.tgz fifo_guardas_2026-11/logs_pronto"
