# Funcoes comuns (carregado pelos outros scripts). Nao rode este arquivo.
set -u
RAIZ="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="$RAIZ/rodadas_orientador_2026-12/logs"; mkdir -p "$OUT"
SOLVER=${SOLVER:-}
if [ -z "$SOLVER" ]; then   # Boolector se existir; senao Z3 (o ESBMC 8.2.0 da WSL usa Z3)
  T=$(mktemp -d); printf '#include <assert.h>\nint nondet_int(void);\nint main(){int x=nondet_int();assert(x!=5);return 0;}\n' > "$T/p.c"
  if esbmc "$T/p.c" --default-solver boolector 2>&1 | grep -q 'has not been built'; then SOLVER=z3; else SOLVER=boolector; fi
fi
ambiente() {  # ambiente <arquivo>
  { echo "data: $(date -u +%FT%TZ)"; echo "host: $(hostname)"; lscpu | grep -E 'Model name|^CPU\(s\)'; free -h | sed -n 1,2p
    esbmc --version | head -1; echo "solver: $SOLVER"; } > "$1" 2>&1; }
roda() {  # roda <log> <limite_s> <args do esbmc...>   (log com cabecalho, comando e tempo de parede)
  local lg=$1 lim=$2; shift 2
  { echo "# data: $(date -u +%FT%TZ)  host: $(hostname)"; echo "# versao: $(esbmc --version | head -1)"
    echo "# comando: esbmc $* --default-solver $SOLVER --timeout ${lim}s"; } > "$lg"
  local t0; t0=$(date +%s)
  timeout $((lim + 120)) esbmc "$@" --default-solver "$SOLVER" --timeout "${lim}s" >> "$lg" 2>&1
  echo "# exit: $?   tempo_de_parede: $(( $(date +%s) - t0 ))s" >> "$lg"
}
veredito() {  # veredito <log> <rotulo>
  local v p t; v=$(grep -aoE 'VERIFICATION [A-Z]+' "$1" | tail -1)
  p=$(grep -a -A2 'Violated property' "$1" | sed -n 3p | sed 's/^ *//'); t=$(grep -a '^# exit' "$1" | sed 's/# //')
  printf '%s | %s | %s | %s\n' "$2" "${v:-SEM VEREDITO}" "$p" "$t"; }
