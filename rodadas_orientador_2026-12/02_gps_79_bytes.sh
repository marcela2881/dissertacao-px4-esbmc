#!/usr/bin/env bash
# Comentario 34: GPS com a capacidade REAL do PX4 (79 bytes, em vez de 200) e k=90 (cobre a copia).
# Roda cada teste do harness separadamente, COM as asserções de desenrolamento ligadas (se k nao bastar, o log mostra).
# Uso:  bash rodadas_orientador_2026-12/02_gps_79_bytes.sh      (LIMITE=900 por teste, padrao)
# Tempo esperado: de minutos a ~1h15 no pior caso (5 testes x 900 s); com 200 bytes e k=211 a memoria acabou.
source "$(dirname "$0")/comum.sh"; cd "$RAIZ"; LIMITE=${LIMITE:-900}
D="$OUT/gps79"; mkdir -p "$D"; ambiente "$D/ambiente.txt"
SRC=resultados/GPS/test_gps_driver.cpp
sed -E 's/#define GPS_DUMP_DATA_SIZE 200/#define GPS_DUMP_DATA_SIZE 79/' "$SRC" > "$D/test_gps_79.cpp"
cmp -s "$SRC" "$D/test_gps_79.cpp" && { echo "ERRO: o #define nao foi encontrado"; exit 1; }
for k in ${TESTES:-0 1 2 3 4}; do
  f="$D/test_gps_79_t$k.cpp"
  sed -E "s/int +test_choice *= *nondet_int\(\);/int test_choice = $k;/" "$D/test_gps_79.cpp" > "$f"
  cmp -s "$f" "$D/test_gps_79.cpp" && echo "AVISO: nao consegui fixar test_choice no teste $k (veja o nome da variavel em $SRC)"
  roda "$D/gps79_teste$k.log" "$LIMITE" "$f" --unwind 90 --overflow-check
  veredito "$D/gps79_teste$k.log" "GPS 79 bytes, teste $k, k=90" | tee -a "$D/RESUMO.txt"
done
echo "Pronto. Envie:  tar czf gps79.tgz rodadas_orientador_2026-12/logs/gps79"
