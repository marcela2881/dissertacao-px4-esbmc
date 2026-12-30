#!/usr/bin/env bash
# Comentario 25: reexecuta o RC Update com as faixas REAIS do PX4 (src/modules/rc_update/params.yaml,
# commit 8be2590c15): MIN 800-1500, TRIM 800-2200, MAX 1500-2200. O harness antigo usa 800-1200, 1400-1600, 1800-2200.
# Uso (na raiz do repositorio):  bash rodadas_orientador_2026-12/01_rc_update_faixas_reais.sh
# Limite por execucao: LIMITE=900 (padrao).  Tempo esperado: ~1 a 15 min.
source "$(dirname "$0")/comum.sh"; cd "$RAIZ"; LIMITE=${LIMITE:-900}
D="$OUT/rc_update"; mkdir -p "$D"; ambiente "$D/ambiente.txt"
SRC=resultados/RC_Update/test_rc_update.cpp
sed -E 's/min +>= 800\.0f +&& min +<= 1200\.0f/min >= 800.0f \&\& min <= 1500.0f/; s/trim >= 1400\.0f && trim <= 1600\.0f/trim >= 800.0f \&\& trim <= 2200.0f/; s/max +>= 1800\.0f && max +<= 2200\.0f/max >= 1500.0f \&\& max <= 2200.0f/' "$SRC" > "$D/test_rc_update_faixas_reais.cpp"
diff "$SRC" "$D/test_rc_update_faixas_reais.cpp" > "$D/diff_faixas.txt"; cat "$D/diff_faixas.txt"
[ -s "$D/diff_faixas.txt" ] || { echo "ERRO: nenhuma faixa foi alterada (o padrao do sed nao casou). Me envie a saida."; exit 1; }
FLAGS="--unwind 10 --no-unwinding-assertions --overflow-check"
roda "$D/rc_update_original.log" "$LIMITE" "$SRC" $FLAGS;                           veredito "$D/rc_update_original.log" "faixas antigas" | tee -a "$D/RESUMO.txt"
roda "$D/rc_update_faixas_reais.log" "$LIMITE" "$D/test_rc_update_faixas_reais.cpp" $FLAGS; veredito "$D/rc_update_faixas_reais.log" "faixas reais"  | tee -a "$D/RESUMO.txt"
echo "Pronto. Envie a pasta:  tar czf rc_update.tgz rodadas_orientador_2026-12/logs/rc_update"
