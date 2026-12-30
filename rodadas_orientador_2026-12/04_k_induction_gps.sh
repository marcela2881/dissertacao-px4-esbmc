#!/usr/bin/env bash
# Comentario 44: tenta --k-induction do ESBMC no GPS de producao (79 bytes) e compara com a inducao manual.
# Uso:  bash rodadas_orientador_2026-12/04_k_induction_gps.sh     (LIMITE=900, padrao)   Tempo esperado: 1 a 30 min.
source "$(dirname "$0")/comum.sh"; cd "$RAIZ"; LIMITE=${LIMITE:-900}
D="$OUT/kind_gps"; mkdir -p "$D"; ambiente "$D/ambiente.txt"
cp verificacao_gps_2026-10/prod_common.h "$D/"
cat > "$D/test_gps_kind.cpp" <<'EOC'
// Mesmo laco do driver de producao (79 bytes), agora como laco infinito de chamadas, para o --k-induction do ESBMC.
// Base: dump.len = 0 (memset em initializeCommunicationDump). Invariante testado: dump.len < sizeof(dump.data).
#include <string.h>
#include "prod_common.h"
int main() {
    struct gps_dump_s dump;
    memset(&dump, 0, sizeof(dump));
    static uint8_t src[4096];
    while (1) {
        size_t len = nondet_size_t();
        ASSUME(len > 0 && len <= 4096);
        const uint8_t *data = src;
        loop_body(&data, &len, &dump, nondet_bool());
        assert(dump.len < sizeof(dump.data));
    }
    return 0;
}
EOC
roda "$D/kind_gps.log" "$LIMITE" "$D/test_gps_kind.cpp" --k-induction --max-k-step 10
veredito "$D/kind_gps.log" "k-induction GPS" | tee -a "$D/RESUMO.txt"
echo "Se der erro de compilacao (ex.: prod_common.h), envie o log mesmo assim. Pasta: rodadas_orientador_2026-12/logs/kind_gps"
