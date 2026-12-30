# DEPOIS (firmware com a correcao do PR 28600, md5 9ec572043d9d4263710aa15dffa2a2b0)
Mesmo emulador (ESP32), mesmos 3 fios, mesma Pixhawk 6X RT, mesma linha longa de 48 bytes enviada pelo Monitor ('l').

| | 1a linha longa | 2a linha longa |
|---|---|---|
| 'l' enviado | 00:32:12.032 | 00:32:23.814 |
| consultas antes / depois | 1737 -> 1756 (e segue: 1776, 1796, ...) | 1856 -> 1876 (e segue: 1896, 1916) |
| bytes recebidos | continuam subindo (+240 a cada 2 s = 12 B por consulta) | idem |
| ultima consulta ha | 0,1 s | 0,0 s |
| consultas pararam? | NAO | NAO |
| Pixhawk reiniciou? | nao (status: elapsed 163,8 s crescendo desde 74,8 s) | - |

Antes da linha longa: status read 747 events (elapsed 74,8 s); depois: read 1636 events (elapsed 163,8 s); com_err: 0 events.
Observacao: o dmesg ainda mostra "Build datetime: Nov 1 2026 20:42:17" e o mesmo git-hash 8be2590c15; a compilacao foi incremental
(so ft7_technologies.cpp.obj foi refeito). A diferenca de comportamento (consultas continuam) e o que distingue o firmware.

# Comparacao ANTES x DEPOIS (lado do sensor/ESP32)
- ANTES (3 provocacoes: 23:56:24, 00:07:58, 00:16:17): consultas da Pixhawk param no instante do 'l' e so voltam depois de reinicio.
- DEPOIS (2 provocacoes: 00:32:12, 00:32:23): consultas continuam a 20 por 2 s; nenhuma parada.
Limitacoes: estado da Pixhawk durante o silencio do ANTES nao capturado; n pequeno (3 vs 2); um unico emulador/linha.

# DEPOIS: console da Pixhawk (boot 04:28:50 UTC = 00:28:50 local; 'l' em 00:32:12 e 00:32:23)
| status (elapsed) | hora local aprox. | read | observacao |
|---|---|---|---|
| 74,8 s | 00:30:05 | 747 | antes do 'l' |
| 163,8 s | 00:31:34 | 1636 | antes do 'l' |
| 257,7 s | 00:33:08 | 2573 | DEPOIS dos dois 'l': segue a 10 leituras/s |
| 335,0 s | 00:34:25 | 3345 | idem |
| 353,6 s | 00:34:44 | 3531 | idem; com_err: 0 events em todos |

listener (00:33:08): speed 12.30000, direction -1.57080, status 0, dado com 0,005442 s.
work_queue, linha ft7_technologies: 10912,7 Hz / 92 us (elapsed 257,7 s, ~45 s depois do 2o 'l');
20,0 Hz / 50007 us (elapsed 335,0 s); 20,0 Hz / 50057 us (elapsed 353,6 s). No ANTES normal: 20,0 Hz / 50 ms.
Leitura isolada de ~10,9 kHz nao se repetiu; nao ha work_queue anterior ao 'l' neste boot. Nao interpretado.

# DEPOIS: Monitor completo (ft7_depois_01c): cinco linhas longas, nenhuma parada
'l' (linhas longas=1..5) em 00:32:12, 00:32:23, 00:36:46, 00:37:21, 00:37:28.
Em todas as cinco as consultas continuaram (cerca de 20 por 2 s) e bytes recebidos continuou subindo (12 B por consulta).
Log completo ate t=702 s (00:40:59), 345 linhas, 6983 consultas, linhas longas=5 no final; nenhuma parada. Variacoes de +-1 a +2 consultas por 2 s ocorrem (ex.: +18 em 3 janelas apos o t=466 s). Unica queda grande: t=466-468 s (00:37:03-00:37:05), +16 e +6 consultas em 2 s (normal +20), retomada normal em t=470 s (+19);
ocorreu ~17 s depois do 3o 'l' e ~18 s antes do 4o; causa nao investigada.
Total medido no DEPOIS: 5 de 5 sem parada. Total no ANTES: 3 de 3 com parada ate o reinicio.
