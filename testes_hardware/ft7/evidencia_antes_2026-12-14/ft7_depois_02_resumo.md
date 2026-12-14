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
