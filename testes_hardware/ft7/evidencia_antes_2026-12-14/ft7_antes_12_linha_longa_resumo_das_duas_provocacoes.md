# ANTES (firmware 8be2590c15, driver sem a correcao): duas provocacoes com a linha longa
Horarios: Monitor do ESP32 = relogio do notebook (Manaus, UTC-4); log da Pixhawk (.ulg) = UTC.

| | 1a provocacao | 2a provocacao |
|---|---|---|
| 'l' enviado (Monitor) | 23:56:24.100 | 00:07:58.439 |
| consultas da placa antes | 957 (t=96s) | 897 (t=90s) |
| consultas da placa depois | 969, parado | 911, parado |
| bytes recebidos | 11484 -> 11628, parado | 10764 -> 10932, parado |
| silencio medido (ultima consulta ha) | ate 72,9 s (fim do log em 23:57:37, COM7 caiu) | ate 28,7 s (fim do trecho colado, 00:08:27) |
| 'l' repetido | 2o 'l' 23:56:28 sem efeito | nao repetido |
| reinicio da Pixhawk (boot, .ulg) | 03_58_45 UTC = 23:58:45 local | 04_09_17 UTC = 00:09:17 local |
| tempo do 'l' ate o boot | cerca de 141 s | cerca de 79 s |
| status da Pixhawk ENTRE o 'l' e o boot | nao capturado | nao capturado (colagem foi de rolagem antiga) |

Antes da 2a provocacao: ft7_technologies status = read 5107 events, 511484944us elapsed (00:07), driver ativo desde o boot das 23:58:45, sem reinicio.
Observacao anterior sem 'l': em 23:47:52 (ESP32 t=758s, linhas longas=0) as consultas tambem pararam em 3087 e a Pixhawk voltou depois com driver reiniciado.
Pendente: capturar o status da Pixhawk em ate 5 s depois do 'l'.

## 3a provocacao (00:16)
- 'l' enviado: 00:16:17.440. consultas 817 -> 834 e parou; bytes 9814 -> 10008, parado; ultima consulta ha ate 30,4 s (00:16:47).
- Monitor sem linhas de 00:16:47 a 00:17:43; ESP32 reiniciado (t=44s em 00:17:43, contadores zerados).
- 00:17:43: bytes recebidos=7 sem consulta completa; consultas voltam a subir em 00:17:49 (5, depois +20 a cada 2 s).
- Console (status): read 362 / elapsed 36254210us e read 414 / elapsed 41462934us -> driver com ~36 s de vida, ou seja,
  capturado DEPOIS de a Pixhawk reiniciar (por volta de 00:17:45), nao durante o silencio.
- Tempo do 'l' ate o reinicio estimado da Pixhawk: cerca de 89 s.

## Resumo das 3 provocacoes (lado do sensor/ESP32)
- 3 de 3: no instante do 'l' as consultas da Pixhawk param e nao voltam enquanto a Pixhawk nao reinicia.
- Estado da Pixhawk DURANTE o silencio: nao capturado (limitacao).
- Nao foi estabelecido se os reinicios foram espontaneos ou por religar o USB (pergunta pendente a autora).
