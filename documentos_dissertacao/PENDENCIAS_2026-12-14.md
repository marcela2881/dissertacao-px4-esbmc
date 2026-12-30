# Pendências em 14/12/2026

Base: a lista de 23/11 (`PENDENCIAS_2026-11-23.md`) e o que ficou aberto em 25/11. Desde 25/11 a autora não resolveu nenhum item (só apresentou o artigo no SBESC).

## Hoje, em ordem
| # | Item | Quem | Tempo |
|---|---|---|---|
| 1 | FT7 antes e depois da correção (PR 28600), com o emulador no ESP32; guia em `testes_hardware/ft7/GUIA_ft7_passo_a_passo_2026-11.md`. A autora tem o cabo USB de dados. O orientador aprovou o ensaio. | Autora (bancada) | **FEITO 14/12** |
| 2 | Conferir no GitHub: PR 27576 (data do fechamento), issues 26865 e 26866, PR 27575, e o workflow de CI no fork | Autora | 30 min |
| 3 | Escrever a seção do FT7 na dissertação só com o que vier das capturas; atualizar evidência, LOGS.md e matriz | Assistente | **FEITO 14/12** (7-resultados.tex, subseção da Frente A) |
| 4 | Zenodo: nova versão depois do último commit dos harnesses; DOI nos três lugares | Autora (assistente prepara o texto) | 20 min |
| 5 | Lattes: IARTES (2025 – out/2026), fim das bolsas (31/10/2026), SAGRES (31/10/2024) | Autora | 15 min |
| 6 | Mensagem ao orientador com as decisões pendentes (abaixo) | Assistente rascunha; autora envia | 15 min |

## Dependem de terceiros (não fecham hoje)
- Orientador: limite de páginas (corpo 104 contra o total), aprovação da taxonomia, se a validação do GPS de outubro conta como uma das duas em hardware.
- Postar nas issues do PX4: só depois da revisão dele; quem posta é a autora.
- Folha de aprovação (nomes dos examinadores), ficha catalográfica, texto do SAGRES.

## Opcionais
- FT7 com o sensor real (antes confirmar no datasheet que a saída é UART 3,3 V; senão, conversor de nível).
- GPS no sentido GPS para a placa; RoboClaw no `main` refatorado (PR 29473).
- GPS com Boolector (ESBMC 8.5); mesma janela de entrada no GPS entre ESBMC e CBMC.

## Dos 49 pedidos
Conferir os 10 marcados como da autora em `MATRIZ_ATENDIMENTO_2026-11-23.md` e os 14 marcadores não localizados.
