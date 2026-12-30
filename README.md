# Verificação Formal de Módulos Críticos do PX4 Autopilot usando ESBMC

Repositório de artefatos da dissertação de mestrado do Programa de Pós-Graduação em Engenharia
Elétrica (PPGEE) da Universidade Federal do Amazonas (UFAM), no âmbito do projeto SAGRES de
monitoramento ambiental na Amazônia.

**Autora:** Marcela Alves Rodrigues
**Orientador:** Prof. Dr. Lucas Carvalho Cordeiro (University of Manchester / UFAM)
**Coorientador:** Prof. Dr. José Reginaldo Hughes de Carvalho (UFAM)

**DOI de todas as versões (Zenodo):** [10.5281/zenodo.21401958](https://doi.org/10.5281/zenodo.21401958)

**Versão desta dissertação (v2.0-dissertacao):** [10.5281/zenodo.25781664](https://doi.org/10.5281/zenodo.25781664)

## O que é

Metodologia de verificação formal de módulos do firmware PX4 com *Bounded Model Checking*
(ESBMC e CBMC), sobre o *commit* `8be2590c15` do ramo `main` do PX4. Duas campanhas:

1. **Primeira campanha:** 12 módulos (GPS uBlox, IMU BMI088, MAVLink, Expo RC, Battery Monitor,
   PWM Output, RC Update, Navigator/Mission, EKF2 Covariance, Magnetômetro, Barômetro, VTOL).
   Dois com contraexemplo (GPS e IMU BMI088) e dez sem violação até o limite de desenrolamento
   usado. Um contraexemplo do BMI088 foi refutado no *replay* (falso positivo de modelagem).
2. **Segunda campanha:** dez módulos complementares. Sete defeitos foram reproduzidos:
   RoboClaw, `batmon`, `sumd`, MicroStrain, `externalChecks`, `ft7_technologies` e `IridiumSBD`.
   Em três deles (`externalChecks`, `ft7`, `IridiumSBD`), a correção do projeto já existia antes
   da execução. Até 29/12/2026, nenhum dos achados novos havia sido confirmado pelos
   mantenedores do PX4.

> **Nota metodológica.** Um contraexemplo estabelece alcançabilidade *no modelo*; ele só vira
> defeito de produção depois do *replay* contra o código real e da revisão por terceiros.
> A dissertação descreve a triagem de cada caso, as limitações dos *harnesses* e o que não foi
> verificado.

## Reprodução rápida (cerca de 10 minutos)

Requisitos: Ubuntu 24.04, ESBMC (a pesquisa usou a 8.1.0 com Boolector; sem a opção de solver, o ESBMC usa o que tiver, e o veredito é o mesmo) e, para o segundo veredito, CBMC e `g++`.
O [`REPRODUCAO.md`](REPRODUCAO.md) traz a instalação. Os vereditos abaixo devem coincidir; os
tempos dependem da máquina.

**1. Primeira campanha — Expo RC** (esperado: `VERIFICATION SUCCESSFUL`, de 5 a 10 s):

```bash
git clone https://github.com/marcela2881/dissertacao-px4-esbmc && cd dissertacao-px4-esbmc
esbmc resultados/Expo_RC/test_expo_mathlib.cpp --unwind 10 --no-unwinding-assertions \
      --overflow-check --timeout 120s | grep VERIFICATION
```

**2. Segunda campanha — oito candidatos, um comando** (cria `RESUMO.md` com o esperado e o obtido;
código de saída 0 = tudo como esperado):

```bash
cd candidatos_extras_v5 && SEM_PX4=1 ./rodar_tudo.sh && cat resultados_*/RESUMO.md
```

**3. Opcional — laço do GPS por *k*-indução** (ESBMC 8.5.0; esperado: `VERIFICATION SUCCESSFUL`):

```bash
SOLVER=boolector bash rodadas_orientador_2026-12/04_k_induction_gps.sh
cat rodadas_orientador_2026-12/logs/kind_gps/RESUMO.txt
```

## Estrutura

| Pasta | Conteúdo |
|---|---|
| `resultados/` | *Harnesses* e logs da primeira campanha, por módulo |
| `medianas_logs/`, `reexecucoes_2026-10-09/`, `validacao_esbmc_8.1/` | Tempos (mediana de 3 execuções) e reexecuções |
| `cbmc/`, `cbmc_dez_harnesses_2026-11/` | Verificação cruzada com o CBMC |
| `candidatos_extras_v5/`, `verificacao_candidatos_extras_2026-10/` | Segunda campanha: *harnesses* e *replays* |
| `novo_achado_batmon/`, `roboclaw_uninit_2026-11/` | `batmon` e RoboClaw |
| `evidencia_segunda_campanha_2026-11/` | Teste unitário e inspeção da segunda campanha |
| `validacao_gps_hardware_2026-10/`, `testes_hardware/` | Ensaios em bancada (Pixhawk 6X-RT) |
| `fifo_guardas_2026-11/` | Guardas do FIFO do BMI088 e caminho de dado pronto (`_fifo_samples`) |
| `baseline_cppcheck_2026-11/`, `triagem_cppcheck_2026-12/` | cppcheck e triagem dos alertas |
| `verificacao_gps_2026-10/` | GPS: prova indutiva do invariante e variantes |
| `rodadas_orientador_2026-12/` | Rodadas pedidas pelo orientador (faixas do RC Update, GPS com 79 bytes, *k*-indução, fidelidade, cppcheck) |
| `ci_workflow_2026-12/` | *Workflow* de integração contínua corrigido (prova de conceito, ainda não executado) |
| `documentos_dissertacao/` | Fontes LaTeX da dissertação e documentos de conferência |
| `LOGS.md` | Mapa de onde está o log de cada resultado |

## Licença

Os artefatos (*harnesses* e logs) estão sob licença MIT, para fins acadêmicos e de
reprodutibilidade. PX4 Autopilot (BSD-3-Clause) e ESBMC (Apache-2.0) seguem suas próprias licenças.

## Contato

Marcela Alves Rodrigues — [@marcela2881](https://github.com/marcela2881)
