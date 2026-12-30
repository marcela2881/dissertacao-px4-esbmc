# Roteiro para quem vai reproduzir um veredito (cerca de 1 hora)

**Objetivo.** Conferir se uma pessoa que não participou da pesquisa consegue refazer um veredito de
cada campanha **seguindo só o `README.md`**. Quem está testando é o *método de reprodução*, não você:
se algo travar, isso é um resultado útil. **Anote onde travou, sem pedir ajuda à autora.**

## Antes de começar
- Computador com Linux (Ubuntu 24.04) ou Windows com WSL (Ubuntu 24.04).
- Internet e cerca de 5 GB livres.
- Um relógio (para anotar quanto tempo cada etapa levou).

## Passo a passo
1. Abra o repositório: https://github.com/marcela2881/dissertacao-px4-esbmc e leia o `README.md`.
2. Instale as ferramentas, seguindo o `REPRODUCAO.md` (ESBMC 8.1.0). Para o segundo veredito, instale também
   `cbmc` e `g++`:
   ```bash
   sudo apt update && sudo apt install -y cbmc g++ git wget
   ```
3. Faça o veredito **1** do README (Expo RC). Anote o resultado: `SUCCESSFUL` ou `FAILED`.
4. Faça o veredito **2** do README (oito candidatos). Abra o `RESUMO.md` que ele gera e anote
   quantas linhas estão "como esperado" e quantas diferem.
5. Preencha o quadro abaixo e devolva para a autora.

## O que devolver (copie e preencha)

| Item | Resposta |
|---|---|
| Nome e data | |
| Computador e sistema (ex.: Windows 11 + WSL Ubuntu 24.04) | |
| Versão do ESBMC (`esbmc --version`) | |
| Veredito 1 (Expo RC): resultado e tempo | |
| O resultado foi o esperado pelo README? (sim/não) | |
| Veredito 2 (oito candidatos): quantos "como esperado" / quantos diferentes | |
| Tempo total gasto, do início ao fim | |
| Onde travou ou ficou em dúvida (cole a mensagem de erro) | |
| O README foi suficiente sozinho? (sim/não, e o que faltou) | |

## Se o resultado for diferente do esperado
- **Tempos diferentes:** normal. Só o veredito (`SUCCESSFUL`/`FAILED`) precisa coincidir.
- **O ESBMC não tem o Boolector:** troque `--default-solver boolector` por `--default-solver z3`. O veredito deve
  ser o mesmo, mas pode demorar mais. Anote isso.
- **Linhas do `RESUMO.md` diferentes por causa da versão do ESBMC ou do CBMC:** anote a versão. Existe uma lista de
  diferenças conhecidas entre versões em `candidatos_extras_v5/LEIA-ME.md`.

## Para a autora (depois que receber o quadro)
Escrever uma linha na conclusão: "Um veredito de cada campanha foi refeito por [pessoa], a partir só do README,
com resultado [igual/diferente], em [tempo]." Se o teste mostrou lacunas, corrigir o README e anotar aqui.
