# Roteiro para quem vai reproduzir um veredito (cerca de 1 hora)

**Objetivo.** Conferir se uma pessoa que não participou da pesquisa consegue refazer um veredito de
cada campanha **seguindo só o `README.md`**. Quem está testando é o *método de reprodução*, não você:
se algo travar, isso é um resultado útil. **Anote onde travou, sem pedir ajuda à autora.**

## Antes de começar
- Computador com Linux (Ubuntu 24.04) ou Windows com WSL (Ubuntu 24.04).
- Internet e cerca de 5 GB livres.
- Um relógio (para anotar quanto tempo cada etapa levou).

## Passo a passo (copie e cole cada bloco no terminal)

**1. Instalar as ferramentas** (Ubuntu 24.04 ou WSL):
```bash
sudo apt update && sudo apt install -y cbmc g++ git wget
wget https://github.com/esbmc/esbmc/releases/download/v8.1.0/ESBMC-Linux.sh
chmod +x ESBMC-Linux.sh
./ESBMC-Linux.sh --skip-license --prefix=$HOME/esbmc-v8.1
export PATH=$HOME/esbmc-v8.1/bin:$PATH
esbmc --version
```
Deve aparecer `ESBMC version 8.1.0`.

**2. Baixar o repositório** (a branch com o README correto):
```bash
git clone -b claude/oi-mtm3y2 https://github.com/marcela2881/dissertacao-px4-esbmc
cd dissertacao-px4-esbmc
```
Abra e leia o `README.md` (é ele que está sendo testado).

**3. Veredito 1 — primeira campanha (Expo RC).** Esperado: `VERIFICATION SUCCESSFUL`, cerca de 5 s.
```bash
esbmc resultados/Expo_RC/test_expo_mathlib.cpp --unwind 10 --no-unwinding-assertions \
      --overflow-check --default-solver boolector --timeout 120s | grep VERIFICATION
```

**4. Veredito 2 — segunda campanha (oito candidatos).**
```bash
cd candidatos_extras_v5
SEM_PX4=1 ./rodar_tudo.sh
cat resultados_*/RESUMO.md
echo "codigo de saida: $?"
```
Anote quantas linhas do `RESUMO.md` estão "como esperado" e quantas diferem.

**5. Preencha o quadro abaixo** e devolva para a autora.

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
