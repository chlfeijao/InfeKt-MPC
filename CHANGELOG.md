# Histórico de versões (Infekt-TI para MPC)

Datas em UTC. "Commit" é onde o código daquela versão está neste repositório. Os zips de teste não foram versionados:
são binários (cerca de 25 MB no total) e cada versão pode ser recompilada a partir do seu commit. A 1.0.0 está nas
[releases](https://github.com/chlfeijao/infekt-mpc/releases).

## 1.0.0 (2026-12-18), última versão

Commits `2009d88` (recursos), `2141875` (manual) e `79d1bd8` (nome); tag `v1.0.0`. Testada e aprovada no MPC Key 61.

- Teclas BANK e PATCH no cabeçalho de todas as páginas.
- Favoritos e bancos de usuário na lista de programas do MPC (até 1536 sons).
- App renomeado de "Infekted TI" para **Infekt-TI**.
- Manual em português e em inglês.

Depois da tag:
- Pôster no README (`04cbe60`).
- A imagem do modo Sounds (`browser_images/soundsmode.png`), que estava só no zip da release, entrou no repositório,
  junto com `BUILD.md`, `DECISIONS.md` e este arquivo (2026-12-23). O plugin não mudou.

## 0.6.0 (2026-12-17), `51165b8`
- LIBRARIAN: COPY, MOVE, SWAP, DELETE, RENAME, NEW BANK e UNDO de 32 passos.

## 0.5.0 (2026-12-17), `3f777b5`
- 128 favoritos, com a tecla FAV em todas as páginas.

## 0.4.0 (2026-12-17), `e4c7281`
- IMPORT de bancos inteiros para os bancos de usuário no SSD.

## 0.3.3 (2026-12-17), `ec81a2c`
- Lê bancos reais do Virus TI, com singles de tamanhos variados, e converte os filtros de 1 e 3 polos. Conferido com um
  banco de 67 patches.

## 0.3.2 (2026-12-17), `334bba9`
- Lê singles do Virus TI (524 bytes) e bancos `.mid`.

## 0.3.1 (2026-12-17), `9438a59`
- Correção: o navegador ignorava os Q-Links, o data wheel e o push no aparelho.

## 0.3.0 (2026-12-17), `659891e`
- Navegador de arquivos no estilo Windows Explorer.
- Correção: travamento ao descarregar o plugin no simulador.

## 0.2.0 (2026-12-16), `1ee9b12`
- Painel próprio no visual do Virus TI, LCD maior, primeiro navegador de `.syx` e o nome "Infekted TI".
- As maquetes aprovadas saem de `fdf88f6`: `python3 platform/mpc/art/render_panel.py mockup PASTA`.

## 0.1.0 (2026-12-16), `07ab23b`
- Fase 1: motor InfeKt-FM1 1.26.0 no MPC, 192 parâmetros, 256 patches de fábrica e seis páginas com o visual do SDK.
