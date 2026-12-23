# InfeKt no MPC (standalone)

O motor do InfeKt-FM1 como plugin de instrumento para MPCs standalone com **MPC OS 3.10.1 ou mais novo**,
pelo **MPC Plugin SDK 1.2** da Akai. Um mesmo pacote roda nos MPCs de 32 bits (Live, Live II, One, One+, X,
X SE, **Key 61**, Key 37, Force: `infekt-ti-arm32.so`) e nos de 64 bits (Live III, XL: `infekt-ti-arm64.so`).

Status: **1.0.0, testado e aprovado no MPC Key 61** (32 bits). Passa no validador e no `host_sim` do SDK.
Receita completa de build: [`BUILD.md`](../../BUILD.md). Motivos: [`DECISIONS.md`](../../DECISIONS.md). Versões: [`CHANGELOG.md`](../../CHANGELOG.md).

## O que tem

- O motor 1.26 inteiro (`../../engine/`), sem alterações, várias instâncias por projeto.
- Os bancos de fábrica A e B (256 patches) como programas do MPC.
- 192 parâmetros: todo byte de patch que o painel do FM-1 edita, mais os do shimmer, mais **Max Voices**
  (1–32, padrão 16). Todos automatizáveis e salvos no projeto. O patch inteiro (inclusive o nome e os bytes
  que nenhum controle edita) vai junto no estado do projeto.
- 15 páginas na tela, com os Q-Links em linhas de quatro (veja "Infekt-TI" abaixo).
- Tempo do arpejador e dos LFOs sincronizados seguem o BPM do MPC.

Ainda não tem: páginas para todos os parâmetros (cerca de 25 secundários estão salvos e automatizáveis, mas fora
da tela), nomes de valor bonitos (os valores aparecem como o byte cru, 0–127 ou −64..+63), troca de patch por
Program Change MIDI e proteção de CPU automática.

## Compilar

Precisa de Python 3. O `zig` é instalado pelo SDK na primeira vez (ou `ZIG=/caminho/do/zig`).

```sh
python3 platform/mpc/build.py
```

Sai em `platform/mpc/InfeKt/build/InfeKt - VST - Infekt-TI/`. O `build.py` daqui só embrulha o
`third_party/mpc-plugin-sdk/tools/build.py`: compila o motor em C com o mesmo compilador e alvo e linka no
plugin. As tabelas (`src/infekt_tables.h`) e as páginas (`ui.json`) são geradas por `tools/gen_tables.py`
a partir de `tools/params.json` (o painel do FM-1) e dos `.syx` de fábrica.

Testar no computador, sem MPC:

```sh
H=third_party/mpc-plugin-sdk/.sdk-tools/host_sim
L=platform/mpc/InfeKt/build/native/infekt-ti.so
$H $L test --notes 48,55,60,64 --seconds 3 --playing
$H $L render --out teste.wav --program 0
```

## Instalar no MPC Key 61

1. MPC OS 3.10.1+. **Menu > Preferences > Enhancements (Beta)**: ligue **Enable Enhancements** e
   **External Plugin Support**. Espere uns segundos antes de reiniciar.
2. Num pendrive ou cartão SD, crie na raiz uma pasta chamada exatamente `VST2 Plugins`.
3. Copie a pasta `InfeKt - VST - Infekt-TI` inteira para dentro dela.
4. No MPC, o InfeKt aparece no navegador em **External Plugins**. No pendrive/SD não precisa reiniciar;
   no drive interno, sim.

## CPU

O motor foi feito para um chip de 360 MHz, mas o InfeKt roda o motor inteiro por instância (vozes, efeitos,
reverb). No `host_sim` num desktop, um acorde de 4 notas custa em média 1,1% do tempo real nos 256 patches de
fábrica, e 5,2% no pior (B122). O MPC de 32 bits é bem mais lento: **meça no aparelho** (modo Developer >
Resource Monitor) antes de confiar em várias instâncias. Se faltar CPU, baixe **Max Voices** (página ENV).

## Licenças

- `engine/`: GPL-3.0-only (J0KERPACK). `platform/mpc/`: GPL-3.0-only.
- `third_party/mpc-plugin-sdk/`: MIT (inMusic).
- Bancos de fábrica: obras separadas, redistribuídas com permissão dos autores para o InfeKt-FM1 e o plugin
  InfeKt-FM1 (`InfeKt/Content/Syx/CREDITS.txt`). **Antes de publicar este port, confirme com os autores que a
  permissão cobre a versão MPC.**
- "MPC" e "Akai Professional" são marcas da inMusic. "Virus" e "Access" são marcas da Access Music; este
  plugin não usa ROM nem código do Virus.

## Infekt-TI (painel próprio e navegador de .syx)

- O painel é desenhado por nós (`art/render_panel.py`) e montado em `InfeKt/skins/` por
  `python3 platform/mpc/art/gen_skin.py` (rode antes do `build.py` quando mudar o visual; o `build.py`
  copia `skins/` sem gerar nada). Pré-visualização: `tools/preview_ui.py platform/mpc/InfeKt`.
- 5 teclas de função: OSC/MIX (OSC 1-3), FILT/ENV, MOD/ARP (LFO 1-3, MTX A, MTX B, ARP), EFFECTS
  (FX 1, FX 2, SHIMMER) e BROWSER. Os LEDs no título da primeira seção trocam a sub-página.
- Cada seção é uma fileira de Q-Links (Bank Direction RowTopDown): no Key 61, tocar um knob leva a
  seção dele para os 4 Q-Links.
- BROWSER: gerenciador de arquivos no estilo Windows Explorer. Raiz = DRIVES (a pasta `Content/Syx` do
  plugin como "INFEKT-TI" e cada volume em `/media`, `/mnt`, `/run/media`); dentro: "..", pastas, arquivos
  `.syx`; dentro de um `.syx`: "..", os patches. O data wheel move o cursor um item por clique (passos
  discretos via `replacementStrings`); o push (Enter) ou OPEN abre/carrega; ".." ou BACK sobe e volta o
  cursor ao item de onde veio. Q-Links: SCROLL (1 item), PAGE (8 itens), A-Z, DRIVE. Lista com até 512
  itens por pasta; 8 linhas visíveis (parâmetros Row 1-8 cujo texto é a linha). Tudo roda numa thread
  própria, nunca no áudio.
- IMPORT (0.4.0): copia o banco aberto (ou o `.syx` sob o cursor) inteiro, até 128 sons, para
  `<SSD>/INFEKT-TI FAV/USER BANKS/<nome>.syx`. A pasta é a primeira que já existir num drive; senão é
  criada no drive de onde veio o arquivo (ou, para os bancos de fábrica, no primeiro drive com "SSD" no
  nome). Grava como singles padrão de Virus C (banco A, programas 0-127) mais o frame de shimmer do
  InfeKt quando houver; patches de Virus TI ficam como o motor os toca (páginas A/B), o original não é
  tocado. Gravação atômica (arquivo temporário oculto, fsync, leitura de conferência, rename). Os bancos
  importados aparecem na raiz como o drive "USER BANKS". Importar de novo o mesmo banco não duplica.
- FAV (0.5.0): a tecla ♥ no cabeçalho de todas as páginas guarda o som como está tocando (com as
  edições) na primeira posição livre de `<SSD>/INFEKT-TI FAV/FAVORITES.syx` (128 posições; programa
  N-1 = posição N; posição vazia = sem single no arquivo). O mesmo som duas vezes não duplica
  ("ALREADY IN FAV 012"). A mensagem aparece ao lado da tecla por 4 s. No BROWSER, a raiz ganha
  FAVORITES, que lista as 128 posições ("012 Nome" ou "012 ---").
- LIBRARIAN (0.6.0, segunda sub-página da tecla BROWSER; LEDs BROWSER/LIBRARIAN no topo): à esquerda
  SOURCE (um navegador completo: drives, bancos, USER BANKS, FAVORITES), à direita TARGET (LIBRARY:
  FAVORITES e os user banks; abra um para ver as 128 posições). Tocar numa lista dá a ela o data wheel;
  PUSH abre ou toca o som. COPY > e MOVE > levam o som da esquerda para a posição da direita (MOVE só
  esvazia a origem se ela for user bank ou favoritos); SWAP marca e depois troca; DELETE esvazia a
  posição ou, na lista, manda o banco para `INFEKT-TI FAV/TRASH`; RENAME edita o nome letra a letra
  (wheel = letra, PUSH = próxima, DELETE = volta, RENAME = salva, UNDO = cancela); NEW BANK cria um
  banco vazio; UNDO desfaz as últimas 32 mudanças. Cada mudança é gravada na hora (atômica): não há
  SAVE para esquecer. Teste: `platform/mpc/tools/test/librarian_host_test.cpp`.
- BANK ◄ ► e PATCH ◄ ► (1.0.0, no cabeçalho de todas as páginas, ao lado do FAV): percorrem os bancos
  salvos sem sair da página de edição: FAVORITES, os user banks e os bancos de fábrica. BANK pula para o
  próximo banco (lido de novo a cada toque, então bancos novos já aparecem) e carrega o primeiro som;
  PATCH anda pelas posições ocupadas. O LCD mostra o banco e a posição (linha 1, à direita).
- Programas do MPC (1.0.0): além dos 256 de fábrica, os FAVORITES e os user banks entram na lista de
  programas do plugin ("FAV 012 Nome", "<banco> 012 Nome"), lidos quando o MPC carrega o plugin (bancos
  criados depois aparecem na próxima vez que o plugin for carregado; até 1536 sons).
