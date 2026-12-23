# Decisões de projeto

Por que o Infekt-TI é como é. Reunido em 2026-12-23 a partir da conversa do projeto, dos commits e dos READMEs.
O que não se sabe está marcado como TODO.

## Base do port

| Decisão | Motivo |
|---|---|
| Portar o motor InfeKt-FM1, sem emular o Virus | O InfeKt-FM1 é um sintetizador próprio em C99, no estilo do Virus. Não usa ROM nem emula o DSP56300. |
| Escrever um wrapper novo, sem o JUCE do plugin desktop | O MPC não mostra a interface desenhada pelo plugin, e gerar VST2 pelo JUCE exige um SDK da Steinberg que não é mais distribuído. |
| Usar o motor do plugin desktop (`src/engine`), não o de `firmware/cleaner/engine` | O do firmware guarda estado em variáveis estáticas: duas trilhas corromperiam uma à outra. O do plugin guarda tudo na instância. Ele veio do 1.26.0, commit `2b777c5` do original. |
| Não editar `engine/` nem o SDK | Facilita atualizar os dois. O código do port fica em `platform/mpc/`, e o `build.py` embrulha o do SDK. |
| Blocos de 128 amostras a 44,1 kHz | É o bloco do motor e o padrão do MPC: não precisa de resampler. Outros tamanhos passam por uma fila. |
| Compilar 32 e 64 bits | O aparelho do Carlos é o MPC Key 61 (32 bits), mas o mesmo pacote atende os dois. |
| Compilar sem o modo CLEAN dos osciladores (`SY_OSC_CLEAN=0`) | Ficam só os osciladores medidos (ORIGINAL). |

## Interface

- **Painel no visual do Virus TI** (pedido do Carlos): grafite, texto branco e vermelho, LEDs e laterais de madeira.
  Maquetes aprovadas em 16/12, com um ajuste: LCD do topo maior (660×54).
- **O MPC só aceita uma skin declarativa (`TUI.json`)**, então o plugin não desenha na tela. Todas as imagens do
  painel são geradas por `art/render_panel.py`, sem o kit visual do SDK.
- **5 teclas de função e sub-páginas trocadas por LED**, para ter menos abas. Cada seção é uma fileira de 4 Q-Links,
  que é o que o Key 61 tem.
- **Cerca de 25 parâmetros secundários ficam fora da tela** (alvos extras de velocity, slopes, modo do filtro 2 etc.).
  Continuam salvos e automatizáveis.
- **O painel não usa os logos da Access nem do Virus.** A imagem do modo Sounds (`browser_images/soundsmode.png`), que
  entrou na release, mostra um painel com "VIRUS TI" escrito. TODO: decidir se ela será trocada.

## Navegador de arquivos

- **Estilo Windows Explorer** (pedido do Carlos, que rejeitou a versão com knobs): o data wheel anda um item por
  clique, o push é Enter e os 4 Q-Links aceleram.
- **Comandos aceitos de qualquer thread, menos a do próprio navegador.** A 0.3.0 ignorava tudo no aparelho porque só
  ouvia a thread do áudio, e o MPC manda os controles por outra.
- **Leitura de disco sempre numa thread própria**, nunca no áudio.

## Arquivos do Virus TI

- Aceita qualquer single de 267 bytes ou mais e usa as páginas A e B, que seguem o layout do Virus C. As páginas C e D
  são exclusivas do TI e o motor não tem equivalente: alguns sons ficam diferentes do TI original.
- O modo do arpejador dos singles do OS D2 ou mais novo volta do byte B 15 para o B 1.
- Os modos analógicos de 1 e 3 polos do filtro 1 viram 2 e 4 polos. O motor lia esses valores como mudo e bypass.
- Também lê `.mid` do Virus Control.

## Bancos, favoritos e librarian

- **Favorito guarda uma cópia do som, com as edições**, não um atalho (decisão do Carlos): sobrevive se o banco
  original sumir.
- **Dados na raiz do SSD, em `INFEKT-TI FAV`** (decisão do Carlos), fora da pasta do plugin, para não se perderem ao
  reinstalar. A pasta antiga, `INFECTED TI FAV`, ainda é lida.
- **Bancos gravados como singles de Virus C**, mais um frame de shimmer do InfeKt quando há. O arquivo original não muda.
- **Gravação atômica**: arquivo temporário, fsync, releitura e rename.
- **Sem botão SAVE no librarian.** O plano previa um; cada mudança passou a ser gravada na hora, com UNDO de 32 passos,
  para uma queda de energia não perder o banco. Apagar um banco o manda para `TRASH`.
- **RENAME letra a letra**, porque o teclado do MPC não funciona com parâmetros de plugin.
- **Bancos novos só entram na lista de programas do MPC quando o plugin é recarregado**: o MPC lê essa lista uma vez.
  As teclas BANK e PATCH reagem na hora.

## Nome e licença

- **Nome final: "Infekt-TI"** (decisão do Carlos em 18/12; antes, "Infekted TI"). O uid `IfTI` não mudou. Os arquivos do
  repositório usam o nome final; as versões até a 0.6.0 saíram com o nome antigo.
- `engine/` e `platform/mpc/` são GPL-3.0-only; o SDK é MIT. O plugin desktop é AGPL-3.0, mas dele só vieram o motor
  (GPL) e os bancos de fábrica.
- Créditos: motor por J0KERPACK; Infekt-TI para MPC por Carlos H L Feijão (Synth Patch Vault).

## Em aberto

- TODO: confirmar com Manuel Schleis, Alan Marcero e Sete se a permissão dos bancos de fábrica cobre a versão MPC. O
  texto atual (`Content/Syx/CREDITS.txt`) cita o InfeKt-FM1 e o plugin dele.
- TODO: medir a CPU no Key 61. O Carlos testou e aprovou a 1.0.0 no aparelho, mas não há números registrados.
- TODO: testar num MPC de 64 bits. Não há registro de teste.
- TODO: o pôster do README escreve "JOKERPACK"; o nome do autor é J0KERPACK, com zero.
