# Como recompilar o Infekt-TI (MPC)

Última versão: **1.0.0** (`platform/mpc/InfeKt/plugin.json`), a mesma da
[release v1.0.0](https://github.com/chlfeijao/infekt-mpc/releases/tag/v1.0.0).
Tudo que o build usa está neste repositório, menos o compilador (`zig`), que é baixado do PyPI.

O resto da raiz (`firmware/`, `downloads/`, `*.html`) é do projeto original para o FM-1 e **não** entra
neste build. Os `.fwsc` são firmware do FM-1 e não servem para o MPC.

## Alvo

| | |
|---|---|
| Sistema | MPC OS **3.10.1** ou mais novo, com External Plugin Support ligado |
| SDK | MPC Plugin SDK **1.2** da inMusic (MIT), já incluído em `third_party/mpc-plugin-sdk/` |
| Formato | plugin de instrumento, ABI VST2, uid `IfTI` |
| 32 bits (Live, Live II, One, One+, X, X SE, **Key 61**, Key 37, Force) | `arm-linux-gnueabihf.2.31`, `cortex_a17`: `infekt-ti-arm32.so` |
| 64 bits (Live III, XL) | `aarch64-linux-gnu.2.31`, `cortex_a55`: `infekt-ti-arm64.so` |

3.10.1 é a versão do sistema do MPC; a do SDK é 1.2. As mensagens do `build.py` do SDK citam o Key 61 no
passo de 64 bits, mas o Key 61 usa a biblioteca de **32 bits**.

## Ferramentas

| Ferramenta | Versão testada | Para quê |
|---|---|---|
| Linux x86-64 | contêiner na nuvem | computador de build (Windows e macOS: TODO, não testados) |
| Python | 3.13.18 | scripts de build |
| zig (pacote `ziglang`) | **0.17.1** | compilador C/C++ e cross-compiler |
| Pillow e numpy | 13.0.0 e 2.5.3 | só para redesenhar o painel |
| g++ | qualquer um com C++17 | só para os testes de host |
| Chromium (Playwright) | não fixada | só para regerar o PDF do manual |

Sem `zig` instalado, o SDK baixa a versão **mais nova** do PyPI. Para obter os mesmos bytes da release, fixe a 0.17.1:

```sh
python3 -m venv ~/zig-0.17.1
~/zig-0.17.1/bin/pip install ziglang==0.17.1
export ZIG=~/zig-0.17.1/bin/python
```

## Compilar

```sh
git clone https://github.com/chlfeijao/infekt-mpc.git
cd infekt-mpc
python3 platform/mpc/build.py                  # nativo + arm32 + arm64 + validação (uns 2 minutos)
python3 platform/mpc/build.py --target arm32   # só 32 bits
```

O que acontece:

1. `platform/mpc/tools/gen_tables.py` gera `src/infekt_tables.h` e `ui.json` a partir de `tools/params.json` e dos bancos de fábrica.
2. `platform/mpc/build.py` compila `engine/*.c` como C e chama o `build.py` do SDK, que compila `src/InfektTI.cpp` e liga tudo.
   As opções do motor (`SY_MAX_VOICES=32`, `SY_DELAY_FRAMES=32768` etc.) estão nesse arquivo.
3. O SDK copia `skins/`, `browser_images/` e `Content/`, e roda o validador. O esperado é **0 errors**; há avisos sobre
   as margens dos retângulos de Q-Link.

Saída: `platform/mpc/InfeKt/build/InfeKt - VST - Infekt-TI/`.

## Empacotar

```sh
python3 third_party/mpc-plugin-sdk/tools/package.py platform/mpc/InfeKt
```

Gera `platform/mpc/InfeKt/dist/infekt-ti-1.0.0-mpc.zip`, com `INSTALL.txt`. Para uma versão nova, mude antes
`version` em `plugin.json` e registre em `CHANGELOG.md`.

## Conferir com a release

Com zig 0.17.1, a pasta gerada é idêntica, byte a byte, à do zip publicado (conferido em 2026-12-23). O hash do
zip muda porque ele guarda datas; compare o conteúdo:

```
2a6414ebe15b1aded28617ef8fa2bef4b9a1cd9bea39d9632de0158fd10c79e1  infekt-ti-arm32.so
708b05476b9a9fb300f06294de3d2e578727e767e4eda7fcc3a70e50fff32cfd  infekt-ti-arm64.so
```

## Testar no computador

```sh
L=platform/mpc/InfeKt/build/native/infekt-ti.so
third_party/mpc-plugin-sdk/.sdk-tools/host_sim $L test --notes 48,55,60,64 --seconds 3 --playing
```

Esperado: `PASS with warnings` (19 passed, 1 warning de denormais na varredura de parâmetros).
Rode sem `/media/MPC-SSD` montado: com um drive e dados salvos, o teste de estado apontou falha no parâmetro
`Status`, que é o texto ao vivo do navegador (contador `#N`), não parte do som.

`platform/mpc/tools/test/*_host_test.cpp` imitam o MPC (áudio numa thread, controles em outra). O comando de cada
um está no topo do arquivo. Eles imprimem o que aconteceu para leitura e não dão aprovado/reprovado.
Os de navegador e librarian esperam arquivos em `/media/MPC-SSD/Virus/Banks/`, entre eles um
`TrancePads.syx` que **não está no repositório**. TODO: criar um banco de teste livre para eles.

## Mudar o visual

```sh
pip install pillow numpy
python3 platform/mpc/art/gen_skin.py    # redesenha InfeKt/skins/; depois rode o build.py
```

`skins/` está versionada, então isso só é necessário quando o desenho muda. Exceção: a imagem do modo Sounds,
`InfeKt/browser_images/soundsmode.png`, foi feita fora do script. TODO: guardar o arquivo editável dela.

## Manual em PDF

`platform/mpc/docs/manual/manual.html` (pt-BR) e `manual.en.html` (inglês) são as fontes. Os PDFs saem do Chromium,
em A4, com fundos ligados. Abra o HTML dentro do repositório, porque as fontes vêm de `third_party/`.

```js
// node gerar.js, com o Playwright instalado
const { chromium } = require('playwright');
(async () => {
  const b = await chromium.launch(), p = await b.newPage();
  await p.goto('file://' + process.cwd() + '/platform/mpc/docs/manual/manual.html', { waitUntil: 'networkidle' });
  await p.pdf({ path: 'manual.pdf', preferCSSPageSize: true, printBackground: true });
  await b.close();
})();
```

## Instalar no MPC

Copie a pasta gerada para `VST2 Plugins/`, na raiz do drive. Passo a passo em
[`platform/mpc/README.md`](platform/mpc/README.md#instalar-no-mpc-key-61).
