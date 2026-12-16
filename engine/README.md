# engine/

O motor de síntese do InfeKt-FM1 1.26.0 (J0KERPACK), **GPL-3.0-only** (`LICENSE-GPL-3.0`, com a
permissão adicional em `../LICENSE-ADDITIONAL-PERMISSION.md`).

Esta cópia vem do `src/engine/` do InfeKt-FM1 plugin, não de `firmware/cleaner/engine/`: é o mesmo motor
1.26 com todo o estado mutável dentro da instância (`sy_synth`) em vez de variáveis estáticas, o que permite
várias instâncias no mesmo processo (várias trilhas no MPC). O plugin desktop verificou que a saída é
idêntica bit a bit ao motor original a 44,1 kHz.

Não edite estes arquivos para o port do MPC: o código específico do MPC fica em `../platform/mpc/`.
