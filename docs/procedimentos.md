# Procedimentos: Fases 1 a 4 (seção 3.5 do TCC)

Pré-requisitos no PC: [PlatformIO](https://platformio.org/) (VS Code ou CLI), Python 3.10+
(`pip install -r tools/requirements.txt`) e, se quiserem, MATLAB ou GNU Octave.

Todos os comandos abaixo partem da raiz do repositório.

## 0. Gravação e verificação inicial

1. `cd firmware && pio test -e native`: todos os testes do PC devem passar.
2. Controlador: `pio run -e controller -t upload`, depois `pio device monitor`.
   Deve aparecer `# ... controlador pronto` seguido de linhas `D,...` a cada segundo.
3. Câmera: desconecte os fios da UART do DevKit, ponha GPIO0 em GND e rode `pio run -e camera -t upload`.
   Tire o jumper, reinicie e religue os fios ao DevKit.
4. Digite `STATUS` no monitor e confira:
   - `BT` coerente com a temperatura ambiente (termopar e MAX6675 ok);
   - `ZC n=` crescendo ≈ 120 por segundo com a rede ligada (detector de zero ok);
   - `audio ok=1 fs_medida≈16000 Hz`. Se aparecer ≈ 32000 ou 8000, corrija `cfg::kAudioFs`
     conforme a observação em `audio.h`;
   - `camera ok=1 linhas=` crescendo.
5. Teste do soprador: `FAN;50`, `FAN;100`, `FAN` (volta ao automático).
6. Teste do dimmer **sem café**, com o soprador ligado: `MANUAL;20` e depois `ABORT`.
   A resistência deve aquecer pouco. Com osciloscópio, meça o atraso entre o cruzamento real e o
   pulso Z-C do módulo e compense com `ZCOFF;<µs>` (depois `SAVE`).

## 1. Caracterização e modelagem da planta (Fase 1)

**Ensaio ao degrau em malha aberta** (seção 3.5.1), com 50 g de café verde e soprador fixo:

```bash
python tools/serial_logger.py --port /dev/ttyUSB0 --step 60 --duration 1200 --label degrau60 \
       --cmd "FAN;85"
```

- Parta do equilíbrio térmico ambiente, com a câmara fria.
- Mantenha o degrau até a BT estabilizar (≈ 5τ). O script avisa se o ensaio terminou antes do regime.
- Se a BT passar de ~230 °C, reduza o degrau (ex.: `--step 45`). O firmware corta em 250 °C.

**Identificação**:

```bash
python tools/identify_fopdt.py data/degrau60_<data>.csv --plot
# ou, no MATLAB/Octave:  m = identificar_fopdt('data/degrau60_<data>.csv')
```

Envie ao torrador o comando `MODEL;K;tau;theta;Tamb` impresso e depois `SAVE`.

**Sintonia**:

```bash
python tools/tune_pid.py --from-json data/degrau60_<data>_fopdt.json --profile mtmt --plot
python tools/tune_pid.py --from-json ... --mismatch 0.2    # robustez a erro de modelo
# ou:  sintonia_pid(m.K, m.tau, m.theta)
```

Comece pelo **SIMC (PI)**: `GAINS;...` e depois `SAVE`. Os métodos com derivada (ZN/CC PID) têm IAE
menor na simulação ideal, mas amplificam o ruído de 0,25 °C do MAX6675 (veja a coluna VT(u)).

Repita o ensaio 2 ou 3 vezes e use a média dos parâmetros. Registre K, τ e θ no TCC 2.

## 2. Desenvolvimento dos subsistemas (Fase 2)

### Controle
Sem café (ou com café descartável), rode `START;MTMT` e depois `CHARGE`, e observe o rastreamento:

```bash
python tools/serial_logger.py --port /dev/ttyUSB0 --start MTMT --label pid_teste
python tools/analyze_roast.py data/pid_teste_<data>.csv --plot
```

Critério (RNF-01): **erro absoluto médio ≤ 1,5 °C** após o transitório da carga. Ajuste Kp/Ki
se houver oscilação (reduzir Kp) ou atraso persistente (aumentar Ki, conferir `MODEL`).

### Visão
1. Grave a câmera com `-DCAM_WIFI_DEBUG=1` (em `platformio.ini`, `build_flags` do env `camera`).
   Conecte-se à rede `torrador-cam` e abra `http://192.168.4.1/`.
2. Ajuste a posição e a ROI (`CAM:ROI;x;y;w;h` em frações) para cobrir só os grãos em movimento,
   sem reflexos. Use `CAM:LED;<pct>` para a iluminação.
3. Com café verde fluidizando e o LED definitivo, rode `CAM:LOCK`. Ou fixe a exposição com
   `CAM:EXP;<aec>;<agc>` para usar a mesma em todos os lotes (recomendado para a repetibilidade).
   Depois `CAM:SAVE`.
4. Grave de novo sem o Wi-Fi e confira `valid_frac` > 0,5 e a queda contínua de H durante uma torra.

### Acústica (first crack)
1. Faça uma torra acompanhada pelo operador (`START;MTMT`) e observe as colunas `snr` e `pops`.
2. Durante o FC real, `snr` deve passar com folga do limiar (padrão 4). Antes dos 190 °C,
   só com o soprador, `pops` deve ficar em 0.
3. Ajuste com `CRACK;<threshold>;<band_over_low>` e `SAVE`:
   - falsos positivos (pops sem estalo) → aumente `threshold`;
   - estalos perdidos → diminua `threshold` e confira o ganho do pré-amplificador.

## 3. Integração (Fase 3)

- Torras completas com os três perfis, ainda com atenção do operador.
- **Artisan**: `MODE;ARTISAN` (depois `SAVE` se quiser que inicie nesse modo). No Artisan,
  *Config → Device → TC4*, porta e 115200 baud. Em *Extra Devices*, adicione `TC4 34` para ver
  a potência e o matiz. Para voltar ao CSV: `MODE;LOG`.
- Verifique no log: sequência `START → CHARGE → DRY_END → FC → DROP → COOL_END`, sem `FAULT`.
- Teste as seguranças (sem café):
  - desconecte o termopar com a resistência ligada → `TC_OPEN`;
  - `FAN;0` com a resistência ligada → `FAN_LOW` em 3 s;
  - desligue o módulo dimmer da rede com a resistência comandada → `NO_ZERO_CROSS`.

## 4. Validação experimental (Fase 4)

Protocolo (seção 3.5.4): café arábica peneira 16+, **50 g pesados em balança de 0,1 g**, 5 lotes
por perfil (HTST, MTMT, LTLT), câmara resfriada até a mesma temperatura inicial entre os lotes.

Para cada lote:

```bash
python tools/serial_logger.py --port /dev/ttyUSB0 --start MTMT --label mtmt_l1
# PREHEAT pronto -> coloque os grãos e digite CHARGE (ou aperte o botão BOOT)
# o operador anota em papel o instante (s desde a carga) em que ouve o 1º crack
# ao final (DONE), pese os grãos torrados
```

Monte `data/anotacoes.csv`:

```
arquivo,perfil,massa_verde_g,massa_torrada_g,fc_manual_s
mtmt_l1_20261110_093000.csv,MTMT,50.0,42.7,515
...
```

E gere as métricas:

```bash
python tools/analyze_roast.py data/mtmt_l1_<data>.csv --mass-in 50 --mass-out 42.7 --fc-manual 515 --plot
python tools/batch_stats.py data/anotacoes.csv --tol 15
```

`batch_stats.py` produz a tabela em Markdown (μ, σ e CV de perda de massa, cor final H e L*,
tempo até o FC, tempo total, DTR e IAE) e a taxa de acerto da detecção do FC, pronta para o TCC 2.

Para experimentar o fluxo antes de ter dados reais:

```bash
for s in 1 2 3; do python tools/simulate.py --profile mtmt --seed $s; done
```

## Solução de problemas

| Sintoma | Causa provável |
|---|---|
| `FAULT TC_STALE` logo após ligar | MAX6675 sem alimentação ou pinos SO/SCK trocados |
| `FAULT NO_ZERO_CROSS` ao aquecer | Z-C do dimmer desconectado ou módulo sem rede |
| Resistência sempre em 100 % ou 0 % | ganhos/modelo absurdos: `STATUS`, conferir `MODEL` e `GAINS` |
| `camera ok=0` | fios TX/RX invertidos, GND não comum, câmera sem 5 V |
| `fs_medida` ≠ 16000 | peculiaridade do I2S-ADC; ajustar `kAudioFs` |
| Muitos `pops` antes de 190 °C | limiar baixo ou ganho do microfone alto demais |
