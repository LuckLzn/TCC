# Procedimentos: Fases 1 a 4 (seção 3.5 do TCC)

Pré-requisitos no PC: [PlatformIO](https://platformio.org/) (VS Code ou CLI), Python 3.10+
(`pip install -r tools/requirements.txt`; o `monitor.py` usa também o Tkinter da instalação do
Python) e, se quiserem, MATLAB ou GNU Octave.

Todos os comandos abaixo partem da raiz do repositório.

## 0. Gravação e verificação inicial

1. `cd firmware; pio test -e native`: os 52 testes do PC devem passar. Na raiz,
   `python -m pytest tools/tests` (17 testes).
2. Controlador: `pio run -e controller -t upload`, depois `pio device monitor`.
   Deve aparecer `# Torrador multissensorial - controlador pronto` seguido de linhas `D,...` a cada segundo.
3. Câmera: desconecte os fios da UART do DevKit, ponha GPIO0 em GND e rode `pio run -e camera -t upload`.
   Tire o jumper, reinicie e religue os fios ao DevKit.
4. Digite `STATUS` no monitor e confira:
   - `BT` coerente com a temperatura ambiente (termopar e MAX6675 ok);
   - `ZC n=` crescendo ≈ 120 por segundo com a rede ligada (detector de zero ok);
   - `audio ok=1 fs_medida≈86800 Hz` (a taxa real do I2S-ADC com `kAudioFs = 87500`). Valores muito
     diferentes indicam outra peculiaridade do ADC; o detector se ajusta à taxa medida, mas anote-a;
   - `crack thr=` e `b/l=`: os valores em uso (padrão de fábrica 1,8 / 1,5, ou os salvos na NVS);
   - `camera ok=1 linhas=` crescendo, e a linha `# cam sensor=OV3660 ...` com a configuração da câmera.
5. Teste do soprador: `FAN;50`, `FAN;100`, `FAN` (volta ao automático).
6. Teste do dimmer **sem café**, com o soprador ligado: `MANUAL;20` e depois `ABORT`.
   A resistência deve aquecer pouco e só depois de ~2 s de soprador acima de 35 % (pré-ventilação).
   Com osciloscópio, meça o atraso entre o cruzamento real e o pulso Z-C do módulo e compense com
   `ZCOFF;<µs>` (depois `SAVE`).

## 1. Caracterização e modelagem da planta (Fase 1)

**Ensaio ao degrau em malha aberta** (seção 3.5.1), com 50 g de café verde e soprador fixo:

```bash
python tools/serial_logger.py --port COMx --step 60 --duration 1200 --label degrau60 --cmd "FAN;85"
```

- Parta do equilíbrio térmico ambiente, com a câmara fria e a resistência em 0 antes do degrau
  (o `Tamb` do modelo é a BT média dos 10 s anteriores ao degrau).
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
A simulação não inclui o `TempFilter` (mediana de 5 + limitador de inclinação), que acrescenta
~2 s de atraso efetivo: se o PID oscilar na bancada, reduza Kp.

Repita o ensaio 2 ou 3 vezes e use a média dos parâmetros. Registre K, τ e θ no TCC 2.
Valores atuais de fábrica: K = 2,89 °C/%, τ = 78,9 s, θ = 5,1 s, Tamb = 24 °C → `GAINS;1.6913;0.02621;0`.

## 2. Desenvolvimento dos subsistemas (Fase 2)

### Controle
Sem café (ou com café descartável), rode `START;MTMT` e depois `CHARGE`, e observe o rastreamento:

```bash
python tools/serial_logger.py --port COMx --start MTMT --label pid_teste
# ou o supervisório gráfico (grava em data/py_monitor_log/):
python tools/monitor.py
python tools/analyze_roast.py data/pid_teste_<data>.csv --plot
```

Critério (RNF-01): **erro absoluto médio ≤ 1,5 °C** após o transitório da carga. Ajuste Kp/Ki
se houver oscilação (reduzir Kp) ou atraso persistente (aumentar Ki, conferir `MODEL`).

### Visão
1. O env `camera` do `platformio.ini` já compila com `-DCAM_WIFI_DEBUG=1`. Conecte-se à rede
   `torrador-cam` (senha `torrador123`) e abra `http://192.168.4.1/`.
2. Arraste sobre o vídeo para definir a ROI (ou `CAM:ROI;x;y;w;h` em frações) cobrindo só os grãos
   em movimento, sem reflexos. Ajuste o LED (`CAM:LED;<pct>`) e acompanhe o histograma: as barras
   vermelhas nas pontas indicam pixels estourados ou pretos.
3. Com café verde fluidizando e o LED definitivo, use **Auto por 3 s e travar** (`CAM:LOCK`), ou fixe
   a exposição com `CAM:EXP;<aec>;<agc>` para usar a mesma em todos os lotes (recomendado para a
   repetibilidade). Ajustes finos de qualquer parâmetro: `CAM:SET;<parâmetro>;<valor>`.
   Depois **Salvar na memória** (`CAM:SAVE`). Use **Baixar foto** para documentar a montagem.
4. Confira `valid_frac` > 0,5 e a queda contínua de L\* (e do matiz) durante uma torra.
5. Para os lotes oficiais, desligue o Wi-Fi (troque para `-DCAM_WIFI_DEBUG=0` e grave de novo):
   reduz o consumo, o aquecimento da placa e o risco de quedas da alimentação.

### Acústica (first crack)
1. Faça uma torra acompanhada pelo operador (`START;MTMT`) e observe as colunas `snr` e `pops`.
2. Durante o FC real, `snr` (pico do último segundo) deve passar com folga do `threshold` em uso.
   Antes do arme (185 °C), só com o soprador, `snr` deve ficar abaixo dele. Como bastam 2 estalos
   em 20 s para homologar o FC, qualquer `pops > 0` antes do arme é sinal de limiar baixo demais.
3. Ajuste com `CRACK;<threshold>;<band_over_low>` e `SAVE`:
   - falsos positivos (pops sem estalo) → aumente `threshold`;
   - estalos perdidos → diminua `threshold` e confira o ganho do pré-amplificador.
   O padrão de fábrica (1,8 / 1,5) é agressivo: no ruído sintético do teste a ~87 kHz ele gera
   falsos positivos; limiares de 3,35 a 5 se comportaram melhor. Defina o valor com gravações reais.

## 3. Integração (Fase 3)

- Torras completas com os três perfis, ainda com atenção do operador.
- **Artisan**: `MODE;ARTISAN` (depois `SAVE` se quiser que inicie nesse modo). No Artisan,
  *Config → Device → TC4*, porta e 115200 baud. Em *Extra Devices*, adicione `TC4 34` para ver
  a potência e o matiz. Para voltar ao CSV: `MODE;LOG`.
- Verifique no log: sequência `START → CHARGE → DRY_END → FC → DROP → COOL_END`, sem `FAULT`.
  A coluna `drop` diz o motivo do corte (`DTR`, `COLOR`, `MAX_TEMP`, `MANUAL` ou `ABORT`).
- Teste as seguranças (sem café):
  - desconecte o termopar com a resistência ligada → `TC_OPEN`;
  - `FAN;30` com a resistência ligada → a resistência vai a 0 % na hora (intertravamento), sem falha;
  - `FAN;0` → idem; o `FAN_LOW` só aparece se a resistência ficar ligada com soprador < 35 % por 3 s
    (proteção de reserva caso o intertravamento falhe);
  - desligue o módulo dimmer da rede com a resistência comandada → `NO_ZERO_CROSS`.

## 4. Validação experimental (Fase 4)

Protocolo (seção 3.5.4): café arábica peneira 16+, **30 g pesados em balança de 0,1 g** (50 g não
fluidiza bem na câmara; ajustar o RF-01 no texto), 5 lotes por perfil (HTST, MTMT, LTLT), câmara
resfriada até a mesma temperatura inicial entre os lotes.

Antes da bateria oficial:

1. **Uma torra de ensaio por perfil** com a massa oficial e o firmware que será usado. Conferir no
   `analyze_roast.py`: turning point perto do previsto (HTST 127 °C/60 s, MTMT 110 °C/75 s,
   LTLT 105 °C/85 s), FC acústico, corte por `COLOR` e erro médio ≤ 1,5 °C (RNF-01).
2. **Congelar a configuração**: depois dos ensaios, `SAVE` (grava os três `K pre-aquec. H/M/L`
   aprendidos; o do HTST só sai do valor estimado depois do primeiro CHARGE de HTST) e
   anotar o commit do firmware e dos perfis (`git rev-parse --short HEAD`). Nada de ajustar
   ganhos, perfis ou câmera no meio da bateria.
3. **Condições iguais em todo lote**: iniciar o `START` com a câmara abaixo de 40 °C; dar o
   `CHARGE` só com a BT estável a ±1,5 °C da temperatura de carga por 60 s seguidos (o monitor
   mostra "PRONTO PARA CARGA", o `STATUS` mostra `pronto=1` e o `serial_logger --auto-charge` espera
   o mesmo); mesmo café e mesma pesagem. Na HTST de 17/11/2026 22:12 a carga saiu com só 21 s de
   BT estável: vale 3 °C mais fundo e erro médio de 1,78 °C (acima do RNF-01), contra 1,18 °C
   na HTST anterior, com 53 s. O `analyze_roast.py` registra isso em `preaq_estavel_s`.
4. **Câmera com exposição fixa**: `CAM:INFO` deve mostrar `aec=0`, `agc=0` e `awb=0` com valores
   salvos (`CAM:EXP;<aec>;<agc>` e `CAM:SAVE`), além de LED e ROI definitivos. Com o `LOCK`
   automático a exposição depende do que a câmera vê no boot e o L\* absoluto muda de lote a lote
   (L\* do grão verde de 47,4 a 55,7 entre as torras de 16 e 17/11), o que invalida o alvo de cor.
   Se a exposição mudar, recalibre: uma torra MTMT cortada por DTR e `drop_l_star` = `final_L`.
5. Opcional, recomendado: cabo da UART da câmera curto e trançado com GND (as linhas
   corrompidas com o soprador ligado tiram leituras de cor; `cam_bad` no log).

Métricas de rastreamento (Fenz, 2024): `IAE secagem` (CHARGE → DRY_END, inclui o transitório da
carga), `IAE pirólise` (DRY_END → DROP), `IAE torra` e `MIAE` = IAE torra / tempo de torra. O
`IAE após 60 s` e o erro médio após 60 s descontam a carga e servem para o RNF-01. Referência de
bancada (MTMT, 17/11/2026): IAE secagem 528, pirólise 90, torra 618 °C·s, MIAE 1,27 °C, erro
médio após 60 s 0,90 °C; quase todo o IAE da secagem vem da descida da carga, limitada pela
câmara (≈ 0,9 °C/s com a resistência a 7–10 %).

Corte por cor: cada perfil termina na sua cor alvo, HTST clara (gatilho L\* ≤ 29, final ~28), MTMT
média (L\* ≤ 25) e LTLT escura (L\* ≤ 22); o DTR do perfil é só teto (25 / 26 / 40 %) e o FC tem
fallback a 199 / 199 / 197 °C. A cor só é aceita na
DEVELOPMENT, com DTR ≥ 4 % (HTST) ou 10 % (MTMT e LTLT), 5 s acumulados no alvo e 3 leituras novas seguidas; o corte sai
~8–12 s depois de a tendência do L\* cruzar o alvo (≈ 0,5–1 L\* além dele; no HTST, em que o L\*
cai ~0,1/s, o gatilho fica 1 L\* acima da cor final). Na HTST de 17/11/2026 o grão chegou ao FC
real (198 °C) com L\* ~29–30: reaplicando a lógica ao log com DTR mínimo de 4 %, o corte sai aos
~347 s com L\* 28; com o FC por fallback (199 °C), por volta de L\* 27. Nas torras de ensaio
confira que o `drop` saiu `COLOR` e o `final_L` perto do alvo; se o HTST cortar sempre
exatamente no DTR mínimo, a cor clara chega antes dele e o mínimo ou o alvo precisam mudar. Nos lotes, `drop = DTR` significa que a cor não foi atingida (câmera ou alvo): o
`Corte por cor [%]` do `batch_stats.py` deve ficar em 100 % (ou `MAX_TEMP`, quando o grão não
chega à cor antes da BT máxima, como na LTLT de 17/11/2026 20:31). Variáveis de controle por lote:
- `L* do grão verde` (mediana de 15 a 45 s após a carga): controle da câmera. Deve variar pouco
  entre os lotes (σ ≲ 1); se não variar, o L\* absoluto não é comparável.
- `Potência média na Maillard` e `K da câmara vazia` (fim do pré-aquecimento): controle do
  processo. Nas três LTLT de 17/11/2026, com a BT na mesma curva, o L\* a 208 °C foi 25, 28 e 22
  e a potência na Maillard 54,2, 53,3 e 57,6 %: mais calor para o grão, cor mais escura na mesma
  BT. O corte por cor compensa isso (a LTLT de 57,6 % cortou a 209 °C, a de 53,3 % chegou à BT
  máxima), mas lotes fora da média devem ser anotados (película no coletor, soprador).

Para cada lote:

```bash
python tools/serial_logger.py --port COMx --start MTMT --label mtmt_l1
# PREHEAT pronto -> coloque os grãos e digite CHARGE (ou aperte o botão BOOT)
# o operador anota em papel o instante (s desde a carga) em que ouve o 1º crack
# ao final (DONE), pese os grãos torrados
```

Monte `data/anotacoes.csv`:

```
arquivo,perfil,massa_verde_g,massa_torrada_g,fc_manual_s
mtmt_l1_20261110_093000.csv,MTMT,30.0,25.6,515
...
```

E gere as métricas:

```bash
python tools/analyze_roast.py data/mtmt_l1_<data>.csv --mass-in 30 --mass-out 25.6 --fc-manual 515 --plot
python tools/batch_stats.py data/anotacoes.csv --tol 15
```

`batch_stats.py` produz a tabela em Markdown (μ, σ e CV de perda de massa, cor final H e L*,
L\* do grão verde, tempo até o FC, tempo total, DTR, turning point, BT no FC e no DROP e os IAE por
fase), a taxa de acerto da detecção do FC e a fração de lotes cortados por cor, pronta para o TCC 2.

Para experimentar o fluxo antes de ter dados reais:

```bash
1..3 | ForEach-Object { python tools\simulate.py --profile mtmt --seed $_ }
```

## Solução de problemas

| Sintoma | Causa provável |
|---|---|
| `FAULT TC_STALE` logo após ligar | MAX6675 sem alimentação ou pinos SO/SCK trocados |
| `FAULT TC_STALE` logo após o `CHARGE` | queda da BT rejeitada pelo filtro por mais de 5 s: confira o termopar e o `max_dev_c` do `TempFilter` |
| `FAULT NO_ZERO_CROSS` ao aquecer | Z-C do dimmer desconectado ou módulo sem rede |
| `FAULT FAN_LOW` | soprador abaixo de 35 % com a resistência ligada por 3 s |
| Resistência em 0 % com o PID pedindo potência | intertravamento: soprador < 35 % ou nos 2 s de pré-ventilação |
| Resistência sempre em 99 % ou 0 % | ganhos/modelo absurdos: `STATUS`, conferir `MODEL` e `GAINS` |
| `camera ok=0` | nenhuma leitura válida há 5 s: fios TX/RX invertidos, GND não comum, câmera sem 5 V, ou ROI estourada/escura o tempo todo. Veja `cam_n`, `cam_ntot` e `cam_link_ms` no log ou no `STATUS` |
| `cam_n = 0` em segundos isolados | janela sem quadro válido (*frame_nok*): a cor anterior é mantida e o corte por cor só pausa. Se `cam_ntot = 0`, feche o vídeo da interface web durante a torra |
| Leitura da câmera falha só com o soprador ligado | interferência do motor: veja `cam_bad` (UART) e `cam_rst` + `# cam boot reset=BROWNOUT` no `STATUS` (alimentação). Alimente a ESP32-CAM por regulador 5 V próprio com 470-1000 µF + 100 nF junto ao pino, GND em estrela, cabo da UART trançado com GND e curto, e capacitor de 100 nF + diodo nos terminais do motor do soprador |
| Torra corta por `COLOR` logo com DTR = 10 % | L\* da câmera deslocado em relação à calibração (exposição, LED ou ROI mudaram; compare o `l_verde` com o da torra de calibração) ou alvo claro demais: fixe a exposição e recalibre `drop_l_star` com o `final_L` de uma torra MTMT cortada por DTR |
| `fs_medida` muito diferente de ~86 800 Hz | peculiaridade do I2S-ADC; anote e confira `kAudioFs` |
| Muitos `pops` antes de 185 °C, ou FC homologado cedo demais | limiar baixo ou ganho do microfone alto demais |
| Perfil editado sem efeito | faltou `python tools/gen_profiles.py` e regravar o controlador |
