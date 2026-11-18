# Arquitetura do software

## Camadas (seção 3.2 do TCC)

1. **Física**: planta térmica, sensores e atuadores.
2. **Controle**: firmware do ESP32 DevKit (PID, FSM, DSP) e firmware da ESP32-CAM (visão).
3. **Supervisão**: Artisan Scope (protocolo TC4), `tools/serial_logger.py` (CSV pela linha de
   comando) ou `tools/monitor.py` (supervisório gráfico Tk + CSV), mais análise em Python/MATLAB.

## Organização do código

```
firmware/lib/roaster_core   lógica pura em C++ (sem Arduino), testada no PC
firmware/src/controller     drivers + tarefas FreeRTOS do DevKit
firmware/src/camera         captura, cor e interface web de ajuste na ESP32-CAM
firmware/test               testes Unity (pio test -e native), inclusive malha fechada simulada
tools/                      logger, monitor, identificação, sintonia, simulação, métricas
matlab/                     equivalentes em MATLAB da identificação e sintonia
profiles/                   perfis HTST/MTMT/LTLT em JSON -> default_profiles.h (gen_profiles.py)
```

A separação entre `roaster_core` (lógica) e `src/` (hardware) permite testar PID, filtro da BT,
FSM, detector de crack, protocolos e segurança no PC, sem o torrador (etapa descendente do
Modelo em V, verificada antes da integração).

## Tarefas e núcleos (RNF-04)

| Tarefa | Núcleo | Prioridade | Período | Função |
|---|---|---|---|---|
| `ControlTask` | 1 | 5 | 1 s (`vTaskDelayUntil`) | MAX6675 → `TempFilter` → RoR → segurança → FSM → PID+FF → intertravamento → dimmer/soprador → telemetria |
| `CommTask` | 1 | 2 | 10 ms | USB: Artisan (TC4) ou LOG CSV; comandos |
| `AudioTask` | 0 | 4 | ~5,9 ms (bloco de 512 amostras a ~87 kHz) | I2S-ADC → Hann → FFT 512 (50 % de sobreposição) → detector de estalos |
| `CamRxTask` | 0 | 3 | 10 ms | UART2: linhas `$CAM` e respostas `#` da câmera |
| `loop()` | 1 | 1 | 20 ms | botão BOOT |
| ISR zero-cross / timer 50 µs | — | — | 120 Hz / 20 kHz | disparo do TRIAC |

A `ControlTask` é registrada no *task watchdog* (5 s): se travar, o ESP32 reinicia e o gate do
TRIAC volta a nível baixo (resistência desligada).

## Medição da BT

`Max6675::read` faz a leitura por SPI de software e só rejeita palavras inválidas (bit D2 =
termopar aberto, confirmado em 2 leituras; bits D15/D1 diferentes de 0). Em seguida o
`TempFilter` (`roaster_core/temp_filter.h`) aplica:

1. faixa física de −10 a 300 °C;
2. rejeição de outliers: desvio > 12 °C da mediana das últimas 5 leituras é descartado; depois de
   4 rejeições seguidas o valor é aceito como degrau real e o histórico recomeça;
3. mediana de 5 leituras;
4. limitador de inclinação: no máximo +2,5 °C e −3,5 °C por amostra (1 s).

Leituras descartadas não renovam o `last_tc_ok_ms`. Por isso o `TC_STALE` usa 5,5 s
(= (4 + 1) × 1 s + 0,5 s de folga): uma queda brusca na carga, rejeitada pelo filtro, não vira falha.

> O filtro deixa a BT mais lisa, mas acrescenta atraso (a mediana de 5 equivale a ~2 s) e limita a
> velocidade aparente na carga. Leve isso em conta na sintonia e na leitura do RoR.

## Malha de controle

```
            ┌──────────── feedforward FOPDT: (SP − Tamb + τ·dSP/dt)/K ──────────┐
SP(t) ──►(+)─► PID (posicional, anti-windup por clamping, D na medição) ──►(+)─► sat 0..99 % ─► dimmer ─► planta
          ▲−                                                                                         │
          └──────────────────────── BT (MAX6675 + TempFilter, 1 Hz) ◄─────────────────────────────────┘
```

- O PID implementa a eq. (3) do TCC. A derivada é calculada sobre a medição para evitar picos
  quando o SP muda. A saída satura em 99 %, o mesmo teto do dimmer, para o anti-windup enxergar a
  saturação real.
- O **feedforward** usa o modelo da Fase 1 e resolve o erro de regime em rampa, que um PI sozinho
  não elimina numa planta tipo 0. `MODEL;0` (K = 0) desliga o feedforward.
- No **pré-aquecimento** (câmara vazia) o ganho estático é outro: na torra de 16/11/2026, 68 %
  seguravam 155 °C (K ≈ 1,92 °C/%), contra K ≈ 2,9 com grãos. Com o K da torra, o feedforward
  previa 45 % e o integrador levou ~150 s para cobrir os 22 % restantes. O PREHEAT usa
  `preheat_k` **por perfil** (HTST / MTMT / LTLT = 1,80 / 1,92 / 2,15 de fábrica): o K da câmara
  vazia cai com a vazão de ar e com a temperatura, e cada perfil tem o seu soprador (90 / 85 /
  80 %) e a sua carga (180 / 155 / 140 °C). Nas LTLT de 17/11/2026, 53–56 % seguravam ~141 °C
  (K ≈ 2,1); com o 1,92 do MTMT o feedforward pedia 60 %. Cada K é reaprendido no CHARGE do seu
  perfil (média com o valor anterior) e gravado com `SAVE` (chaves `pkH`, `pkM`, `pkL`). O do
  HTST é estimado (1,92·85/90) até o primeiro CHARGE.
- Ainda no PREHEAT o PID só integra com |SP − BT| ≤ 8 °C (`kPreheatIntegralBandC`). Na
  aproximação do degrau, a integral somada enquanto a resistência saía dos 99 % com erro de
  10–20 °C empurrava a BT 3–9 °C além do SP. Simulação com o FOPDT da câmara vazia ajustado aos
  logs (LTLT: K 2,35, τ 122 s, θ 7,6 s): overshoot de +6,9 °C (+6,75 e +9,25 medidos) para
  +2,1 °C com as duas mudanças. Da carga em diante não há banda, e o K da torra é o `model.k`.
- A potência pedida é linear em potência. `phase_angle.cpp` inverte a eq. (6) para achar o ângulo
  de disparo; `ZCOFF;<µs>` compensa o atraso do detector de zero do módulo.
- **Intertravamento do soprador** (`main.cpp`): com o soprador abaixo de `cfg::kMinSafeFanPct`
  (35 %) a resistência fica em 0 %, e ela só é liberada 2 s (`kFanSpinUpMs`) depois que o soprador
  passa do limiar. Enquanto o intertravamento segura a saída, o PID é reiniciado para não acumular
  integral. O monitor de segurança usa o mesmo limiar de 35 % para o `FAN_LOW`.

Valores padrão (usados se a NVS estiver vazia): `GAINS;1.6913;0.02621;0` e
`MODEL;2.8927;78.93;5.13;24` (identificação da Fase 1).

## Máquina de estados (RF-06)

```mermaid
stateDiagram-v2
  [*] --> IDLE
  IDLE --> PREHEAT: START
  PREHEAT --> DRYING: CHARGE (grãos na câmara)
  DRYING --> MAILLARD: BT ≥ dry_end (160 °C)
  MAILLARD --> DEVELOPMENT: armado (BT ≥ 185 °C, latch) e ≥ 2 estalos em 20 s
  MAILLARD --> DEVELOPMENT: fallback (BT ≥ 197–199 °C conforme o perfil, ou fim da curva)
  DEVELOPMENT --> COOLING: teto de DTR / cor alvo (L* ou matiz) / BT máx / DROP
  COOLING --> DONE: BT < 50 °C
  DONE --> PREHEAT: START
  IDLE --> STEP_TEST: STEP;pct
  IDLE --> MANUAL: MANUAL;pct ou OT1
  STEP_TEST --> COOLING: ABORT
  MANUAL --> COOLING: ABORT
  note right of DEVELOPMENT
    SP re-ancorado: BT(FC) + RoR_dev · t
    (reação ao evento do produto)
  end note
```

- Qualquer estado vai para `FAULT` quando o monitor de segurança acusa falha (resistência 0 %,
  soprador 100 %). `RESET` volta a `IDLE` só depois que a causa some (e com BT < 230 °C).
- `ABORT` em qualquer estado ativo vai direto para `COOLING` (motivo `ABORT`, sem evento `DROP`).
- `START` só é aceito em `IDLE`/`DONE`; no meio da torra ele é ignorado (não troca o perfil nem
  zera o RoR). Perfil desconhecido é recusado com aviso na serial.
- O arme do detector acústico é **travado** (latch) na `MAILLARD`: oscilações de ±1 °C em torno de
  185 °C não zeram a contagem. Estalos recebidos antes do arme são descartados.

### Carga e turning point na curva do perfil

A curva de cada perfil descreve a torra inteira, a partir da carga: o primeiro ponto é a
temperatura de carga e o vale do turning point faz parte do perfil, como nas curvas de
referência de torra (BT cai após a carga, passa por um mínimo e sobe com RoR que cresce e
depois decai até o FC). No MTMT: 155 °C na carga, 110 °C aos 75 s, 197 °C no FC (394 s).

Na DRYING, `SP(t) = curva(t) + (BT_carga − curva(0))·exp(−t/charge_tau_s)` com
`charge_tau_s` = 20 s: o SP parte da BT medida (sem degrau no erro) e a exponencial só corrige
a diferença de poucos graus entre a BT na carga e o início da curva. O feedforward usa a
inclinação da curva — inclusive a descida até o vale, que é pedida pelo perfil. Como a carga
pode ser mais quente que `dry_end_temp_c` (HTST: 180 °C × 155 °C), o DRY_END só vale depois do
vale da curva (`Profile::turningPointTime()`). O turning point medido aparece na análise
(`tp_time_s`, `tp_bt_c` em `analyze_roast.py`: mínimo da BT entre CHARGE e DRY_END).

Histórico: na torra de 16/11/2026 a curva começava em 100 °C com a BT em 153 °C e o PID zerou a
resistência por 17 s. Na de 17/11/2026 uma detecção de turning point em tempo real disparou aos
14 s (a leitura subiu 4 °C e depois caiu 19 °C) e o SP saltou de 104 para 153 °C; ela foi
removida. Na torra seguinte, com o SP convergindo para a curva antiga, a BT só desceu até
~136 °C — raso demais; o vale passou a ser desenhado no perfil.

### Por que re-ancorar o SP no first crack

Até o FC, o SP segue a curva do perfil. No instante do FC, o SP passa a partir da BT real naquele
momento e sobe com o RoR de desenvolvimento do perfil (limitado a `drop_max_bt_c`). O tempo de
desenvolvimento é calculado para atingir o DTR alvo: `t_dev = DTR · t_FC / (1 − DTR)`. Assim um
lote mais úmido, com FC mais tarde, recebe o desenvolvimento proporcional correto. Isso fecha a
malha em relação ao produto (seção 2.5.2).

### Critérios de corte na DEVELOPMENT

Avaliados a cada segundo, nesta ordem de prioridade:

1. `DROP` manual;
2. **DTR** teto atingido (`dtr_target`; nos perfis atuais é limite de segurança, o corte normal é pela cor);
3. **cor**: com `drop_l_star > 0` só o L\* conta (corta com L\* ≤ alvo); o matiz
   (`drop_hue_deg`) só é usado se o L\* estiver desativado. A cor precisa ficar no alvo por
   `drop_color_hold_s` (5 s) acumulados; fora do alvo o acumulado zera (`drop_color_decay = 0`) ou
   decai `drop_color_decay` s por segundo (1 nos perfis atuais, para tolerar a oscilação de L\* dos
   grãos girando). Câmera inválida zera o acumulado;
4. **BT máxima** do perfil (`drop_max_bt_c`).

### Perfis atuais (`profiles/*.json`)

Curvas baseadas em Debona (2021), tempos totais de projeto de 6 min 30 s, 8 min e 10 min; o fim
de cada torra é dado pela cor alvo (abaixo), não por um ponto final comum. A curva vai até o FC esperado e segue com a mesma inclinação por 30 a 45 s de margem; o
fim da curva é o fallback por tempo. O FC esperado sai do balanço
`T_FC = 210 − RoR_dev · t_dev`, com `t_dev = DTR · t_total`.

| Perfil | Curva (carga → vale → FC esperado → fim) | Carga | Soprador | RoR dev. | DTR | Arme / fallback FC | Corte por cor | BT máx |
|---|---|---|---|---|---|---|---|---|
| HTST | 180 → 127 °C @ 60 s → 199 °C @ 332 s → 205 °C @ 362 s | 180 °C | 90 % | 6 °C/min | teto 0,25 | 185 / 199 °C | L\* ≤ 29 (clara, ~28 final), DTR ≥ 4 % | 215 °C |
| MTMT | 155 → 110 °C @ 75 s → 197 °C @ 394 s → 202 °C @ 424 s | 155 °C | 85 % | 9,2 °C/min | teto 0,26 | 185 / 199 °C | L\* ≤ 25 (média), DTR ≥ 10 % | 218 °C |
| LTLT | 140 → 105 °C @ 85 s → 196 °C @ 468 s → 202 °C @ 513 s | 140 °C | 80 % | 6,2 °C/min | teto 0,40 | 185 / 197 °C | L\* ≤ 22 (escura), DTR ≥ 10 % | 222 °C |

RoR da curva após o vale (°C/min): HTST 19 → 23 → 16 → 13 → 11,5; MTMT 16 → 21 → 19 → 15 → 12;
LTLT 14 → 19 → 17 → 14 → 10. A profundidade do vale escala com (carga − ambiente): ~29 % da
diferença. Os instantes do vale (60 / 75 / 85 s) são de projeto e devem ser conferidos em
bancada com `tp_time_s`.

Comuns: soprador 100 % no resfriamento. Fim da secagem: 155 / 158 / 160 °C.

**Cor alvo por perfil: clara, média e escura.** O L\* final acompanha a BT final, não o DTR:
nas torras MTMT e LTLT de 17/11/2026 o L\* caiu ≈ 0,5 por °C nos dois perfis, e a LTLT cortada por
DTR 22 % (207,75 °C) saiu com L\* 25,3, a mesma cor da MTMT (25,0 com DTR 18 %). Com o DTR como
critério principal os três perfis sairiam com a mesma cor. Por isso a **cor é o critério de corte**
e o `dtr_target` virou **teto** de segurança: HTST clara (dispara em L\* ≤ 29 para terminar perto
de 28), MTMT L\* ≤ 25 (média, ≈ 210 °C, calibrado na MTMT de 17/11/2026) e LTLT L\* ≤ 22 (escura),
com tetos de DTR 25 / 26 / 40 %. A cor só é aceita depois de um DTR mínimo (4 % no HTST, 10 % nos
outros; ver abaixo), e o HTST desacelera para 6 °C/min após o FC. No HTST o L\* cai ~0,1 por segundo perto do FC
(0,05–0,07 no MTMT e no LTLT), e a confirmação da cor (5 s no alvo, 3 leituras novas) leva ~10 s:
o gatilho fica 1 L\* acima da cor final desejada. Na primeira HTST (17/11/2026 21:38) o grão
chegou a L\* 28 a 199,75 °C, ~4 °C antes da relação L\*–BT do MTMT e do LTLT.

**Fallback do FC logo acima do FC real de cada perfil: HTST 199, MTMT 199, LTLT 197 °C.** O FC
acústico saiu a 191–198 °C, e o operador ouviu os primeiros estalos a 198 °C na HTST e perto de
190 °C nas LTLT. Nas LTLT de 17/11 (20:31 e 21:09) e na HTST os estalos ficaram abaixo do ruído
da sala e o FC veio do fallback antigo, a 202 °C (HTST) ou no fim da curva (LTLT, ~202 °C). Como o
DTR mínimo do corte por cor conta a partir do FC, um fallback tardio atrasa o corte: na HTST ele
segurou o corte por 42 s e o grão terminou em L\* 24 em vez de 28. Um fallback abaixo do FC real
(195 °C foi testado) marcaria o FC antes dos estalos e tiraria a chance do microfone; logo acima,
o microfone tem a janela do FC real e, se falhar, o atraso é de poucos segundos. Os tetos de DTR
(25 / 26 / 40 %) não devem cortar antes da cor quando o FC é detectado cedo.

**DTR mínimo do corte por cor por perfil** (`color_min_dtr`): 4 % no HTST, 10 % no MTMT e no
LTLT. Na HTST de 17/11/2026 o grão já estava em L\* ~29–30 no FC real (198 °C); com 10 % de
desenvolvimento ele chegaria a L\* ~25, a mesma cor da média. Para a cor clara, o HTST aceita o
corte com 4 % (reaplicando a lógica ao log, com o FC a 198 °C: corte aos 347 s, L\* 28,1, DTR
4,3 %). É um desenvolvimento curto, característico de torra clara de alta temperatura, e deve ser
discutido na avaliação sensorial.

## Segurança (RNF-03)

| Falha | Condição | Ação |
|---|---|---|
| `OVERTEMP` | BT > 250 °C | resistência 0 %, soprador 100 %, trava |
| `TC_OPEN` | bit D2 do MAX6675 em 2 leituras seguidas (termopar desconectado) | idem |
| `TC_STALE` | 5,5 s sem leitura aceita pelo `TempFilter` | idem |
| `NO_ZERO_CROSS` | resistência comandada e 500 ms sem pulso de zero | idem |
| `FAN_LOW` | resistência ligada com soprador < 35 % por 3 s | idem (protege a resistência) |
| watchdog | `ControlTask` travada por 5 s | reinício do ESP32 |

Além disso: o intertravamento do soprador corta a resistência antes do `FAN_LOW`, sem pulsos de
zero o timer não dispara o TRIAC, e há o fusível térmico no hardware.

## Detector de first crack (RF-04)

- ADC1 (GPIO36) via I2S/DMA, taxa pedida 87,5 kHz. No modo ADC interno do ESP32 a taxa real
  difere da configurada (≈ 86,8 kHz medidos); a `AudioTask` mede a taxa efetiva a cada 2 s e
  reconfigura o detector quando ela muda mais de 3 % (só fora da torra). `STATUS` mostra `fs_medida`.
- Blocos de 512 amostras (≈ 5,9 ms), FFT de 512 pontos (≈ 170 Hz por bin) com **50 % de
  sobreposição**, janela de Hann (eq. 5) e FFT radix-2 própria (`fft.cpp`).
- Estalo = energia em 2–5 kHz acima de `threshold` × piso adaptativo **e** aumento relativo nos
  agudos maior que `band_over_low` × aumento nos graves (40–1500 Hz). A segunda condição rejeita
  batidas de grão e trancos do motor. Período refratário de 0,45 s.
- Piso de ruído: média dos primeiros quadros (≥ 1,5 s) e depois média móvel exponencial
  (`noise_alpha` = 0,05 por quadro); com energia alta contínua ele adapta 20× mais devagar.
- O detector só roda em `DRYING`/`MAILLARD`/`DEVELOPMENT` e é reiniciado a cada torra. A FSM só
  aceita estalos depois do arme (BT ≥ 185 °C nos três perfis) e exige ≥ 2 em 20 s (`FsmConfig`).
  Valores ajustados pela torra de 15/11/2026: no início do FC de um lote de 30 g os estalos vêm
  espaçados de 5 a 17 s. O arme desceu de 190 para 185 °C depois da LTLT de 17/11/2026, que perdeu
  um estalo a 189,75 °C (snr 10,1), 2 s antes do arme; nos logs de 16 e 17/11 o snr entre 185 e
  190 °C só passou do limiar em sequências de estalos reais. Com só 2 estalos, um falso
  positivo pesa mais: o `threshold` do detector precisa manter `pops = 0` antes do arme.
- Parâmetros em campo: `CRACK;<threshold>;<band_over_low>` e `SAVE`. Mudar o `CRACK` durante a
  torra reinicia o piso de ruído (≈ 1,5 s sem detecção).
- A coluna `snr` do log traz o **pico** da relação banda/piso no último segundo, comparável ao
  `threshold`.

## Visão (RF-05)

- A ESP32-CAM captura quadros QVGA RGB565 continuamente. A média da ROI (amostrando 1 de cada 2
  pixels em x e y) descarta pixels estourados (> 245) e muito escuros (< 15, ou seja V < 0,06 —
  grãos escuros com V ≈ 0,3 continuam aproveitados); `valid_frac` é a fração aproveitada.
- Quadros com `valid_frac ≥ 0,2` entram numa janela fixa de 1 s; com 4 ou mais, o quadro mais claro
  e o mais escuro (L\*) são descartados antes da média em RGB. HSV e CIELAB são calculados uma vez
  por janela e a linha `$CAM` sai a 1 Hz, como a malha de controle.
- Janela sem quadro válido (`n_ok = 0`, *frame_nok*) repete a cor da última janela válida: o
  controlador mantém a leitura e a FSM só pausa o critério de cor.
- Conversão para HSV e CIELAB (D65). **L\*** é o critério principal de corte; o matiz fica como
  alternativa e registro.
- Todos os parâmetros do sensor (AWB, AEC, AGC, exposição, ganho, brilho, contraste, saturação,
  correções e LED) ficam numa tabela única usada pelos comandos UART, pela interface web, pela NVS
  (namespace `camtune`) e pelo `INFO`.
- AWB, AEC e AGC devem ficar **travados** durante a torra (`LOCK` ou exposição fixa com `EXP`),
  porque correção automática falsearia a evolução da cor. Se a configuração salva tiver `aec=1`, a
  câmera faz automático por 3 s e trava a cada boot.
- No controlador, `cam_ok = 0` só quando não chega leitura válida por 5 s (câmera parada, UART
  caída ou ROI sem pixels úteis de forma persistente) — e aí o critério de cor é zerado. Uma janela
  vazia isolada não derruba `cam_ok`.
- Na torra de 16/11/2026 faltaram leituras em 24,7 % dos segundos com o soprador ligado e em 0,4 %
  com ele desligado (pior no resfriamento, soprador a 100 %): o problema é elétrico, ligado ao motor
  do soprador, e não de configuração. Na de 17/11/2026: 41 linhas corrompidas (`cam_bad`), nenhum
  reinício (`cam_rst = 0`) e nenhuma janela sem quadro — a câmera mede bem; o ruído entra no cabo
  da UART. As colunas `cam_bad` e `cam_rst` e a linha `# cam boot` no
  `STATUS` separam linha corrompida na UART de reinício da câmera por queda de 5 V.
- Interface web de ajuste (`CAM_WIFI_DEBUG=1`): rede `torrador-cam`, página `http://192.168.4.1/`
  com vídeo ao vivo (porta 81, `/stream`), ROI arrastável, histograma, valores medidos, controles de
  todos os parâmetros, travar/salvar e foto em JPEG (`/snap`).

## Protocolos

### Câmera → controlador (UART, 115200 8N1)
`$CAM,<ms>,<H>,<S>,<V>,<L>,<a>,<b>,<frac_valida>,<n_ok>,<n_tot>*HH`, com checksum XOR no estilo
NMEA. `n_ok` = quadros válidos usados na janela de 1 s, `n_tot` = quadros capturados. O formato
antigo, sem os dois últimos campos, ainda é aceito.
Linhas que começam com `#` são respostas da câmera (ex.: `INFO`) e aparecem no `STATUS`. No boot
a câmera envia `# cam boot reset=<motivo>` (ex.: `BROWNOUT`).

### Controlador → câmera
`CAM:<comando>` na USB é repassado pela UART2: `LOCK`, `EXP;<aec>;<agc>`, `ROI;x;y;w;h`
(frações 0..1), `LED;<pct>`, `SET;<parâmetro>;<valor>` (qualquer item da tabela, ex.:
`SET;WB_MODE;3`), `SAVE`, `INFO`.

### USB: modo LOG (padrão)
Cabeçalho `H,...` e uma linha `D,...` por segundo:
`t_ms,state,bt,sp,ror,heater,fan,hue,sat,val,L,a,b,cam_ok,pops,armed,snr,event,drop,roast_s,dev_s,dtr,fc_s,fault,cam_n,cam_ntot,cam_vf,cam_link_ms,cam_bad,cam_rst`

As cores (`hue`…`b`) são sempre a última leitura válida. Diagnóstico da câmera:

| Sintoma no log | Causa |
|---|---|
| `cam_n = 0` com `cam_ntot > 0` | quadros capturados, mas sem pixels úteis (ROI/exposição/LED) |
| `cam_n = 0` com `cam_ntot = 0` | a câmera não capturou nada na janela (travada, `LOCK`, vídeo web disputando o sensor) |
| `cam_link_ms > 1500` ou `-1` | linhas `$CAM` não chegam (fiação, alimentação, câmera reiniciando) |
| `cam_bad` aumenta | linhas chegaram corrompidas: ruído na UART (cabo, GND, soprador) |
| `cam_rst` aumenta | a câmera reiniciou; o motivo fica no `STATUS` (`BROWNOUT` = queda de 5 V) |
| `cam_ok = 0` | nenhuma leitura válida há 5 s: falha real |

### USB: modo ARTISAN (`MODE;ARTISAN`)
Emulação TC4. No Artisan: *Config → Device → TC4*, 115200 baud, canais `CHAN;1200`.
`READ` → `Tamb,SP,BT,potência,matiz`, ou seja: ET = SP, BT = BT, canais extras 3 e 4 =
potência [%] e matiz [°] (*Extra Devices → TC4 34*). `OT1` = potência manual,
`OT2` = soprador. No modo Artisan os eventos não são enviados; o registro completo
com eventos fica no modo LOG.

### Comandos (os dois modos)
`START;<HTST|MTMT|LTLT>`, `CHARGE`, `DROP`, `ABORT`, `RESET`, `STEP;<pct>`, `MANUAL;<pct>`,
`FAN;<pct>` (`FAN` sem valor = automático), `GAINS;kp;ki;kd`, `MODEL;K;tau;theta;Tamb`,
`CRACK;thr;b/l`, `ZCOFF;<us>`, `SAVE`, `STATUS`, `HELP`, `MODE;<LOG|ARTISAN>`,
`CAM:<comando da câmera>`. Separador `;` (também aceita espaço); maiúsculas e minúsculas tanto faz.
`SAVE` grava na NVS: ganhos, modelo, parâmetros do crack, `ZCOFF`, último perfil e modo.
