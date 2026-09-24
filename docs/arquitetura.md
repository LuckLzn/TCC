# Arquitetura do software

## Camadas (seção 3.2 do TCC)

1. **Física**: planta térmica, sensores e atuadores.
2. **Controle**: firmware do ESP32 DevKit (PID, FSM, DSP) e firmware da câmera (visão).
3. **Supervisão**: Artisan Scope (protocolo TC4) ou `tools/serial_logger.py` (CSV) + análise em Python/MATLAB.

## Organização do código

```
firmware/lib/roaster_core   lógica pura em C++ (sem Arduino), testada no PC
firmware/src/controller     drivers + tarefas FreeRTOS do DevKit
firmware/src/camera         captura e cor na placa da câmera
firmware/test               testes Unity (pio test -e native), inclusive malha fechada simulada
tools/                      logger, identificação, sintonia, simulação, métricas
matlab/                     equivalentes em MATLAB da identificação e sintonia
profiles/                   perfis HTST/MTMT/LTLT em JSON -> default_profiles.h
```

A separação entre `roaster_core` (lógica) e `src/` (hardware) permite testar
PID, FSM, detector de crack, protocolos e segurança no PC, sem o torrador
(etapa descendente do Modelo em V, verificada antes da integração).

## Tarefas e núcleos (RNF-04)

| Tarefa | Núcleo | Prioridade | Período | Função |
|---|---|---|---|---|
| `ControlTask` | 1 | 5 | 1 s (`vTaskDelayUntil`) | MAX6675 → RoR → segurança → FSM → PID+FF → dimmer/soprador → telemetria |
| `CommTask` | 1 | 2 | 10 ms | USB: Artisan (TC4) ou LOG CSV; comandos |
| `AudioTask` | 0 | 4 | 32 ms (bloco de 512 amostras) | I2S-ADC 16 kHz → Hann → FFT → detector de estalos |
| `CamRxTask` | 0 | 3 | 10 ms | UART2: linhas `$CAM` da câmera |
| `loop()` | 1 | 1 | 20 ms | botão BOOT |
| ISR zero-cross / timer 50 µs | — | — | 120 Hz / 20 kHz | disparo do TRIAC |

A `ControlTask` é registrada no *task watchdog* (5 s): se travar, o ESP32
reinicia e o gate do TRIAC volta a nível baixo (resistência desligada).

## Malha de controle

```
            ┌──────────── feedforward FOPDT: (SP − Tamb + τ·dSP/dt)/K ──────────┐
SP(t) ──►(+)─► PID (posicional, anti-windup por clamping, D na medição) ──►(+)─► sat 0..100 % ─► dimmer ─► planta
          ▲−                                                                                          │
          └────────────────────────────── BT (MAX6675, 1 Hz) ◄──────────────────────────────────────────┘
```

- O PID implementa a eq. (3) do TCC. A derivada é calculada sobre a medição para evitar picos quando o SP muda.
- O **feedforward** usa o modelo da Fase 1 e resolve o erro de regime em rampa, que um PI sozinho
  não elimina numa planta tipo 0. Na simulação, sem ele o SIMC não atende o RNF-01; com ele, atende com folga.
- A potência pedida é linear em potência. `phase_angle.cpp` inverte a eq. (6) para achar o ângulo de disparo.

## Máquina de estados (RF-06)

```mermaid
stateDiagram-v2
  [*] --> IDLE
  IDLE --> PREHEAT: START
  PREHEAT --> DRYING: CHARGE (grãos na câmara)
  DRYING --> MAILLARD: BT ≥ dry_end (160 °C)
  MAILLARD --> DEVELOPMENT: BT ≥ 190 °C e ≥ 3 estalos em 10 s
  MAILLARD --> DEVELOPMENT: fallback (BT ≥ limite ou fim da curva)
  DEVELOPMENT --> COOLING: DTR alvo / cor alvo / BT máx / DROP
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

Qualquer estado vai para `FAULT` quando o monitor de segurança acusa falha
(resistência 0 %, soprador 100 %). `RESET` volta a `IDLE` só depois que a causa some.

### Por que re-ancorar o SP no first crack

Até o FC, o SP segue a curva do perfil. No instante do FC detectado, o SP
passa a partir da BT real naquele momento e sobe com o RoR de desenvolvimento
do perfil. O tempo de desenvolvimento é calculado para atingir o DTR alvo:
`t_dev = DTR · t_FC / (1 − DTR)`. Assim um lote mais úmido, com FC mais tarde,
recebe o desenvolvimento proporcional correto. Isso fecha a malha em relação ao
produto (seção 2.5.2).

## Segurança (RNF-03)

| Falha | Condição | Ação |
|---|---|---|
| `OVERTEMP` | BT > 250 °C | resistência 0 %, soprador 100 %, trava |
| `TC_OPEN` | bit D2 do MAX6675 (termopar desconectado) | idem |
| `TC_STALE` | 3 s sem leitura válida | idem |
| `NO_ZERO_CROSS` | resistência comandada e 500 ms sem pulso de zero | idem |
| `FAN_LOW` | resistência ligada com soprador < 40 % por 3 s | idem (protege a resistência da pipoqueira) |
| watchdog | `ControlTask` travada por 5 s | reinício do ESP32 |

Além disso: sem pulsos de zero o timer não dispara o TRIAC, e há o fusível térmico no hardware.

## Detector de first crack (RF-04)

- ADC1 a 16 kHz via I2S/DMA, blocos de 512 amostras (32 ms), analisados com **50 % de sobreposição**.
- Janela de Hann (eq. 5) e FFT radix-2 própria (`fft.cpp`).
- Estalo = energia em 2–5 kHz acima de `threshold` × piso adaptativo **e** aumento relativo
  nos agudos maior que `band_over_low` × aumento nos graves (40–1500 Hz). A segunda condição rejeita
  batidas de grão e trancos do motor. Um período refratário de 80 ms evita contar o mesmo estalo duas vezes.
- A FSM só aceita estalos com BT ≥ 190 °C e exige ≥ 3 em 10 s (seção 3.5.3).
- Parâmetros ajustáveis em campo: `CRACK;<threshold>;<band_over_low>` e `SAVE`.
- Com o comando `STATUS` aparece a taxa de amostragem **medida**. A coluna `snr` do log mostra a relação da banda.

## Visão (RF-05)

- A placa da câmera captura em QVGA RGB565 a 2 Hz. A média da ROI descarta pixels estourados
  (reflexo no vidro) e muito escuros.
- Conversão para HSV (matiz, que é o indicador principal) e CIELAB (L\*, que é a medida
  colorimétrica usual de grau de torra).
- AWB, AEC e AGC são **travados** depois do ajuste inicial (`LOCK`) ou fixados manualmente (`EXP`),
  porque correção automática durante a torra falsearia a evolução da cor.
- A cor de corte é opcional por perfil (`drop_hue_deg`). Por padrão ela é só registrada: os
  limiares precisam vir dos ensaios (Fase 4).

## Protocolos

### Câmera → controlador (UART, 115200)
`$CAM,<ms>,<H>,<S>,<V>,<L>,<a>,<b>,<frac_valida>*HH`, com checksum XOR no estilo NMEA.

### USB: modo LOG (padrão)
Cabeçalho `H,...` e uma linha `D,...` por segundo:
`t_ms,state,bt,sp,ror,heater,fan,hue,sat,val,L,a,b,cam_ok,pops,armed,snr,event,drop,roast_s,dev_s,dtr,fc_s,fault`

### USB: modo ARTISAN (`MODE;ARTISAN`)
Emulação TC4. No Artisan: *Config → Device → TC4*, 115200 baud, canais `CHAN;1200`.
`READ` → `Tamb,SP,BT,potência,matiz`, ou seja: ET = SP, BT = BT, canais extras 3 e 4 =
potência [%] e matiz [°] (*Extra Devices → TC4 34*). `OT1` = potência manual,
`OT2` = soprador. No modo Artisan os eventos não são enviados; o registro completo
com eventos fica no modo LOG.

### Comandos (os dois modos)
`START;<perfil>`, `CHARGE`, `DROP`, `ABORT`, `RESET`, `STEP;<pct>`, `MANUAL;<pct>`, `FAN;<pct>`,
`GAINS;kp;ki;kd`, `MODEL;K;tau;theta;Tamb`, `CRACK;thr;b/l`, `ZCOFF;<us>`, `SAVE`,
`STATUS`, `HELP`, `MODE;<LOG|ARTISAN>`, `CAM:<comando da câmera>`.
