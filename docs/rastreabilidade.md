# Matriz de rastreabilidade: Modelo em V

Cada requisito do Quadro 1 do TCC aparece ligado à implementação e à
verificação correspondente: teste automatizado no PC (lado esquerdo do V,
antes do hardware) e ensaio experimental (lado direito do V).

| Requisito | Implementação | Verificação automatizada (PC) | Verificação experimental |
|---|---|---|---|
| **RF-01** Lote fixo de 50 g | perfis dimensionados para 50 g; `fan_roast_pct` por perfil | — | Fase 1: fluidização estável com 50 g; Fase 4: 50 g pesados |
| **RF-02** Homogeneidade de movimentação/temperatura | leito fluidizado (matriz de decisão); PWM do soprador (`fan.cpp`) | — | Fase 2: inspeção visual pela câmera; dispersão da cor final entre grãos |
| **RF-03** RoR em tempo real | `ror.cpp` (regressão linear, janela de 30 s); coluna `ror` do log | `test_ror_profile` | Fase 3: comparação com o RoR do Artisan |
| **RF-04** FFT para o first crack | `fft.cpp`, `crack_detector.cpp`, `audio.cpp`, `AudioTask` (Core 0) | `test_crack` (estalos sintéticos, ruído do soprador, batidas graves, fronteira de bloco) | Fase 4: taxa de acerto vs. anotação manual (`batch_stats.py`) |
| **RF-05** Visão por ROI em HSV e LAB | `firmware/src/camera/main.cpp`, `color.cpp`, `cam_link.cpp` | `test_phase_color` (HSV, LAB, RGB565, ROI), `test_protocols` | Fase 2: evolução de H e L*; Fase 4: cor final μ/σ/CV |
| **RF-06** FSM com gatilhos multissensoriais | `fsm.cpp`; SP re-ancorado no FC; corte por DTR/cor/BT | `test_fsm`, `test_closed_loop` | Fase 3/4: sequência de eventos no log |
| **RF-07** Telemetria para o Artisan | `commands.cpp` (TC4), `CommTask`; modo LOG em CSV | `test_protocols` (READ/CHAN/OT1/OT2) | Fase 3: Artisan conectado e registrando |
| **RNF-01** Erro de rastreamento ≤ 1,5 °C | PID + anti-windup + feedforward FOPDT (`pid.cpp`) | `test_closed_loop` (erro médio ≤ 1,5 °C nos 3 perfis; robustez a ±20 % de erro de modelo) | Fase 4: `analyze_roast.py` (IAE, erro médio/máximo) |
| **RNF-02** PID e aquisição a 1 Hz | `ControlTask` com `vTaskDelayUntil(1000 ms)` | simulações com Ts = 1 s | Fase 3: intervalo entre linhas `D` do log |
| **RNF-03** Corte de emergência (>250 °C, termopar aberto) | `safety.cpp` + watchdog + FSM `FAULT`; fusível térmico | `test_safety`, `test_fsm` | Fase 3: testes de falha provocada (procedimentos.md) |
| **RNF-04** Controle no Core 1, DSP no Core 0 | `xTaskCreatePinnedToCore` em `main.cpp` | — | Fase 3: período da `ControlTask` estável com o áudio ativo |
| **RNF-05** Custo eletrônico < R$ 600 | lista de materiais em `hardware.md` (≈ R$ 350) | — | notas fiscais |

## Critérios da seção 3.5.4 → ferramenta

| Critério | Como é calculado | Ferramenta |
|---|---|---|
| a) Erro de rastreamento (IAE) | eq. (7): Σ\|SP−BT\|·Ts nas fases de torra, após 60 s da carga | `analyze_roast.py` |
| b) Repetibilidade lote a lote | μ, σ, CV de perda de massa, cor (H, L*), tempo até o FC, tempo total | `batch_stats.py` |
| c) Taxa de sucesso na detecção | FC acústico (não fallback) a até ±15 s da anotação do operador | `batch_stats.py --tol` |
| d) DTR | (t_drop − t_FC) / t_drop | `analyze_roast.py` / `batch_stats.py` |

## Observações sobre o texto do TCC 1

Pontos para ajustar no TCC 2, sem mudar o escopo:

1. **RNF-01**: o IAE é uma integral (°C·s) e não tem como ser "±1,5 °C". Sugestão: *erro absoluto
   médio ≤ 1,5 °C em regime*, com o IAE reportado como índice complementar.
2. **Ponte H**: aparece no diagrama de blocos, mas não no Quadro 4 nem no texto (que fala em motor
   direto em 12 V). O projeto a adota para controlar o fluxo de ar (fluidização e resfriamento).
3. **Visão**: o texto diz que a câmera roda no Core 0 do ESP32 principal. Na prática a ESP32-CAM é
   **outro ESP32** (ESP32-S + OV3660) e processa a imagem sozinha, enviando só os números de cor.
   Isso mantém o RNF-04 (Core 0 do DevKit fica com a FFT) e evita trafegar imagens.
4. **Sensor**: o texto cita OV2640, mas a placa usada tem **OV3660**. O firmware detecta e aceita os dois.
5. **Câmara**: o texto alterna entre "vidro" e "acrílico". Acrílico não resiste a 200+ °C; use vidro
   borossilicato.
6. **RF-05**: pede LAB e HSV. O firmware entrega os dois (H, S, V, L*, a*, b*).
7. **Crack armado a 190 °C + 3 estalos/10 s** (seção 3.5.3): implementado. Também há um *fallback*
   por temperatura ou fim da curva, e ele é contado como falha de detecção na métrica c).
