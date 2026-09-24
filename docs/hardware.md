# Hardware: ligações, lista de materiais e segurança

> ⚠️ **Rede elétrica (127/220 V CA).** O módulo dimmer, a resistência e a
> pipoqueira trabalham com tensão da rede. Nunca manuseie a placa energizada,
> use caixa isolante, fusível na entrada de fase e aterramento da carcaça
> metálica. Instale um **fusível térmico (ex.: 240 °C) em série com a
> resistência** como proteção independente do firmware. A maioria das
> pipoqueiras já tem um: mantenha-o.

## Visão geral: dois ESP32

| Placa | Função | Firmware |
|---|---|---|
| ESP32 DevKit v1 (30 pinos) | Controle: termopar, PID, dimmer, soprador, microfone/FFT, FSM, USB com o PC/Artisan | `firmware/src/controller` (`pio run -e controller`) |
| ESP32-CAM (módulo ESP32-S + sensor **OV3660**, pinagem AI-Thinker) | Visão: cor média dos grãos (HSV + CIELAB) enviada por UART | `firmware/src/camera` (`pio run -e camera`) |

As duas placas se falam por UART (115200 8N1) e precisam de **GND comum**.

## Pinagem do controlador (ESP32 DevKit v1)

| Função | GPIO | Liga em | Observações |
|---|---|---|---|
| MAX6675 SCK | 18 | SCK do módulo | SPI por software |
| MAX6675 CS | 5 | CS | |
| MAX6675 SO | 19 | SO | |
| Zero-cross | 27 | Z-C do módulo dimmer | entrada com interrupção |
| Gate do TRIAC | 26 | PSM/Gate do dimmer | pulso de 100 µs |
| Microfone | 36 (VP) | OUT analógico do módulo | ADC1_CH0, via I2S/DMA a 16 kHz |
| Ponte H IN1 (PWM) | 32 | IN1 | 20 kHz, 10 bits |
| Ponte H IN2 | 33 | IN2 | fica em 0 (um sentido) |
| UART2 RX ← câmera | 16 | U0TXD (GPIO1) da ESP32-CAM | dados de cor |
| UART2 TX → câmera | 17 | U0RXD (GPIO3) da ESP32-CAM | comandos `CAM:...` |
| Botão | 0 (BOOT) | botão da própria placa | curto: avança · longo (>2 s): aborta |
| LED | 2 | LED da placa | aceso = resistência ligada · piscando = falha |
| 3V3 / GND | — | MAX6675, microfone, lógica do dimmer | |

Alimentação dos módulos:
- **MAX6675**: 3,3 V (funciona de 3 a 5,5 V; em 3,3 V os níveis já são compatíveis com o ESP32).
- **Dimmer AC** (RobotDyn ou similar): lógica em 3,3 V. O lado de potência fica isolado por optoacoplador.
- **Microfone** (módulo com pré-amplificador, ex.: MAX4466 ou MAX9814): **3,3 V**, para que a saída
  (centrada em VCC/2) nunca passe da faixa do ADC. Ajuste o ganho para que o ruído do soprador
  fique bem abaixo da saturação.
- **Ponte H**: lógica em 3,3/5 V; potência vem da **fonte chaveada 12 V**, independente da rede do
  dimmer (seção 3.3 do TCC). Com L298N, use PWM de 1 a 5 kHz (`cfg::kFanPwmHz`). Com BTS7960 ou
  módulos MOSFET, 20 kHz não é audível e não interfere no microfone.
- **ESP32-CAM**: 5 V estável, ≥ 500 mA (picos da câmera derrubam fontes fracas).

## Ligação da câmera (ESP32-S + OV3660)

| ESP32-CAM | Liga em |
|---|---|
| 5V / GND | fonte 5 V / GND comum com o DevKit |
| U0TXD (GPIO1) | GPIO16 do DevKit |
| U0RXD (GPIO3) | GPIO17 do DevKit |
| GPIO4 (LED) | LED da placa: iluminação (brilho por `CAM:LED;<pct>`) |

**Gravação**: a UART0 da câmera é a mesma usada para gravar o firmware. Desconecte os fios do
DevKit, grave pelo adaptador USB-serial (FTDI) com GPIO0 em GND e depois religue.

**Montagem óptica**: câmera fora da câmara quente, a ~15 cm do vidro (seção 3.4.3), sem
receber fumaça direta. A iluminação precisa ser constante e a única fonte relevante: cubra a
região para bloquear a luz ambiente, ou use um anel de LED fixo. Posicione a ROI com
`-DCAM_WIFI_DEBUG=1` (rede `torrador-cam`, página `http://192.168.4.1/`).

## Esquema de blocos (equivalente à Figura 2 do TCC)

```mermaid
flowchart LR
  AC[Rede CA] --> DIM[Dimmer TRIAC\n+ zero-cross] --> RES[Resistência NiCr]
  RES -.calor.-> CAM[(Câmara de leito\nfluidizado 50 g)]
  TC[Termopar K] --> MAX[MAX6675] -->|SPI| ESP[ESP32 DevKit\nCore1: PID/FSM\nCore0: FFT]
  MIC[Microfone + pré] -->|ADC1/I2S| ESP
  ESP -->|gate| DIM
  DIM -->|ZC| ESP
  ESP -->|PWM| HB[Ponte H] --> MOT[Motor soprador 12 V]
  PSU[Fonte 12 V] --> HB
  CAMB[ESP32-S + OV3660] -->|UART HSV/LAB| ESP
  ESP <-->|USB| PC[PC: Artisan / logger Python]
  CAM -.imagem.-> CAMB
  CAM -.som.-> MIC
  CAM -.temperatura.-> TC
```

## Lista de materiais

Quadro 4 do TCC, com a ponte H acrescentada (ela aparece no diagrama de blocos, mas não estava no orçamento):

| # | Item | Qtd | R$ unit. | R$ |
|---|---|---|---|---|
| 1 | Pipoqueira elétrica (base mecânica e câmara de convecção) | 1 | 150,00 | 150,00 |
| 2 | ESP32 DevKit v1 | 1 | 45,00 | 45,00 |
| 3 | ESP32-CAM (ESP32-S + OV3660) | 1 | 65,00 | 65,00 |
| 4 | Termopar tipo K com bainha inox | 1 | 25,00 | 25,00 |
| 5 | Módulo MAX6675 | 1 | 20,00 | 20,00 |
| 6 | Módulo microfone de eletreto com pré-amplificador | 1 | 20,00 | 20,00 |
| 7 | Módulo dimmer AC (TRIAC + zero-cross) | 1 | 55,00 | 55,00 |
| 8 | Fonte chaveada 12 V / 5 A | 1 | 45,00 | 45,00 |
| 9 | Insumos (fios, conectores, solda, fenolite) | 1 | 35,00 | 35,00 |
| 10 | Café arábica verde peneira 16+ (kg) | 3 | 60,00 | 180,00 |
| 11 | **Ponte H** (BTS7960 ou L298N) — *acréscimo* | 1 | ~30,00 | ~30,00 |
| 12 | Fusível térmico 240 °C + porta-fusível — *recomendado* | 1 | ~10,00 | ~10,00 |
| | **Total** | | | **≈ 680,00** |

Eletrônica e sensores (itens 2 a 9, 11 e 12): ≈ R$ 350, dentro do teto de R$ 600 do **RNF-05**.
