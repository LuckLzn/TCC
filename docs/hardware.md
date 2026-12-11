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
| ESP32-CAM (módulo ESP32-S + sensor **OV3660**, pinagem AI-Thinker) | Visão: cor média dos grãos (HSV + CIELAB) enviada por UART; interface web de ajuste | `firmware/src/camera` (`pio run -e camera`) |

As duas placas se falam por UART (57600 8N1) e precisam de **GND comum**.

## Pinagem do controlador (ESP32 DevKit v1)

Fonte da verdade: `firmware/src/controller/config.h`.

| Função | GPIO | Liga em | Observações |
|---|---|---|---|
| MAX6675 SCK | 18 | SCK do módulo | SPI por software |
| MAX6675 CS | 5 | CS | |
| MAX6675 SO | 19 | SO | |
| Zero-cross | 27 | Z-C do módulo dimmer | entrada com interrupção (borda de subida) |
| Gate do TRIAC | 26 | PSM/Gate do dimmer | pulso de 100 µs; potência limitada a 99 % |
| Microfone | 36 (VP) | OUT analógico do módulo | ADC1_CH0, via I2S/DMA (~87 kHz), atenuação 11 dB |
| Soprador (PWM) | 32 | LED do optoacoplador TIL111 (via resistor) | LEDC canal 0, 500 Hz, 10 bits |
| UART2 RX ← câmera | 16 | U0TXD (GPIO1) da ESP32-CAM | linhas `$CAM` |
| UART2 TX → câmera | 17 | U0RXD (GPIO3) da ESP32-CAM | comandos `CAM:...` |
| Botão | 0 (BOOT) | botão da própria placa | curto: avança · longo (> 2 s): aborta |
| LED | 2 | LED da placa | aceso = resistência ligada · piscando = falha |
| 3V3 / GND | — | MAX6675, microfone, lógica do dimmer | |

Alimentação e acionamento:
- **MAX6675**: 3,3 V (funciona de 3 a 5,5 V; em 3,3 V os níveis já são compatíveis com o ESP32).
- **Dimmer AC** (RobotDyn ou similar): lógica em 3,3 V. O lado de potência fica isolado por optoacoplador.
- **Microfone** (módulo com pré-amplificador, ex.: MAX4466 ou MAX9814): **3,3 V**, para que a saída
  (centrada em VCC/2) nunca passe da faixa do ADC. Ajuste o ganho para que o ruído do soprador
  fique bem abaixo da saturação.
- **Soprador**: motor CC de 20 V acionado por **MOSFET IRLZ44N** (canal N, chaveamento no lado
  baixo), com o gate comandado pelo **optoacoplador TIL111**, que isola o ESP32 do circuito de 20 V.
  A potência vem da **fonte chaveada 19,5 V**, independente da rede do dimmer (seção 3.3 do TCC).
  Recomendações: diodo de roda livre (ex.: 1N5819/UF4007) em antiparalelo com o motor e resistor de
  *pull-down* no gate (10 kΩ). Confira a polaridade do circuito do opto: o firmware considera que
  duty maior = mais ar. O PWM de 500 Hz é audível; ele fica abaixo da banda do detector de crack
  (2–5 kHz), mas suas harmônicas entram no piso de ruído — verifique no `snr` com o soprador ligado.
- **ESP32-CAM**: 5 V estável, ≥ 500 mA (os picos da câmera e do Wi-Fi derrubam fontes fracas).

## Ligação da câmera (ESP32-CAM, OV3660)

| ESP32-CAM | Liga em |
|---|---|
| 5V / GND | fonte 5 V / GND comum com o DevKit |
| U0TXD (GPIO1) | GPIO16 do DevKit |
| U0RXD (GPIO3) | GPIO17 do DevKit |
| GPIO4 (LED) | LED da placa: iluminação (LEDC canal 7, 5 kHz; brilho por `CAM:LED;<pct>`) |

**Gravação**: a UART0 da câmera é a mesma usada para gravar o firmware e para o enlace com o
DevKit. Desconecte os fios do DevKit, grave pelo adaptador USB-serial (FTDI) com GPIO0 em GND e
depois religue. O OV3660 da AI-Thinker sai invertido; o firmware aplica `vflip` sozinho. O OV2640
também é aceito.

**Montagem óptica**: câmera fora da câmara quente, a ~15 cm do vidro (seção 3.4.3), sem receber
fumaça direta. A iluminação precisa ser constante e a única fonte relevante: cubra a região para
bloquear a luz ambiente, ou use um anel de LED fixo. Posicione a ROI pela interface web (rede
`torrador-cam`, senha `torrador123`, página `http://192.168.4.1/`).

## Esquema de blocos (equivalente à Figura 2 do TCC)

```mermaid
flowchart LR
  AC[Rede CA] --> DIM[Dimmer TRIAC\n+ zero-cross] --> RES[Resistência NiCr]
  RES -.calor.-> CAM[(Câmara de leito\nfluidizado 30 g)]
  TC[Termopar K] --> MAX[MAX6675] -->|SPI| ESP[ESP32 DevKit\nCore1: PID/FSM\nCore0: FFT]
  MIC[Microfone + pré] -->|ADC1/I2S| ESP
  ESP -->|gate| DIM
  DIM -->|ZC| ESP
  ESP -->|PWM 500 Hz| OPT[TIL111] --> FET[IRLZ44N] --> MOT[Motor soprador 19,5 V]
  PSU[Fonte 19,5 V] --> MOT
  CAMB[ESP32-CAM OV3660] <-->|UART cor / comandos| ESP
  ESP <-->|USB| PC[PC: Artisan / logger / monitor]
  CAM -.imagem.-> CAMB
  CAM -.som.-> MIC
  CAM -.temperatura.-> TC
```

## Lista de materiais

Quadro 4 do TCC, com o driver do soprador acrescentado (os preços marcados com ~ são estimativas a
confirmar com as notas fiscais):

| # | Item | Qtd | R$ unit. | R$ |
|---|---|---|---|---|
| 1 | Pipoqueira elétrica (base mecânica e câmara de convecção) | 1 | 150,00 | 150,00 |
| 2 | ESP32 DevKit v1 | 1 | 45,00 | 45,00 |
| 3 | ESP32-CAM (ESP32-S + OV3660) | 1 | 65,00 | 65,00 |
| 4 | Termopar tipo K com bainha inox | 1 | 25,00 | 25,00 |
| 5 | Módulo MAX6675 | 1 | 20,00 | 20,00 |
| 6 | Módulo microfone de eletreto com pré-amplificador | 1 | 20,00 | 20,00 |
| 7 | Módulo dimmer AC (TRIAC + zero-cross) | 1 | 55,00 | 55,00 |
| 8 | Fonte chaveada 19,5 V / 5 A | 1 | 45,00 | 45,00 |
| 9 | Insumos (fios, conectores, solda, fenolite) | 1 | 35,00 | 35,00 |
| 10 | Café arábica verde peneira 16+ (kg) | 3 | 60,00 | 180,00 |
| 11 | **Driver do soprador**: TIL111 + IRLZ44N + diodo + resistores — *acréscimo* | 1 | ~15,00 | ~15,00 |
| 12 | Fusível térmico 240 °C + porta-fusível — *recomendado* | 1 | ~10,00 | ~10,00 |
| | **Total** | | | **≈ 665,00** |

Eletrônica e sensores (itens 2 a 9, 11 e 12): ≈ R$ 335, dentro do teto de R$ 600 do **RNF-05**.
