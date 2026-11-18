// Pinagem e constantes do controlador (ESP32 DevKit v1, 30 pinos).
// Ver docs/hardware.md para o esquema de ligação completo.
#pragma once
#include <cstdint>

namespace pins {
// Termopar tipo K + MAX6675 (SPI por software, só leitura)
constexpr uint8_t kTcSck = 18;
constexpr uint8_t kTcCs = 5;
constexpr uint8_t kTcSo = 19;

// Módulo dimmer AC (TRIAC + detector de passagem por zero)
constexpr uint8_t kZeroCross = 27;  // saída Z-C do módulo (entrada com interrupção)
constexpr uint8_t kTriacGate = 26;  // entrada PSM/Gate do módulo

// Microfone de eletreto com pré-amplificador (saída analógica, offset ~VCC/2)
// ADC1_CH0 = GPIO36 (VP). Só ADC1 funciona junto com o Wi-Fi.
constexpr uint8_t kMic = 36;

// Comando PWM do motor da ventoinha (via driver TIL111 + IRLZ44N)
constexpr uint8_t kFanCmd = 32;

// UART2 <-> placa da câmera (ESP32-S + OV3660). RX: linhas $CAM; TX: comandos CAM:...
constexpr uint8_t kCamRx = 16;
constexpr uint8_t kCamTx = 17;

// Interface local
constexpr uint8_t kButton = 0;  // botão BOOT: inicia/carga/descarga (curto) ou aborta (longo)
constexpr uint8_t kLed = 2;     // LED azul da placa
}  // namespace pins

namespace cfg {
constexpr uint32_t kSerialBaud = 115200;
constexpr uint32_t kCamBaud = 115200;

// Malha de controle (RNF-02)
constexpr uint32_t kControlPeriodMs = 1000;

// Rede elétrica
constexpr float kMainsHz = 60.0f;
constexpr uint32_t kDimmerTickUs = 50;   // resolução do disparo do TRIAC
constexpr uint32_t kGatePulseUs = 100;   // largura do pulso de gate

// Soprador (PWM do driver TIL111 + IRLZ44N)
constexpr uint32_t kFanPwmHz = 500;
constexpr uint8_t kFanPwmBits = 10;
constexpr uint8_t kFanLedcChannel = 0;

// Áudio (RF-04): taxa PEDIDA ao I2S-ADC. No modo ADC interno a taxa real difere da
// configurada; com 87500 a taxa medida (STATUS -> fs_medida) fica em ~86,8 kHz, e o
// AudioTask sincroniza o detector com a taxa medida. Nyquist exige só fs >= 10 kHz
// para a banda de 2-5 kHz: a sobreamostragem é folga, não requisito.
constexpr uint32_t kAudioFs = 87500;
constexpr uint32_t kAudioBlock = 512;  // ~5,9 ms por bloco a ~87 kHz (n da FFT = 512, ~170 Hz/bin)

// Câmera: cam_ok = 0 só se não chegar leitura válida por este tempo (câmera parada,
// UART caída ou ROI sem pixels úteis de forma persistente). Janelas isoladas sem
// quadro válido (n_ok = 0) mantêm a última cor e só pausam o critério de cor da FSM.
// 5 s: na torra de 16/11/2026, com o soprador ligado, faltaram linhas por 3-4 s em 15
// ocasiões (interferência elétrica); com 3 s cada uma virava cam_ok = 0.
constexpr uint32_t kCamStaleMs = 5000;
constexpr float kCamMinValidFrac = 0.2f;

// Pré-aquecimento: o PID só integra com |SP - BT| <= esta banda. Sem ela, nos ~20 s em que
// a resistência sai dos 99 % com erro de 10-20 °C, a integral somava +4 a +7 % e a BT passava
// 3-9 °C do SP (torras de 17/11/2026). 8 °C: simulação com o FOPDT da câmara vazia ajustado aos
// logs (LTLT: +6,9 -> +2,1 °C). Na torra (DRYING em diante) não há banda.
constexpr float kPreheatIntegralBandC = 8.0f;

// Tarefas FreeRTOS (RNF-04): Core 1 = controle, Core 0 = DSP
constexpr int kCoreControl = 1;
constexpr int kCoreDsp = 0;
constexpr uint32_t kWatchdogS = 5;

// Soprador mínimo para energizar a resistência. É o MESMO limiar do monitor de
// segurança (FAN_LOW) — o controlTask copia este valor para o SafetyConfig.
constexpr float kMinSafeFanPct = 35.0f;
constexpr uint32_t kFanSpinUpMs = 2000;  // pré-ventilação antes de liberar a resistência
}  // namespace cfg

    