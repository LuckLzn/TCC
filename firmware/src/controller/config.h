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

// Ponte H do motor do soprador (IN1 recebe PWM, IN2 fica em nível baixo)
constexpr uint8_t kFanIn1 = 32;
constexpr uint8_t kFanIn2 = 33;

// UART2 <- placa da câmera (ESP32-S + OV3660). Só RX é necessário.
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

// Soprador (PWM da ponte H). Para L298N use frequência menor (ex.: 1000 Hz).
constexpr uint32_t kFanPwmHz = 20000;
constexpr uint8_t kFanPwmBits = 10;
constexpr uint8_t kFanLedcChannel = 0;

// Áudio (RF-04): Nyquist exige fs >= 2 * 5 kHz; 16 kHz dá folga para o filtro anti-aliasing.
constexpr uint32_t kAudioFs = 16000;
constexpr uint32_t kAudioBlock = 512;  // 32 ms por bloco

// Câmera: amostra considerada velha após este tempo
constexpr uint32_t kCamStaleMs = 3000;
constexpr float kCamMinValidFrac = 0.2f;

// Tarefas FreeRTOS (RNF-04): Core 1 = controle, Core 0 = DSP
constexpr int kCoreControl = 1;
constexpr int kCoreDsp = 0;
constexpr uint32_t kWatchdogS = 5;
}  // namespace cfg
