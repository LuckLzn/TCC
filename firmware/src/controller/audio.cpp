#include "audio.h"

#include <driver/adc.h>
#include <driver/i2s.h>

#include "config.h"

namespace audio {

namespace {
constexpr i2s_port_t kPort = I2S_NUM_0;
constexpr adc1_channel_t kChannel = ADC1_CHANNEL_0;  // GPIO36 (pins::kMic)
uint16_t g_raw[cfg::kAudioBlock];
}  // namespace

bool begin(uint32_t sample_rate) {
  i2s_config_t c = {};
  c.mode = static_cast<i2s_mode_t>(I2S_MODE_MASTER | I2S_MODE_RX | I2S_MODE_ADC_BUILT_IN);
  c.sample_rate = sample_rate;
  c.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
  c.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT;
  c.communication_format = I2S_COMM_FORMAT_STAND_MSB;
  c.intr_alloc_flags = 0;
  c.dma_buf_count = 4;
  c.dma_buf_len = cfg::kAudioBlock;
  c.use_apll = false;

  if (i2s_driver_install(kPort, &c, 0, nullptr) != ESP_OK) return false;
  if (i2s_set_adc_mode(ADC_UNIT_1, kChannel) != ESP_OK) return false;
  adc1_config_width(ADC_WIDTH_BIT_12);
  adc1_config_channel_atten(kChannel, ADC_ATTEN_DB_11);
  return i2s_adc_enable(kPort) == ESP_OK;
}

bool readBlock(float* out, size_t n) {
  if (n > cfg::kAudioBlock) return false;
  size_t got = 0;
  const size_t want = n * sizeof(uint16_t);
  while (got < want) {
    size_t r = 0;
    if (i2s_read(kPort, reinterpret_cast<uint8_t*>(g_raw) + got, want - got, &r, portMAX_DELAY) !=
        ESP_OK)
      return false;
    got += r;
  }
  // Os 4 bits altos trazem o número do canal; os 12 baixos, a amostra.
  float mean = 0.0f;
  for (size_t i = 0; i < n; ++i) {
    out[i] = static_cast<float>(g_raw[i] & 0x0FFF);
    mean += out[i];
  }
  mean /= static_cast<float>(n);
  for (size_t i = 0; i < n; ++i) out[i] = (out[i] - mean) / 2048.0f;
  return true;
}

}  // namespace audio
