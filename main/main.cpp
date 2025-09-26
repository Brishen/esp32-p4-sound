#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <new>
#include <numbers>

extern "C" {
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/i2s_std.h"
#include "driver/i2c.h"
#include "esp_system.h"
#include "esp_check.h"
#include "esp_log.h"
#include "es8311.h"
#include "example_config.h"
}

namespace {
constexpr const char *TAG = "i2s_es8311";
constexpr const char *ERR_REASON[] = {
    "input param is invalid",
    "operation timeout",
};

constexpr i2c_port_t I2C_PORT = static_cast<i2c_port_t>(I2C_NUM);
constexpr i2s_port_t I2S_PORT = static_cast<i2s_port_t>(I2S_NUM);
constexpr auto MCLK_MULTIPLE = static_cast<i2s_mclk_multiple_t>(EXAMPLE_MCLK_MULTIPLE);

static i2s_chan_handle_t tx_handle = nullptr;
static i2s_chan_handle_t rx_handle = nullptr;

#if CONFIG_EXAMPLE_MODE_MUSIC
extern "C" {
extern const uint8_t music_pcm_start[] asm("_binary_canon_pcm_start");
extern const uint8_t music_pcm_end[] asm("_binary_canon_pcm_end");
}
#endif
#if CONFIG_EXAMPLE_MODE_ANALYSIS
constexpr std::array<int, 5> kAnalysisTargetFreqs = EXAMPLE_ANALYSIS_TARGET_FREQS;
#endif

void gpio_init()
{
#if defined(GPIO_OUTPUT_PA)
    gpio_config_t io_conf = {};
    io_conf.pin_bit_mask = (1ULL << GPIO_OUTPUT_PA);
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.intr_type = GPIO_INTR_DISABLE;
#if SOC_GPIO_SUPPORT_PIN_HYS_FILTER
    io_conf.hys_ctrl_mode = GPIO_HYS_SOFT_DISABLE;
#endif
    gpio_config(&io_conf);
    gpio_set_level(GPIO_OUTPUT_PA, 1);
#endif
}

esp_err_t es8311_codec_init()
{
#if !defined(CONFIG_EXAMPLE_BSP)
    const i2c_config_t es_i2c_cfg = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_SDA_IO,
        .scl_io_num = I2C_SCL_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master = {
            .clk_speed = 100000,
        },
        .clk_flags = 0,
    };
    ESP_RETURN_ON_ERROR(i2c_param_config(I2C_PORT, &es_i2c_cfg), TAG, "config i2c failed");
    ESP_RETURN_ON_ERROR(i2c_driver_install(I2C_PORT, I2C_MODE_MASTER, 0, 0, 0), TAG, "install i2c driver failed");
#else
    ESP_ERROR_CHECK(bsp_i2c_init());
#endif

    es8311_handle_t es_handle = es8311_create(I2C_PORT, ES8311_ADDRRES_0);
    ESP_RETURN_ON_FALSE(es_handle, ESP_FAIL, TAG, "es8311 create failed");

    const es8311_clock_config_t es_clk = {
        .mclk_inverted = false,
        .sclk_inverted = false,
        .mclk_from_mclk_pin = true,
        .mclk_frequency = EXAMPLE_MCLK_FREQ_HZ,
        .sample_frequency = EXAMPLE_SAMPLE_RATE,
    };

    ESP_ERROR_CHECK(es8311_init(es_handle, &es_clk, ES8311_RESOLUTION_16, ES8311_RESOLUTION_16));
    ESP_RETURN_ON_ERROR(
        es8311_sample_frequency_config(es_handle, EXAMPLE_SAMPLE_RATE * EXAMPLE_MCLK_MULTIPLE, EXAMPLE_SAMPLE_RATE),
        TAG,
        "set es8311 sample frequency failed");
    ESP_RETURN_ON_ERROR(es8311_voice_volume_set(es_handle, EXAMPLE_VOICE_VOLUME, nullptr), TAG, "set es8311 volume failed");
    ESP_RETURN_ON_ERROR(es8311_microphone_config(es_handle, false), TAG, "set es8311 microphone failed");
#if CONFIG_EXAMPLE_MODE_ECHO
    ESP_RETURN_ON_ERROR(es8311_microphone_gain_set(es_handle, EXAMPLE_MIC_GAIN), TAG, "set es8311 microphone gain failed");
#endif

    return ESP_OK;
}

esp_err_t i2s_driver_init()
{
#if !defined(CONFIG_EXAMPLE_BSP)
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_PORT, I2S_ROLE_MASTER);
    chan_cfg.auto_clear = true;
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, &tx_handle, &rx_handle));

    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(EXAMPLE_SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_MCK_IO,
            .bclk = I2S_BCK_IO,
            .ws = I2S_WS_IO,
            .dout = I2S_DO_IO,
            .din = I2S_DI_IO,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false,
            },
        },
    };
    std_cfg.clk_cfg.mclk_multiple = MCLK_MULTIPLE;

    ESP_ERROR_CHECK(i2s_channel_init_std_mode(tx_handle, &std_cfg));
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(rx_handle, &std_cfg));
#if !CONFIG_EXAMPLE_MODE_ANALYSIS
    ESP_ERROR_CHECK(i2s_channel_enable(tx_handle));
#endif
#if CONFIG_EXAMPLE_MODE_ECHO || CONFIG_EXAMPLE_MODE_ANALYSIS
    ESP_ERROR_CHECK(i2s_channel_enable(rx_handle));
#endif
#else
    ESP_LOGI(TAG, "Using BSP for HW configuration");
    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(EXAMPLE_SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = BSP_I2S_GPIO_CFG,
    };
    std_cfg.clk_cfg.mclk_multiple = MCLK_MULTIPLE;
    ESP_ERROR_CHECK(bsp_audio_init(&std_cfg, &tx_handle, &rx_handle));
    ESP_ERROR_CHECK(bsp_audio_poweramp_enable(true));
#endif

    return ESP_OK;
}

#if CONFIG_EXAMPLE_MODE_MUSIC
void i2s_music(void *args)
{
    (void)args;
    esp_err_t ret = ESP_OK;
    size_t bytes_write = 0;
    const uint8_t *data_ptr = music_pcm_start;

    ESP_ERROR_CHECK(i2s_channel_disable(tx_handle));
    ESP_ERROR_CHECK(i2s_channel_preload_data(tx_handle, data_ptr, music_pcm_end - data_ptr, &bytes_write));
    data_ptr += bytes_write;

    ESP_ERROR_CHECK(i2s_channel_enable(tx_handle));
    while (true) {
        ret = i2s_channel_write(tx_handle, data_ptr, music_pcm_end - data_ptr, &bytes_write, portMAX_DELAY);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "[music] i2s write failed, %s", ERR_REASON[ret == ESP_ERR_TIMEOUT]);
            abort();
        }
        if (bytes_write > 0) {
            ESP_LOGI(TAG, "[music] i2s music played, %d bytes are written.", static_cast<int>(bytes_write));
        } else {
            ESP_LOGE(TAG, "[music] i2s music play failed.");
            abort();
        }
        data_ptr = music_pcm_start;
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

#elif CONFIG_EXAMPLE_MODE_ECHO
void i2s_echo(void *args)
{
    (void)args;
    auto mic_data = std::unique_ptr<std::uint8_t[]>(new (std::nothrow) std::uint8_t[EXAMPLE_RECV_BUF_SIZE]);
    if (!mic_data) {
        ESP_LOGE(TAG, "[echo] No memory for read data buffer");
        abort();
    }

    esp_err_t ret = ESP_OK;
    size_t bytes_read = 0;
    size_t bytes_write = 0;
    ESP_LOGI(TAG, "[echo] Echo start");

    while (true) {
        std::fill_n(mic_data.get(), EXAMPLE_RECV_BUF_SIZE, 0);
        ret = i2s_channel_read(rx_handle, mic_data.get(), EXAMPLE_RECV_BUF_SIZE, &bytes_read, 1000);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "[echo] i2s read failed, %s", ERR_REASON[ret == ESP_ERR_TIMEOUT]);
            abort();
        }
        ret = i2s_channel_write(tx_handle, mic_data.get(), EXAMPLE_RECV_BUF_SIZE, &bytes_write, 1000);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "[echo] i2s write failed, %s", ERR_REASON[ret == ESP_ERR_TIMEOUT]);
            abort();
        }
        if (bytes_read != bytes_write) {
            ESP_LOGW(TAG, "[echo] %d bytes read but only %d bytes are written", static_cast<int>(bytes_read), static_cast<int>(bytes_write));
        }
    }
}

#elif CONFIG_EXAMPLE_MODE_ANALYSIS
void i2s_analysis(void *args)
{
    (void)args;
    constexpr std::size_t frames_per_chunk = 2048;
    std::array<int16_t, frames_per_chunk * 2> raw_buffer{};

    struct GoertzelState {
        double coeff;
        double q1;
        double q2;
    };

    std::array<GoertzelState, kAnalysisTargetFreqs.size()> states{};
    const double sample_rate = static_cast<double>(EXAMPLE_SAMPLE_RATE);
    for (std::size_t i = 0; i < kAnalysisTargetFreqs.size(); ++i) {
        const double omega = 2.0 * std::numbers::pi_v<double> * static_cast<double>(kAnalysisTargetFreqs[i]) / sample_rate;
        states[i].coeff = 2.0 * std::cos(omega);
        states[i].q1 = 0.0;
        states[i].q2 = 0.0;
    }

    ESP_LOGI(TAG, "[analysis] Monitoring %zu frequencies at %d Hz sample rate", states.size(), EXAMPLE_SAMPLE_RATE);

    while (true) {
        size_t bytes_read = 0;
        const esp_err_t ret = i2s_channel_read(rx_handle, raw_buffer.data(), raw_buffer.size() * sizeof(int16_t), &bytes_read, portMAX_DELAY);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "[analysis] i2s read failed, %s", ERR_REASON[ret == ESP_ERR_TIMEOUT]);
            abort();
        }
        const std::size_t frames_read = bytes_read / (sizeof(int16_t) * 2);
        if (frames_read == 0) {
            continue;
        }

        for (auto &state : states) {
            state.q1 = 0.0;
            state.q2 = 0.0;
        }

        for (std::size_t i = 0; i < frames_read; ++i) {
            const double sample = static_cast<double>(raw_buffer[i * 2]) / static_cast<double>(std::numeric_limits<int16_t>::max());
            for (auto &state : states) {
                const double q0 = state.coeff * state.q1 - state.q2 + sample;
                state.q2 = state.q1;
                state.q1 = q0;
            }
        }

        std::array<double, kAnalysisTargetFreqs.size()> magnitudes{};
        for (std::size_t i = 0; i < states.size(); ++i) {
            const double power = states[i].q1 * states[i].q1 + states[i].q2 * states[i].q2 - states[i].coeff * states[i].q1 * states[i].q2;
            const double magnitude = std::sqrt(std::max(power, 0.0)) / static_cast<double>(frames_read);
            magnitudes[i] = 20.0 * std::log10(std::max(magnitude, 1e-12));
        }

        ESP_LOGI(TAG,
                 "[analysis] dBFS @ %d/%d/%d/%d/%d Hz: %.1f, %.1f, %.1f, %.1f, %.1f",
                 kAnalysisTargetFreqs[0],
                 kAnalysisTargetFreqs[1],
                 kAnalysisTargetFreqs[2],
                 kAnalysisTargetFreqs[3],
                 kAnalysisTargetFreqs[4],
                 magnitudes[0],
                 magnitudes[1],
                 magnitudes[2],
                 magnitudes[3],
                 magnitudes[4]);
    }
}

#else
void i2s_tone(void *args)
{
    (void)args;
    constexpr std::size_t frames_per_chunk = 256;
    constexpr double amplitude = 0.35;
    std::array<int16_t, frames_per_chunk * 2> buffer{}; // stereo samples
    double phase = 0.0;
    const double phase_wrap = 2.0 * std::numbers::pi_v<double>;
    const double phase_increment = phase_wrap * static_cast<double>(EXAMPLE_TONE_FREQUENCY) / static_cast<double>(EXAMPLE_SAMPLE_RATE);

    if (phase_increment <= 0.0 || !std::isfinite(phase_increment)) {
        ESP_LOGE(TAG, "[tone] invalid phase increment");
        abort();
    }

    ESP_LOGI(TAG, "[tone] Generating %.1f Hz tone at %d Hz sample rate", static_cast<double>(EXAMPLE_TONE_FREQUENCY), EXAMPLE_SAMPLE_RATE);
    if (EXAMPLE_TONE_FREQUENCY * 2 > EXAMPLE_SAMPLE_RATE) {
        ESP_LOGW(TAG, "[tone] Frequency exceeds Nyquist limit; expect aliasing");
    }

    while (true) {
        for (std::size_t i = 0; i < frames_per_chunk; ++i) {
            const double sample = std::sin(phase) * amplitude;
            phase += phase_increment;
            if (phase >= phase_wrap) {
                phase -= phase_wrap;
            }
            const int16_t value = static_cast<int16_t>(std::clamp(sample, -1.0, 1.0) * std::numeric_limits<int16_t>::max());
            buffer[i * 2] = value;
            buffer[i * 2 + 1] = value;
        }

        size_t bytes_written = 0;
        const esp_err_t ret = i2s_channel_write(tx_handle, buffer.data(), buffer.size() * sizeof(int16_t), &bytes_written, portMAX_DELAY);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "[tone] i2s write failed, %s", ERR_REASON[ret == ESP_ERR_TIMEOUT]);
            abort();
        }
        if (bytes_written != buffer.size() * sizeof(int16_t)) {
            ESP_LOGW(TAG, "[tone] %u bytes requested but %u bytes written", static_cast<unsigned>(buffer.size() * sizeof(int16_t)), static_cast<unsigned>(bytes_written));
        }
    }
}
#endif

} // namespace

extern "C" void app_main(void) {
    gpio_init();
    std::printf("i2s es8311 codec example start\n-----------------------------\n");

    if (i2s_driver_init() != ESP_OK) {
        ESP_LOGE(TAG, "i2s driver init failed");
        abort();
    }
    ESP_LOGI(TAG, "i2s driver init success");

    if (es8311_codec_init() != ESP_OK) {
        ESP_LOGE(TAG, "es8311 codec init failed");
        abort();
    }
    ESP_LOGI(TAG, "es8311 codec init success");

#if CONFIG_EXAMPLE_MODE_MUSIC
    xTaskCreate(i2s_music, "i2s_music", 4096, nullptr, 5, nullptr);
#elif CONFIG_EXAMPLE_MODE_ECHO
    xTaskCreate(i2s_echo, "i2s_echo", 8192, nullptr, 5, nullptr);
#elif CONFIG_EXAMPLE_MODE_ANALYSIS
    xTaskCreate(i2s_analysis, "i2s_analysis", 8192, nullptr, 5, nullptr);
#else
    xTaskCreate(i2s_tone, "i2s_tone", 4096, nullptr, 5, nullptr);
#endif
}
