/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>
#include <zephyr/audio/codec.h>
#include <zephyr/audio/dmic.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

#define SAMPLE_RATE     16000U
#define RECORD_SECONDS  4U
#define RX_BYTES        (SAMPLE_RATE / 10U * sizeof(int16_t))
#define TX_BYTES        (SAMPLE_RATE / 100U * sizeof(int16_t))
#define WARMUP_BLOCKS   2U
#define STARTUP_BLOCKS  20U
#define DRAIN_BLOCKS    5U
#define SPEAKER_VOLUME  11

static const struct device *const mic = DEVICE_DT_GET(DT_ALIAS(dmic0));
static const struct device *const codec = DEVICE_DT_GET(DT_ALIAS(codec0));
static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(DT_ALIAS(led1), gpios);
static int16_t recording[SAMPLE_RATE * RECORD_SECONDS];
static uint8_t silence[TX_BYTES];
static atomic_t tx_index;
static atomic_t tx_error;

#define RX_BLOCKS (sizeof(recording) / RX_BYTES)
#define TX_BLOCKS (sizeof(recording) / TX_BYTES)

BUILD_ASSERT(sizeof(recording) % RX_BYTES == 0);
BUILD_ASSERT(sizeof(recording) % TX_BYTES == 0);
K_MEM_SLAB_DEFINE_STATIC(rx_pool, RX_BYTES, 5, 32);
K_SEM_DEFINE(tx_done, 0, 1);

static int capture(void)
{
	struct pcm_stream_cfg stream = {
		.pcm_rate = SAMPLE_RATE,
		.pcm_width = 16,
		.block_size = RX_BYTES,
		.mem_slab = &rx_pool,
	};
	struct dmic_cfg cfg = {
		.streams = &stream,
		.channel = {
			.req_num_streams = 1,
			.req_num_chan = 1,
			.req_chan_map_lo = dmic_build_channel_map(0, 0, PDM_CHAN_LEFT),
		},
		.io = {
			.min_pdm_clk_freq = 1000000,
			.max_pdm_clk_freq = 3500000,
			.min_pdm_clk_dc = 40,
			.max_pdm_clk_dc = 60,
		},
	};
	int ret;
	int stop;
	int off;

	ret = dmic_configure(mic, &cfg);
	if (ret < 0) {
		return ret;
	}
	ret = dmic_trigger(mic, DMIC_TRIGGER_START);
	if (ret < 0) {
		return ret;
	}

	/* Discard the microphone startup transient before lighting the LED. */
	for (size_t i = 0; i < WARMUP_BLOCKS + RX_BLOCKS; i++) {
		void *block;
		size_t size;

		if (i == WARMUP_BLOCKS) {
			ret = gpio_pin_set_dt(&led, 1);
			if (ret < 0) {
				break;
			}
			printk("Recording left microphone\n");
		}
		ret = dmic_read(mic, 0, &block, &size, 600);
		if (ret < 0) {
			break;
		}
		if (size != RX_BYTES) {
			ret = -EMSGSIZE;
		} else if (i >= WARMUP_BLOCKS) {
			memcpy((uint8_t *)recording + (i - WARMUP_BLOCKS) * RX_BYTES, block, size);
		}
		k_mem_slab_free(&rx_pool, block);
		if (ret < 0) {
			break;
		}
	}
	off = gpio_pin_set_dt(&led, 0);
	stop = dmic_trigger(mic, DMIC_TRIGGER_STOP);
	if (ret < 0) {
		return ret;
	}
	return stop < 0 ? stop : off;
}

static void fill_tx(const struct device *dev, void *user_data)
{
	unsigned int i = atomic_inc(&tx_index);
	uint8_t *src = silence;
	int ret;

	ARG_UNUSED(user_data);
	/* Allow the amplifier to settle, then drain both DMA halves after playback. */
	if (i >= STARTUP_BLOCKS && i < STARTUP_BLOCKS + TX_BLOCKS) {
		src = (uint8_t *)recording + (i - STARTUP_BLOCKS) * TX_BYTES;
	}
	ret = audio_codec_write(dev, src, TX_BYTES);
	if (ret < 0) {
		atomic_set(&tx_error, ret);
		k_sem_give(&tx_done);
	} else if (i + 1 == STARTUP_BLOCKS + TX_BLOCKS + DRAIN_BLOCKS) {
		k_sem_give(&tx_done);
	}
}

static int playback(void)
{
	struct audio_codec_cfg cfg = {
		.dai_type = AUDIO_DAI_TYPE_PCM,
		.dai_cfg.pcm = {
			.dir = AUDIO_DAI_DIR_TX,
			.pcm_width = AUDIO_PCM_WIDTH_16_BITS,
			.channels = 1,
			.block_size = TX_BYTES,
			.samplerate = AUDIO_PCM_RATE_16K,
		},
	};
	audio_property_value_t volume = {.vol = SPEAKER_VOLUME};
	int ret;
	int stop;

	atomic_clear(&tx_index);
	atomic_clear(&tx_error);
	k_sem_reset(&tx_done);
	ret = audio_codec_configure(codec, &cfg);
	if (ret < 0) {
		return ret;
	}
	ret = audio_codec_register_done_callback(codec, fill_tx, NULL, NULL, NULL);
	if (ret < 0) {
		return ret;
	}
	ret = audio_codec_start(codec, AUDIO_DAI_DIR_TX);
	if (ret < 0) {
		return ret;
	}
	ret = audio_codec_set_property(codec, AUDIO_PROPERTY_OUTPUT_VOLUME, 0, volume);
	if (ret == 0) {
		ret = k_sem_take(&tx_done, K_SECONDS(RECORD_SECONDS + 2));
	}
	stop = audio_codec_stop(codec, AUDIO_DAI_DIR_TX);
	if (ret == 0) {
		ret = atomic_get(&tx_error);
	}
	return ret < 0 ? ret : stop;
}

int main(void)
{
	int ret;

	if (!device_is_ready(mic) || !device_is_ready(codec) || !gpio_is_ready_dt(&led)) {
		printk("DMIC, codec or LED not ready\n");
		return -ENODEV;
	}
	ret = gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE);
	while (ret == 0) {
		int peak = 0;

		k_sleep(K_SECONDS(2));
		ret = capture();
		if (ret < 0) {
			break;
		}
		for (size_t i = 0; i < ARRAY_SIZE(recording); i++) {
			int sample = recording[i];

			peak = MAX(peak, sample < 0 ? -sample : sample);
		}
		printk("Playing %u samples, peak=%d\n", (unsigned int)ARRAY_SIZE(recording), peak);
		ret = playback();
		if (ret == 0) {
			printk("Loopback complete\n");
		}
	}
	printk("Loopback failed: %d\n", ret);
	return ret;
}
