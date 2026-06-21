/*
 * B/W NTSC composite generator for Raspberry Pi Pico (W) — arduino-pico.
 * CORRECTED data path: samples are bit-packed, 10 x 3-bit per 32-bit word,
 * and DMA streams 32-bit words. This removes the byte/word FIFO-packing
 * ambiguity that can scramble mid-range DAC codes.
 *
 * 3-bit R-2R DAC on GP0(LSB) GP1 GP2(MSB).  DAC codes: 0=sync,2=black,7=white.
 *
 * PIO: pulls 32-bit words, autopull at 30 bits, emits 3 bits/clock = 10 samples
 * per word, then auto-refills. We pad each word's spare 2 bits with 0.
 */

#include <Arduino.h>
#include "hardware/pio.h"
#include "hardware/dma.h"
#include "hardware/clocks.h"

static const uint32_t SAMPLE_RATE = 12500000u;
static const int LINE_SAMPLES = 794;
static const int SYNC_N = 59, FP_N = 19, BP_N = 59;
static const int ACTIVE_N = LINE_SAMPLES - SYNC_N - FP_N - BP_N;
static const int TOTAL_LINES = 262, ACTIVE_LINES = 240;
static const int VBLANK_LINES = TOTAL_LINES - ACTIVE_LINES;
static const int FIELD_SAMPLES = LINE_SAMPLES * TOTAL_LINES;     // 149864

static const uint8_t CODE_SYNC = 0, CODE_BLACK = 2, CODE_WHITE = 7;

// ---- packed buffer: 10 samples (3 bits each = 30 bits) per 32-bit word ----
static const int SAMPLES_PER_WORD = 10;
static const int FIELD_WORDS = (FIELD_SAMPLES + SAMPLES_PER_WORD - 1) / SAMPLES_PER_WORD;
static uint32_t fieldw[FIELD_WORDS] __attribute__((aligned(4)));

// build a linear array of codes first (in a temp), then pack.
// To save RAM we pack on the fly: keep a 1-line code buffer, write samples by index.
static int g_sample = 0;  // running sample index while building

static inline void pushSample(uint8_t code) {
  int w = g_sample / SAMPLES_PER_WORD;
  int slot = g_sample % SAMPLES_PER_WORD;       // 0..9
  // place 3 bits at slot*3; autopull shifts RIGHT so first sample = lowest bits
  fieldw[w] |= ((uint32_t)(code & 0x7)) << (slot * 3);
  g_sample++;
}

static void emitLine(const uint8_t* active /*NULL=blank*/) {
  for (int n = 0; n < FP_N;   n++) pushSample(CODE_BLACK);
  for (int n = 0; n < SYNC_N; n++) pushSample(CODE_SYNC);
  for (int n = 0; n < BP_N;   n++) pushSample(CODE_BLACK);
  for (int n = 0; n < ACTIVE_N; n++) pushSample(active ? active[n] : CODE_BLACK);
}

static void emitVsyncLine() {
  for (int n = 0; n < LINE_SAMPLES - FP_N; n++) pushSample(CODE_SYNC);
  for (int n = 0; n < FP_N; n++) pushSample(CODE_BLACK);
}

static void buildField() {
  for (int i = 0; i < FIELD_WORDS; i++) fieldw[i] = 0;
  g_sample = 0;

  // Send the VSYNC lines.
  int vsync_lines = 3;
  for (int y = 0; y < vsync_lines; y++) emitVsyncLine();

  // Send some blank lines before the image.
  int blank_lines = 15;
  for (int y = 0; y < blank_lines; y++) emitLine(nullptr);
  
  // For each line...
  for (int y = 0; y < ACTIVE_LINES; y++) {
    uint8_t row[ACTIVE_N];

    // For each column...
    for (int x = 0; x < ACTIVE_N; x++) {
      int border = 1;
      int overscan_top = 0;
      int overscan_left = 12;
      int overscan_right = 2;
      int overscan_bottom = 1;
      
      // Do not draw on the overscan area.
      if (y < overscan_top || y >= ACTIVE_LINES - overscan_bottom || x < overscan_left || x > ACTIVE_N - overscan_right) {
        continue;
      }

      int cell = 4;
      int cx = x / cell;
      int cy = y / cell;
      row[x] = ((cx + cy) & 1) ? CODE_WHITE : CODE_BLACK;
    }

    emitLine(row);
  }

  // Add blank lines at the bottom to complete the NTSC lines.
  int bottom_blank = (TOTAL_LINES - vsync_lines - blank_lines - ACTIVE_LINES);
  for (int y = 0; y < bottom_blank; y++) {
    emitLine(nullptr);
  }
}

// ---- PIO: out pins,3 ; autopull at 30 bits (so 10 samples consume one word) ----
static const uint16_t prog_instr[] = { 0x6003 }; // OUT PINS,3
static const struct pio_program prog = { prog_instr, 1, -1 };

static PIO pio = pio0;
static int sm = 0, dma_chan, dma_ctrl;
static uint32_t* fieldw_ptr = fieldw;

static void setupPioDma() {
  uint off = pio_add_program(pio, &prog);
  for (int g = 0; g < 3; g++) pio_gpio_init(pio, g);
  pio_sm_set_consecutive_pindirs(pio, sm, 0, 3, true);

  pio_sm_config c = pio_get_default_sm_config();
  sm_config_set_wrap(&c, off, off);
  sm_config_set_out_pins(&c, 0, 3);
  // shift RIGHT, autopull enabled, threshold 30 bits -> refills after 10 samples
  sm_config_set_out_shift(&c, true, true, 30);
  sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
  sm_config_set_clkdiv(&c, (float)clock_get_hz(clk_sys) / (float)SAMPLE_RATE);
  pio_sm_init(pio, sm, off, &c);
  pio_sm_set_enabled(pio, sm, true);

  dma_chan = dma_claim_unused_channel(true);
  dma_ctrl = dma_claim_unused_channel(true);

  dma_channel_config dc = dma_channel_get_default_config(dma_chan);
  channel_config_set_transfer_data_size(&dc, DMA_SIZE_32);   // 32-bit words now
  channel_config_set_read_increment(&dc, true);
  channel_config_set_write_increment(&dc, false);
  channel_config_set_dreq(&dc, pio_get_dreq(pio, sm, true));
  channel_config_set_chain_to(&dc, dma_ctrl);
  dma_channel_configure(dma_chan, &dc, &pio->txf[sm], fieldw, FIELD_WORDS, false);

  dma_channel_config cc = dma_channel_get_default_config(dma_ctrl);
  channel_config_set_transfer_data_size(&cc, DMA_SIZE_32);
  channel_config_set_read_increment(&cc, false);
  channel_config_set_write_increment(&cc, false);
  fieldw_ptr = fieldw;
  dma_channel_configure(dma_ctrl, &cc,
      &dma_hw->ch[dma_chan].al3_read_addr_trig, &fieldw_ptr, 1, false);

  dma_channel_start(dma_chan);
}

void setup() { buildField(); setupPioDma(); }
void loop()  { delay(1000); }
