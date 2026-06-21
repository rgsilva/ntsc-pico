#include <Arduino.h>
#include <WiFi.h>
#include "hardware/pio.h"
#include "hardware/dma.h"
#include "hardware/clocks.h"

const char* WIFI_SSID = "";
const char* WIFI_PASS = "";
IPAddress staticIP(172,16,9,9);
IPAddress gateway (172,16,1,1);
IPAddress subnet  (255,255,0,0);
IPAddress dns     (172,16,1,10);
const uint16_t PORT = 5005;

// ---------- NTSC geometry (matches Python sender) ----------
static const uint32_t SAMPLE_RATE = 12500000u;
static const int LINE_SAMPLES = 794;
static const int SYNC_N = 59, FP_N = 19, BP_N = 59;
static const int ACTIVE_N = LINE_SAMPLES - SYNC_N - FP_N - BP_N; // 657
static const int TOTAL_LINES = 262, ACTIVE_LINES = 240;
static const int VSYNC_LINES = 3, BLANK_TOP = 13;
static const int FIELD_SAMPLES = LINE_SAMPLES * TOTAL_LINES;
static const int SAMPLES_PER_WORD = 10;
static const int FIELD_WORDS = (FIELD_SAMPLES + SAMPLES_PER_WORD - 1) / SAMPLES_PER_WORD;

static const uint8_t CODE_SYNC = 0, CODE_BLACK = 2, CODE_WHITE = 7;

// ---------- double buffer (field-fenced; safe for streaming) ----------
// Two buffers only (triple-buffering won't fit in SRAM alongside the WiFi stack).
// Rule that prevents tearing AND prevents writing a buffer the DMA still reads:
//   - receive a full frame into the spare buffer
//   - request a swap; the DMA control channel adopts it at the NEXT field restart
//   - WAIT until that restart actually happened (counted by an IRQ) before the
//     spare buffer is considered free to receive into again.
static uint32_t fieldA[FIELD_WORDS] __attribute__((aligned(4)));
static uint32_t fieldB[FIELD_WORDS] __attribute__((aligned(4)));
static volatile uint32_t* liveField = fieldA;   // what DMA loops
static uint32_t* recvField = fieldB;            // free buffer we may write
static volatile uint32_t fieldRestarts = 0;     // incremented each field by DMA IRQ
static volatile bool swapPending = false;

// ---------- packing helper (for the boot default pattern) ----------
static int g_sample = 0;
static uint32_t* g_buf = fieldA;
static inline void pushSample(uint8_t code) {
  int w = g_sample / SAMPLES_PER_WORD, slot = g_sample % SAMPLES_PER_WORD;
  g_buf[w] |= ((uint32_t)(code & 0x7)) << (slot * 3);
  g_sample++;
}
static void emitLine(uint32_t* buf, const uint8_t* active) {
  for (int n=0;n<FP_N;n++)   pushSample(CODE_BLACK);
  for (int n=0;n<SYNC_N;n++) pushSample(CODE_SYNC);
  for (int n=0;n<BP_N;n++)   pushSample(CODE_BLACK);
  for (int n=0;n<ACTIVE_N;n++) pushSample(active?active[n]:CODE_BLACK);
}
static void emitVsync() {
  for (int n=0;n<LINE_SAMPLES-FP_N;n++) pushSample(CODE_SYNC);
  for (int n=0;n<FP_N;n++) pushSample(CODE_BLACK);
}
static void buildDefaultField(uint32_t* buf) {
  for (int i=0;i<FIELD_WORDS;i++) buf[i]=0;
  g_sample=0; g_buf=buf;
  int bottom = TOTAL_LINES - VSYNC_LINES - BLANK_TOP - ACTIVE_LINES;
  for (int l=0;l<VSYNC_LINES;l++) emitVsync();
  for (int l=0;l<BLANK_TOP;l++)   emitLine(buf,nullptr);
  uint8_t row[ACTIVE_N];
  for (int y=0;y<ACTIVE_LINES;y++){
    for (int x=0;x<ACTIVE_N;x++){ int bar=(x*6)/ACTIVE_N; row[x]=CODE_BLACK+bar; }
    emitLine(buf,row);
  }
  for (int l=0;l<bottom;l++) emitLine(buf,nullptr);
}

// ---------- PIO + DMA ----------
static const uint16_t prog_instr[] = { 0x6003 }; // OUT PINS,3
static const struct pio_program prog = { prog_instr, 1, -1 };
static PIO pio = pio0;
static int sm = 0, dma_chan, dma_ctrl;
static uint32_t* dma_src;   // control channel reloads data chan read addr from here

// DMA IRQ: fires when the data channel finishes one full field (it then chains
// to the control channel which restarts it). We use this as the field boundary.
static void __isr dmaIrqHandler() {
  if (dma_hw->ints0 & (1u << dma_chan)) {
    dma_hw->ints0 = (1u << dma_chan);   // ack
    fieldRestarts++;
    if (swapPending) {
      // adopt the freshly received buffer at this boundary (tear-free)
      uint32_t* newLive = recvField;
      recvField = (uint32_t*)liveField;  // old live becomes the free/receive buffer
      liveField = newLive;
      dma_src   = newLive;               // control channel reloads from here next loop
      swapPending = false;
    }
  }
}

static void setupPioDma() {
  uint off = pio_add_program(pio, &prog);
  for (int g=0; g<3; g++) pio_gpio_init(pio, g);
  pio_sm_set_consecutive_pindirs(pio, sm, 0, 3, true);

  pio_sm_config c = pio_get_default_sm_config();
  sm_config_set_wrap(&c, off, off);
  sm_config_set_out_pins(&c, 0, 3);
  sm_config_set_out_shift(&c, true, true, 30);
  sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
  sm_config_set_clkdiv(&c, (float)clock_get_hz(clk_sys) / (float)SAMPLE_RATE);
  pio_sm_init(pio, sm, off, &c);
  pio_sm_set_enabled(pio, sm, true);

  dma_chan = dma_claim_unused_channel(true);
  dma_ctrl = dma_claim_unused_channel(true);

  dma_channel_config dc = dma_channel_get_default_config(dma_chan);
  channel_config_set_transfer_data_size(&dc, DMA_SIZE_32);
  channel_config_set_read_increment(&dc, true);
  channel_config_set_write_increment(&dc, false);
  channel_config_set_dreq(&dc, pio_get_dreq(pio, sm, true));
  channel_config_set_chain_to(&dc, dma_ctrl);
  dma_channel_configure(dma_chan, &dc, &pio->txf[sm], (void*)liveField, FIELD_WORDS, false);

  dma_src = (uint32_t*)liveField;
  dma_channel_config cc = dma_channel_get_default_config(dma_ctrl);
  channel_config_set_transfer_data_size(&cc, DMA_SIZE_32);
  channel_config_set_read_increment(&cc, false);
  channel_config_set_write_increment(&cc, false);
  dma_channel_configure(dma_ctrl, &cc,
      &dma_hw->ch[dma_chan].al3_read_addr_trig, &dma_src, 1, false);

  // field-boundary IRQ from the data channel completion
  dma_channel_set_irq0_enabled(dma_chan, true);
  irq_set_exclusive_handler(DMA_IRQ_0, dmaIrqHandler);
  irq_set_enabled(DMA_IRQ_0, true);

  dma_channel_start(dma_chan);
}

// request that recvField become live; blocks until the swap is applied at a
// field boundary, guaranteeing the old buffer is free before we reuse it.
static void presentFrame() {
  uint32_t before = fieldRestarts;
  swapPending = true;
  // wait until the IRQ applies the swap (next field). ~16 ms worst case.
  while (swapPending) { /* spin; could yield */ }
  (void)before;
}

// ---------- WiFi receive ----------
WiFiServer server(PORT);

static bool readExact(WiFiClient& cl, uint8_t* dst, size_t n, uint32_t timeout_ms=4000) {
  size_t got = 0; uint32_t t0 = millis();
  while (got < n) {
    int a = cl.available();
    if (a > 0) {
      int r = cl.read(dst + got, n - got);
      if (r > 0) { got += r; t0 = millis(); }
    } else {
      if (!cl.connected() && cl.available()==0) return false;
      if (millis() - t0 > timeout_ms) return false;
      delay(1);
    }
  }
  return true;
}

void setup() {
  Serial.begin(115200);
  buildDefaultField(fieldA);           // show bars until first frame arrives
  buildDefaultField(fieldB);
  setupPioDma();

  WiFi.config(staticIP, dns, gateway, subnet);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  while (WiFi.status() != WL_CONNECTED) { delay(200); }
  Serial.print("IP: "); Serial.println(WiFi.localIP());
  server.begin();
}

void loop() {
  WiFiClient cl = server.available();
  if (!cl) { delay(2); return; }
  Serial.println("client connected");

  // Keep the connection open and accept a stream of frames.
  while (cl.connected()) {
    uint8_t hdr[4];
    if (!readExact(cl, hdr, 4)) break;
    uint32_t len = (uint32_t)hdr[0] | ((uint32_t)hdr[1]<<8) |
                   ((uint32_t)hdr[2]<<16) | ((uint32_t)hdr[3]<<24);
    if (len != (uint32_t)FIELD_WORDS * 4) {
      Serial.print("bad len "); Serial.println(len);
      break;
    }
    if (!readExact(cl, (uint8_t*)recvField, len)) break;
    presentFrame();              // swap at next field boundary, then old buf is free
    Serial.println("frame OK");
  }
  cl.stop();
  Serial.println("client closed");
}
