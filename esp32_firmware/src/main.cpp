#include <Arduino.h>
#include "esp_attr.h"
#include "driver/spi_slave.h"

#define PIN_SCK   18
#define PIN_MISO  19
#define PIN_MOSI  23
#define PIN_CS     5
#define PIN_LDR   34
#define PIN_TRIG  25
#define PIN_ECHO  26
#define FRAME_LEN  8
#define BUF_LEN   32

WORD_ALIGNED_ATTR static uint8_t txbuf[BUF_LEN];
WORD_ALIGNED_ATTR static uint8_t rxbuf[BUF_LEN];

static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint16_t g_lux     = 0;
static volatile uint16_t g_dist_mm = 0;
static volatile bool     g_dist_ok = false;
static volatile uint8_t  g_thr_cm  = 30;
static volatile bool     g_cmd_ok  = false;

/* Tâche d'acquisition : indépendante des transactions SPI */
static void sensorTask(void *arg) {
  for (;;) {
    uint32_t sum = 0;
    for (int i = 0; i < 8; i++) sum += analogRead(PIN_LDR);
    uint16_t lux = sum / 8;

    digitalWrite(PIN_TRIG, LOW);  delayMicroseconds(2);
    digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10);
    digitalWrite(PIN_TRIG, LOW);
    unsigned long us = pulseIn(PIN_ECHO, HIGH, 30000);   /* timeout 30 ms */
    bool ok = (us > 0);
    uint16_t mm = ok ? (uint16_t)(us * 0.1715f) : 0;

    portENTER_CRITICAL(&mux);
    g_lux = lux; g_dist_ok = ok; g_dist_mm = mm;
    portEXIT_CRITICAL(&mux);

    vTaskDelay(pdMS_TO_TICKS(60));
  }
}

/* Prépare la trame de réponse : sera envoyée pendant la PROCHAINE transaction */
static void build_frame() {
  uint16_t lux, mm; bool ok, cmd; uint8_t thr;
  portENTER_CRITICAL(&mux);
  lux = g_lux; mm = g_dist_mm; ok = g_dist_ok; thr = g_thr_cm; cmd = g_cmd_ok;
  portEXIT_CRITICAL(&mux);

  txbuf[0] = 0xA5;
  txbuf[1] = 0x01 | (ok ? 0x02 : 0) | (cmd ? 0x04 : 0);
  txbuf[2] = lux >> 8;  txbuf[3] = lux & 0xFF;
  txbuf[4] = mm >> 8;   txbuf[5] = mm & 0xFF;
  txbuf[6] = thr;
  uint8_t x = 0;
  for (int i = 0; i < 7; i++) x ^= txbuf[i];
  txbuf[7] = x;
}

void setup() {
  Serial.begin(115200);

  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  analogSetPinAttenuation(PIN_LDR, ADC_11db);   /* plage 0 à 3,3 V */

  spi_bus_config_t bus;
  memset(&bus, 0, sizeof(bus));
  bus.mosi_io_num = PIN_MOSI;
  bus.miso_io_num = PIN_MISO;
  bus.sclk_io_num = PIN_SCK;
  bus.quadwp_io_num = -1;
  bus.quadhd_io_num = -1;
  bus.max_transfer_sz = BUF_LEN;

  spi_slave_interface_config_t slv;
  memset(&slv, 0, sizeof(slv));
  slv.spics_io_num = PIN_CS;
  slv.mode = 0;
  slv.queue_size = 1;

  gpio_set_pull_mode((gpio_num_t)PIN_SCK,  GPIO_PULLUP_ONLY);
  gpio_set_pull_mode((gpio_num_t)PIN_MOSI, GPIO_PULLUP_ONLY);
  gpio_set_pull_mode((gpio_num_t)PIN_CS,   GPIO_PULLUP_ONLY);

  esp_err_t r = spi_slave_initialize(SPI3_HOST, &bus, &slv, SPI_DMA_DISABLED);
  Serial.printf("spi_slave_initialize: %d\n", r);

  xTaskCreatePinnedToCore(sensorTask, "sensors", 4096, NULL, 1, NULL, 0);
  delay(300);
  build_frame();
  Serial.println("ESP32 SPI slave pret");
}

void loop() {
  memset(rxbuf, 0, BUF_LEN);

  spi_slave_transaction_t t;
  memset(&t, 0, sizeof(t));
  t.length = FRAME_LEN * 8;
  t.tx_buffer = txbuf;
  t.rx_buffer = rxbuf;

  spi_slave_transmit(SPI3_HOST, &t, portMAX_DELAY);

  /* Commande reçue : 0x01 = lire, 0x03 = écrire le seuil (cm) */
  bool cmd_ok = false;
  if (rxbuf[0] == 0x03 && rxbuf[1] >= 2 && rxbuf[1] <= 250) {
    g_thr_cm = rxbuf[1];
    cmd_ok = true;
  }
  g_cmd_ok = cmd_ok;

  build_frame();   /* à envoyer à la prochaine trame */

  static uint32_t count = 0;
  if ((++count % 10) == 0) {
    Serial.printf("lux=%u dist=%u mm ok=%d seuil=%u cm\n",
                  (unsigned)g_lux, (unsigned)g_dist_mm, (int)g_dist_ok, (unsigned)g_thr_cm);
  }
}