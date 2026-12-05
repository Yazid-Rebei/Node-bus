#include <Arduino.h>
#include "esp_attr.h"
#include "driver/spi_slave.h"

#define PIN_SCK   18
#define PIN_MISO  19
#define PIN_MOSI  23
#define PIN_CS     5
#define FRAME_LEN  8
#define BUF_LEN   32

WORD_ALIGNED_ATTR static uint8_t txbuf[BUF_LEN];
WORD_ALIGNED_ATTR static uint8_t rxbuf[BUF_LEN];

void setup() {
  Serial.begin(115200);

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

  memset(txbuf, 0xA5, BUF_LEN);
  delay(500);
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

  memcpy(txbuf, rxbuf, FRAME_LEN);          /* écho */

  static uint32_t count = 0;
  if ((++count % 10) == 0) {
    Serial.printf("len=%u bits | RX: %02X %02X %02X %02X %02X %02X %02X %02X\n",
                  (unsigned)t.trans_len,
                  rxbuf[0], rxbuf[1], rxbuf[2], rxbuf[3],
                  rxbuf[4], rxbuf[5], rxbuf[6], rxbuf[7]);
  }
}