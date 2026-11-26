// AS5047 on J3, read-only SPI: CSn = PA15, CLK = PB3, MISO = PB4 (SPI1).
// The encoder's MOSI is tied high, so every frame it receives is 0xFFFF =
// "read ANGLECOM" and every frame it returns is the angle latched by the
// previous one: bit 15 even parity, bit 14 error flag, bits 13-0 angle.
#pragma once
#include "hw.h"

// br: SPI baud prescaler code, clock = 170 MHz / 2^(br + 1) (4 = 5.3 MHz)
static inline void encSpiInit(uint8_t br) {
  __HAL_RCC_SPI1_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  GPIOA->BSRR = GPIO_PIN_15;
  GPIO_InitTypeDef g = {};
  g.Pin = GPIO_PIN_15;
  g.Mode = GPIO_MODE_OUTPUT_PP;
  g.Pull = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &g);
  pinAF(GPIOB, 3, GPIO_AF5_SPI1);
  pinAF(GPIOB, 4, GPIO_AF5_SPI1, GPIO_PULLUP);  // no encoder reads 0xFFFF

  SPI1->CR1 = 0;
  SPI1->CR2 = 15u << SPI_CR2_DS_Pos;  // 16 bit frames
  SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_CPHA |
              ((uint32_t)(br & 7) << SPI_CR1_BR_Pos);
  SPI1->CR1 |= SPI_CR1_SPE;
}

HOT uint16_t encFrame() {
  GPIOA->BRR = GPIO_PIN_15;
  delayCycles(20);  // CSn low to first clock >= 350 ns
  *(volatile uint16_t*)&SPI1->DR = 0xFFFF;
  while (!(SPI1->SR & SPI_SR_RXNE)) {}
  uint16_t v = *(volatile uint16_t*)&SPI1->DR;
  delayCycles(6);
  GPIOA->BSRR = GPIO_PIN_15;
  return v;
}

HOT bool encParityOk(uint16_t v) {
  v ^= v >> 8;
  v ^= v >> 4;
  return !((0x6996u >> (v & 15)) & 1);
}
