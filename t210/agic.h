#pragma once

#include <cstdint>

// APE's GIC. Target bit 0 drives host SPI 102, bit 1 drives the
// ADSP IRQ input. Interfaces have separate priority masks and active IDs.
void agic_reset();
void agic_mailbox(unsigned box, bool full);
void agic_set_spi(unsigned spi, bool asserted);
bool agic_irq();

uint32_t agic_dist_read(bool dsp, uint32_t off, unsigned size);
void agic_dist_write(uint32_t off, unsigned size, uint32_t val);
uint32_t agic_cpu_read(bool dsp, uint32_t off);
void agic_cpu_write(bool dsp, uint32_t off, uint32_t val);
