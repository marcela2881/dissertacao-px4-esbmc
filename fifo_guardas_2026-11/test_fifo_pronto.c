/* test_fifo_pronto.c  (comentario 42 do orientador)
 *
 * Caminho "dado pronto" do FIFO do acelerometro BMI088 (PX4, commit 8be2590c15),
 * em src/drivers/imu/bosch/bmi088/BMI088_Accelerometer.cpp, RunImpl(), case FIFO_READ:
 *
 *     if (_data_ready_interrupt_enabled) {
 *         ... if ((now - drdy_timestamp_sample) < _fifo_empty_interval_us) { samples = _fifo_samples; }
 *     }
 *     if (samples == 0) { ...leitura do contador FIFO (modelada em test_fifo_guardas.c, com G1 e G2)... }
 *     if (samples >= 1) { FIFORead(timestamp_sample, samples); }
 *
 * Neste caminho G2 (samples > FIFO_MAX_SAMPLES) NAO se aplica: 'samples' vem de _fifo_samples,
 * que ConfigureSampleRate() calcula como min((float)_fifo_empty_interval_us/(1e6f/RATE), (float)FIFO_MAX_SAMPLES).
 * Logo, a protecao do buffer neste caminho depende desse invariante (_fifo_samples <= 32), e nao de G1/G2.
 *
 * Constantes (mesmas de test_fifo_guardas.c): FIFO::SIZE=1024, sizeof(FIFO::DATA)=7, FIFO_MAX_SAMPLES=32,
 * sizeof(FIFOTransferBuffer)=4+32*7=228.
 *
 * Propriedades (escolher com -DPROP=...):
 *   PROP=2  transfer_size <= sizeof(FIFOTransferBuffer)      (o SPI nao escreve alem do buffer; G3 so limita a 1024)
 *   PROP=3  accel.samples <= 32 dentro do laco de FIFORead()  (o vetor x[32] de sensor_accel_fifo nao estoura)
 * Variantes de hipotese sobre _fifo_samples:
 *   (padrao)      _fifo_samples <= FIFO_MAX_SAMPLES  (invariante de ConfigureSampleRate)
 *   -DCFG_LIVRE   _fifo_samples qualquer uint8_t (0..255): mostra o que o codigo NAO garante sozinho
 * Compilar para o CBMC com -DUSE_CBMC.
 */
#include <assert.h>
#include <stdint.h>
#include <stddef.h>
#ifdef USE_CBMC
#define ASSUME(c) __CPROVER_assume(c)
#else
#define ASSUME(c) __ESBMC_assume(c)
#endif
extern unsigned int nondet_uint(void);
extern unsigned char nondet_uchar(void);
#ifndef PROP
#define PROP 2
#endif
#define FIFO_SIZE        1024u
#define DATA_SIZE        7u
#define FIFO_MAX_SAMPLES 32u
#define BUF_BYTES        (4u + FIFO_MAX_SAMPLES * DATA_SIZE)   /* 228 */

static size_t min_sz(size_t a, size_t b) { return a < b ? a : b; }

int main(void)
{
	uint8_t fifo_samples = nondet_uchar();                      /* _fifo_samples */
#ifndef CFG_LIVRE
	ASSUME(fifo_samples <= FIFO_MAX_SAMPLES);                   /* ConfigureSampleRate */
#endif
	uint8_t samples = fifo_samples;                             /* samples = _fifo_samples; */
	if (samples < 1) return 0;                                  /* so ha leitura se samples >= 1 */

	size_t transfer_size = min_sz((size_t)samples * DATA_SIZE + 4u, FIFO_SIZE);   /* G3 */
#if PROP == 2
	assert(transfer_size <= BUF_BYTES);
#else
	/* PROP 3: laco de FIFORead(); o buffer devolvido pelo SPI tem transfer_size bytes e o contador
	   de bytes pode ser qualquer valor de 14 bits menor que FIFO::SIZE (senao FIFORead retorna antes). */
	unsigned int fifo_byte_counter = nondet_uint();
	ASSUME(fifo_byte_counter < FIFO_SIZE && fifo_byte_counter != 0x8000u);
	unsigned int idx = 0, nsamp = 0;
	unsigned int lim = fifo_byte_counter < (transfer_size - 4u) ? fifo_byte_counter : (unsigned int)(transfer_size - 4u);
	while (idx < lim) {
		unsigned char h = nondet_uchar();
		if ((h & 0xFC) == 0x84) {            /* header de sensor_data_frame: 100001xx do datasheet do BMI088; conferir o valor em Bosch_BMI088_Accelerometer_Registers.hpp */
			assert(nsamp < FIFO_MAX_SAMPLES);   /* accel.x[accel.samples] */
			nsamp++;
			idx += 7;
		} else {
			idx += 1;                         /* demais quadros: pelo menos 1 byte */
		}
	}
#endif
	return 0;
}
