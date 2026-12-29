#ifndef _USRPSOURCE_H_
#define _USRPSOURCE_H_

#include <iio.h>

#include "usrp_complex.h"
#include "circular_buffer.h"

class usrp_source {
public:
        usrp_source(float sample_rate, long int fpga_master_clock_freq = 52000000);
        usrp_source(unsigned int decimation, long int fpga_master_clock_freq = 52000000);
        ~usrp_source();

        int open(unsigned int subdev);
        int read(complex *buf, unsigned int num_samples, unsigned int *samples_read);
        int fill(unsigned int num_samples, unsigned int *overrun);
        int tune(double freq);
        int set_freq_correction(int ppm);
        bool set_antenna(int antenna);
        bool set_gain(float gain);
        bool set_dithering(bool enable);
        void start();
        void stop();
        int flush(unsigned int flush_count = FLUSH_COUNT);
        circular_buffer *get_buffer();

        float sample_rate();

        double                  m_center_freq;
        int                     m_freq_corr;

private:
        struct iio_context *    m_ctx;
        struct iio_device *     m_phy;          // ad9361-phy
        struct iio_device *     m_rx;           // cf-ad9361-lpc
        struct iio_channel *    m_chn_i, *m_chn_q;
        struct iio_buffer *     m_buf;

        float                   m_sample_rate;
        long int                m_fpga_master_clock_freq;

        circular_buffer *       m_cb;

        static const unsigned int       FLUSH_COUNT     = 10;
        static const unsigned int       CB_LEN          = (16 * 16384);
        static const unsigned int       BUF_SAMPLES     = 32768;
        static constexpr double      XO_NOMINAL      = 40000000.0;
        static constexpr double      XO_HZ_PER_PPM   = 40.0;
};

#endif /* _USRPSOURCE_H_ */
