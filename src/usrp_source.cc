#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include <iio.h>

#include "usrp_source.h"

usrp_source::usrp_source(float sample_rate, long int fpga_master_clock_freq) {
        m_ctx = 0; m_phy = 0; m_rx = 0;
        m_chn_i = 0; m_chn_q = 0; m_buf = 0;
        m_center_freq = 0.0;
        m_freq_corr = 0;
        m_fpga_master_clock_freq = fpga_master_clock_freq;
        m_sample_rate = 2083333.0;            // 100/13 MHz: минималка AD9363 = GSM-кратная
        m_cb = new circular_buffer(CB_LEN, sizeof(complex), 0);
}

usrp_source::usrp_source(unsigned int decimation, long int fpga_master_clock_freq) {
        m_ctx = 0; m_phy = 0; m_rx = 0;
        m_chn_i = 0; m_chn_q = 0; m_buf = 0;
        m_center_freq = 0.0;
        m_freq_corr = 0;
        m_fpga_master_clock_freq = fpga_master_clock_freq;
        m_sample_rate = 2083333.0;
        m_cb = new circular_buffer(CB_LEN, sizeof(complex), 0);
}

usrp_source::~usrp_source() {
        if(m_buf) iio_buffer_destroy(m_buf);
        if(m_ctx) iio_context_destroy(m_ctx);
        delete m_cb;
}

int usrp_source::open(const char *uri) {
        if(uri && *uri) {
                // libiio 0.x: сетевой контекст строится по имени хоста.
                // Опция -d принимает URI вида ip:192.168.1.103 —
                // префикс откусываем, он нужен только libiio 1.0.
                if(!strncmp(uri, "ip:", 3))
                        uri += 3;
                m_ctx = iio_create_network_context(uri);
        } else
                m_ctx = iio_create_local_context();
        if(!m_ctx) {
                fprintf(stderr, "error: can't create IIO context (%s)\n",
                    uri && *uri ? uri : "local");
                fprintf(stderr, "Running on a PC? Try: kal -d ip:192.168.2.1 "
                    "(Pluto via USB) or -d ip:<pluto-address>\n");
                return -1;
        }

        m_phy = iio_context_find_device(m_ctx, "ad9361-phy");
        m_rx = iio_context_find_device(m_ctx, "cf-ad9361-lpc");
        if(!m_phy || !m_rx) {
                fprintf(stderr, "error: AD9361 devices not found in context "
                    "(%s)\n", uri && *uri ? uri : "local");
                fprintf(stderr, "Running on a PC? Try: kal -d ip:192.168.2.1 "
                    "(Pluto via USB) or -d ip:<pluto-address>\n");
                return -1;
        }

        m_chn_i = iio_device_find_channel(m_phy, "voltage0", false);
        if(m_chn_i) {
                iio_channel_attr_write(m_chn_i, "gain_control_mode", "manual");

                // Частота дискретизации и полоса в этом ядре ADI — канальные
                // атрибуты (sampling_frequency, rf_bandwidth); девайсных
                // вариантов не существует: iio_attr -d ad9361-phy их не
                // показывает, iio_info — показывает на каналах.
                //
                // 2083334 Гц (минимум AD9363, GSM-кратная); фактическое
                // значение округляется до 2083333. Сначала читаем фактическую:
                // если уже GSM-кратная и в нужном диапазоне — не пишем, чтобы
                // не сыпать warnings при занятом девайсе по сети.
                long long rate = 0;
                if(iio_channel_attr_read_longlong(m_chn_i, "sampling_frequency",
                    &rate) < 0 || rate < 2000000 || rate > 2100000) {
                        if(iio_channel_attr_write_longlong(m_chn_i,
                            "sampling_frequency", 2083334) < 0)
                                fprintf(stderr, "WARNING: sampling frequency "
                                    "write rejected, actual: %lld Hz\n", rate);
                }

                // полоса 2 МГц — тоже канальный атрибут
                iio_channel_attr_write(m_chn_i, "rf_bandwidth", "2000000");
        }

        // каналы потока живут на cf-ad9361-lpc — включаем ОБА: I и Q
        m_chn_q = iio_device_find_channel(m_rx, "voltage0", false);
        if(m_chn_q) iio_channel_enable(m_chn_q);
        struct iio_channel *m_chn_q2 = iio_device_find_channel(m_rx, "voltage1", false);
        if(m_chn_q2) iio_channel_enable(m_chn_q2);

        // interleaved-режим: в буфере идут пары int16 I,Q
        iio_device_attr_write(m_rx, "interleaved", "1");

        m_buf = iio_device_create_buffer(m_rx, BUF_SAMPLES, false);
        if(!m_buf) {
                fprintf(stderr, "error: iio_device_create_buffer\n");
                return -1;
        }

        fprintf(stderr, "Pluto: sample rate %.3f Hz\n", m_sample_rate);
        return 0;
}

float usrp_source::sample_rate() { return m_sample_rate; }

circular_buffer *usrp_source::get_buffer() { return m_cb; }

int usrp_source::tune(double freq) {
        struct iio_channel *lo;

        lo = iio_device_find_channel(m_phy, "altvoltage0", true);
        if(!lo) {
                fprintf(stderr, "error: can't find RX LO channel\n");
                return -1;
        }

        if(iio_channel_attr_write_longlong(lo, "frequency", (long long)freq) < 0) {
                fprintf(stderr, "error: tune(%f) failed!\n", freq);
                return -1;
        }
        m_center_freq = freq;
        return 1;
}

int usrp_source::set_freq_correction(int ppm) {
        // Семантика kal: положительный ppm двигает вспышку ВВЕРХ в окне.
        // LO AD9363 растёт вместе с xo, поэтому xo понижаем: 40e6 - ppm*40.
        long long xo = (long long)(XO_NOMINAL - ppm * XO_HZ_PER_PPM);

        m_freq_corr = ppm;
        if(iio_device_attr_write_longlong(m_phy, "xo_correction", xo) < 0) {
                fprintf(stderr, "error: can't set xo_correction\n");
                return -1;
        }
        fprintf(stderr, "xo_correction: %lld Hz (%+d ppm)\n", xo, ppm);
        return 0;
}

bool usrp_source::set_antenna(int antenna) { return true; }

bool usrp_source::set_dithering(bool enable) { return true; }

bool usrp_source::set_gain(float gain) {
        // на входе — единицы 0.1 dB (как у RTL), в AD9363 — dB
        if(!m_chn_i) return false;

        char val[32];
        snprintf(val, sizeof(val), "%.1f", gain / 10.0f);
        iio_channel_attr_write(m_chn_i, "gain_control_mode", "manual");
        if(iio_channel_attr_write(m_chn_i, "hardwaregain", val) < 0) {
                fprintf(stderr, "error: can't set gain\n");
                return false;
        }
        fprintf(stderr, "Setting gain: %.1f dB\n", gain / 10.0f);
        return true;
}

void usrp_source::start() {
        if(m_buf) iio_buffer_refill(m_buf);
}

void usrp_source::stop() {
        // буфер живёт до деструктора
}

int usrp_source::fill(unsigned int num_samples, unsigned int *overrun) {
        unsigned int got = 0, overruns = 0;

        while(got < num_samples) {
                if(iio_buffer_refill(m_buf) < 0) {
                        fprintf(stderr, "error: iio_buffer_refill\n");
                        if(overrun) *overrun = overruns;
                        return -1;
                }

                short *p = (short *)iio_buffer_first(m_buf, m_chn_q);
                unsigned int avail = ((char *)iio_buffer_end(m_buf) - (char *)p) / 4;
                // пар int16 в буфере; нормируем в [-1,1)

                unsigned int space;
                complex *c = (complex *)m_cb->poke(&space);
                unsigned int n = avail;
                if(n > num_samples - got) n = num_samples - got;
                if(n > space) {
                        n = space;
                        overruns++;
                }
                for(unsigned int i = 0; i < n; i++)
                        c[i] = complex((float)p[2*i] / 32768.0f,
                                       (float)p[2*i+1] / 32768.0f);
                m_cb->wrote(n);
                got += n;
        }

        if(overrun) *overrun = overruns;
        return 0;
}

int usrp_source::read(complex *buf, unsigned int num_samples,
    unsigned int *samples_read) {
        if(m_cb->read(buf, num_samples) != num_samples) {
                fprintf(stderr, "error: short read\n");
                if(samples_read) *samples_read = 0;
                return -1;
        }
        if(samples_read) *samples_read = num_samples;
        return 0;
}

int usrp_source::flush(unsigned int flush_count) {
        m_cb->flush();

        for(unsigned int i = 0; i < flush_count; i++)
                iio_buffer_refill(m_buf);

        m_cb->flush();
        return 0;
}
