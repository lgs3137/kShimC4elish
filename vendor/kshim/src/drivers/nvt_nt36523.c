/* SPDX-License-Identifier: MIT
 * Novatek NT36523 (CSOT) GENI SPI touch driver with embedded deflate FW upload.
 */
#include <nvt_nt36523.h>
#include <nvt_csot_fw.h>
#include <string.h>

#define QUP_SPI4_BASE            0x00990000ULL
#define TLMM_BASE                0x0F000000ULL
#define TLMM_IN_OUT(g)           (TLMM_BASE + 0x1000ULL * (g) + 0x04ULL)
#define ELISH_TS_CS_GPIO         11U
#define ELISH_TS_IRQ_GPIO        39U

/* GENI SE registers */
#define SE_SPI_TRANS_CFG         0x025CU
#define SE_SPI_WORD_LEN          0x0268U
#define SE_SPI_TX_TRANS_LEN      0x026CU
#define SE_SPI_RX_TRANS_LEN      0x0270U
#define SE_GENI_M_CMD0           0x0600U
#define SE_GENI_M_IRQ_STATUS     0x0610U
#define SE_GENI_M_IRQ_CLEAR      0x0618U
#define SE_GENI_TX_FIFOn         0x0700U
#define SE_GENI_RX_FIFOn         0x0780U
#define GENI_SER_M_CLK_CFG       0x0048U
#define SE_GENI_FORCE_DEFAULT    0x0020U
#define SE_GENI_OUTPUT_CTRL      0x0024U
#define SE_GSI_EVENT_EN          0x0218U
#define SE_SPI_CPHA              0x0224U
#define SE_SPI_CPOL              0x0230U
#define SE_GENI_DMA_MODE_EN      0x0258U
#define SE_GENI_M_IRQ_EN         0x0614U
#define GENI_FW_REVISION_RO      0x1068U
#define TLMM_CFG(g)              (TLMM_BASE + 0x1000ULL * (g))

#define M_CMD_OP_TX_ONLY         (1U << 27)
#define M_CMD_OP_RX_ONLY         (2U << 27)
#define M_CMD_OP_TX_RX           (3U << 27)
#define M_IRQ_CMD_DONE           (1U << 0)

#define NVT_SWRST_N8_ADDR        0x03F0FEU
#define NVT_BOOT_RDY_ADDR        0x03F104U
#define NVT_EVENT_BUF_ADDR       0x021C00U
#define NVT_SPI_READ_CMD         0x80U
#define NVT_SPI_WRITE_CMD        0x00U

/* -------------------------------------------------------------------------
 * Minimal raw-deflate decompressor (RFC 1951)
 * ------------------------------------------------------------------------- */
typedef struct {
    const uint8_t *src;
    uint32_t src_len, src_pos, bitbuf, bitcnt;
    uint8_t *dst;
    uint32_t dst_cap, dst_pos;
} inf_t;

typedef struct {
    uint16_t counts[16];
    uint16_t symbols[288];
} huff_t;

static uint32_t inf_bits(inf_t *s, uint32_t n) {
    while (s->bitcnt < n) {
        uint8_t b = (s->src_pos < s->src_len) ? s->src[s->src_pos++] : 0;
        s->bitbuf |= ((uint32_t)b) << s->bitcnt;
        s->bitcnt += 8U;
    }
    uint32_t v = s->bitbuf & ((1U << n) - 1U);
    s->bitbuf >>= n;
    s->bitcnt -= n;
    return v;
}

static int huff_build(huff_t *h, const uint8_t *lengths, uint32_t num) {
    uint16_t offs[16];
    memset(h->counts, 0, sizeof(h->counts));
    for (uint32_t i = 0; i < num; ++i) h->counts[lengths[i]]++;
    h->counts[0] = 0;
    uint16_t total = 0;
    for (uint32_t i = 1; i <= 15; ++i) {
        offs[i] = total;
        total = (uint16_t)(total + h->counts[i]);
    }
    for (uint32_t i = 0; i < num; ++i) {
        if (lengths[i]) h->symbols[offs[lengths[i]]++] = (uint16_t)i;
    }
    return 0;
}

static int huff_decode(inf_t *s, const huff_t *h) {
    int code = 0, first = 0, index = 0;
    for (int len = 1; len <= 15; ++len) {
        code |= (int)inf_bits(s, 1U);
        int count = h->counts[len];
        if (code - count < first) return h->symbols[index + (code - first)];
        index += count;
        first += count;
        first <<= 1;
        code <<= 1;
    }
    return -1;
}

static int raw_inflate(const uint8_t *src, uint32_t src_len, uint8_t *dst, uint32_t dst_cap) {
    static const uint16_t lbase[29] = {
        3,4,5,6,7,8,9,10,11,13,15,17,19,23,27,31,35,43,51,59,67,83,99,115,131,163,195,227,258
    };
    static const uint8_t lext[29] = {
        0,0,0,0,0,0,0,0,1,1,1,1,2,2,2,2,3,3,3,3,4,4,4,4,5,5,5,5,0
    };
    static const uint16_t dbase[30] = {
        1,2,3,4,5,7,9,13,17,25,33,49,65,97,129,193,257,385,513,769,
        1025,1537,2049,3073,4097,6145,8193,12289,16385,24577
    };
    static const uint8_t dext[30] = {
        0,0,0,0,1,1,2,2,3,3,4,4,5,5,6,6,7,7,8,8,9,9,10,10,11,11,12,12,13,13
    };
    static const uint8_t order[19] = {
        16,17,18,0,8,7,9,6,10,5,11,4,12,3,13,2,14,1,15
    };
    inf_t s = {src, src_len, 0, 0, 0, dst, dst_cap, 0};
    uint32_t bfinal = 0;
    do {
        bfinal = inf_bits(&s, 1U);
        uint32_t btype = inf_bits(&s, 2U);
        if (btype == 0U) {
            s.bitbuf = 0; s.bitcnt = 0;
            if (s.src_pos + 4U > s.src_len) return -1;
            uint16_t len = (uint16_t)(s.src[s.src_pos] | (s.src[s.src_pos + 1] << 8));
            s.src_pos += 4U;
            if (s.src_pos + len > s.src_len || s.dst_pos + len > s.dst_cap) return -1;
            memcpy(&s.dst[s.dst_pos], &s.src[s.src_pos], len);
            s.src_pos += len; s.dst_pos += len;
        } else if (btype == 1U || btype == 2U) {
            huff_t litlen, dist;
            if (btype == 1U) {
                uint8_t ll[288], dl[32];
                for (uint32_t i = 0; i < 144; ++i) ll[i] = 8;
                for (uint32_t i = 144; i < 256; ++i) ll[i] = 9;
                for (uint32_t i = 256; i < 280; ++i) ll[i] = 7;
                for (uint32_t i = 280; i < 288; ++i) ll[i] = 8;
                for (uint32_t i = 0; i < 32; ++i) dl[i] = 5;
                huff_build(&litlen, ll, 288);
                huff_build(&dist, dl, 32);
            } else {
                uint32_t hlit = inf_bits(&s, 5U) + 257U;
                uint32_t hdist = inf_bits(&s, 5U) + 1U;
                uint32_t hclen = inf_bits(&s, 4U) + 4U;
                uint8_t cl[19] = {0}, lens[320] = {0};
                for (uint32_t i = 0; i < hclen; ++i) cl[order[i]] = (uint8_t)inf_bits(&s, 3U);
                huff_t clt;
                huff_build(&clt, cl, 19);
                uint32_t n = 0;
                while (n < hlit + hdist) {
                    int sym = huff_decode(&s, &clt);
                    if (sym < 0) return -1;
                    if (sym < 16) {
                        lens[n++] = (uint8_t)sym;
                    } else {
                        uint8_t val = (sym == 16) ? lens[n - 1] : 0;
                        uint32_t rep = (sym == 16) ? 3U + inf_bits(&s, 2U) :
                                       (sym == 17) ? 3U + inf_bits(&s, 3U) : 11U + inf_bits(&s, 7U);
                        while (rep-- && n < hlit + hdist) lens[n++] = val;
                    }
                }
                huff_build(&litlen, lens, hlit);
                huff_build(&dist, lens + hlit, hdist);
            }
            for (;;) {
                int sym = huff_decode(&s, &litlen);
                if (sym < 0) return -1;
                if (sym < 256) {
                    if (s.dst_pos >= s.dst_cap) return -1;
                    s.dst[s.dst_pos++] = (uint8_t)sym;
                } else if (sym == 256) {
                    break;
                } else {
                    uint32_t lidx = (uint32_t)(sym - 257);
                    if (lidx >= 29U) return -1;
                    uint32_t mlen = lbase[lidx] + inf_bits(&s, lext[lidx]);
                    int dsym = huff_decode(&s, &dist);
                    if (dsym < 0 || dsym >= 30) return -1;
                    uint32_t dval = dbase[dsym] + inf_bits(&s, dext[dsym]);
                    if (dval > s.dst_pos || s.dst_pos + mlen > s.dst_cap) return -1;
                    for (uint32_t k = 0; k < mlen; ++k) {
                        s.dst[s.dst_pos] = s.dst[s.dst_pos - dval];
                        s.dst_pos++;
                    }
                }
            }
        } else {
            return -1;
        }
    } while (!bfinal);
    return (int)s.dst_pos;
}

/* -------------------------------------------------------------------------
 * GPIO Bit-Bang SPI Mode 0 + NT36523
 * ------------------------------------------------------------------------- */
static inline uint32_t mmio_r32(uintptr_t a) { return *(volatile uint32_t *)a; }
static inline void mmio_w32(uintptr_t a, uint32_t v) { *(volatile uint32_t *)a = v; }

static void nvt_delay(kshim_nvt_touch_t *nvt, uint32_t us) {
    (void)nvt;
    uint64_t frq = 0, start = 0, now = 0;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(frq));
    __asm__ volatile("mrs %0, cntvct_el0" : "=r"(start));
    if (!frq) frq = 19200000ULL;
    uint64_t ticks = (frq * (uint64_t)us + 999999ULL) / 1000000ULL;
    do {
        __asm__ volatile("mrs %0, cntvct_el0" : "=r"(now));
    } while ((uint64_t)(now - start) < ticks);
}

static inline void gpio_out(uintptr_t in_out_addr, bool high) {
    uint32_t v = mmio_r32(in_out_addr);
    if (high) v |= (1U << 1); else v &= ~(1U << 1);
    mmio_w32(in_out_addr, v);
}

static inline bool gpio_in(uintptr_t in_out_addr) {
    return (mmio_r32(in_out_addr) & 1U) != 0U;
}

static inline void spi_half_clk(void) {
    nvt_delay(NULL, 1);
}

static int bb_spi_xfer(kshim_nvt_touch_t *nvt, const uint8_t *tx, uint8_t *rx, uint32_t len) {
    if (!len) return -1;
    uintptr_t miso = nvt->miso_base + 0x04ULL;
    uintptr_t mosi = nvt->mosi_base + 0x04ULL;
    uintptr_t sclk = nvt->sclk_base + 0x04ULL;

    gpio_out(sclk, false);
    gpio_out(nvt->cs_gpio_addr, false);
    spi_half_clk();

    for (uint32_t i = 0; i < len; ++i) {
        uint8_t out_b = tx ? tx[i] : 0x00U;
        uint8_t in_b = 0;
        for (int bit = 7; bit >= 0; --bit) {
            gpio_out(mosi, ((out_b >> bit) & 1U) != 0U);
            spi_half_clk();
            gpio_out(sclk, true);
            if (gpio_in(miso)) in_b |= (uint8_t)(1U << bit);
            spi_half_clk();
            gpio_out(sclk, false);
        }
        if (rx) rx[i] = in_b;
    }

    spi_half_clk();
    gpio_out(nvt->cs_gpio_addr, true);
    return 0;
}

static int nvt_set_page(kshim_nvt_touch_t *nvt, uint32_t addr) {
    uint8_t buf[3] = {0xFFU, (uint8_t)((addr >> 15) & 0xFFU), (uint8_t)((addr >> 7) & 0xFFU)};
    return bb_spi_xfer(nvt, buf, NULL, 3U);
}

static int nvt_write_byte(kshim_nvt_touch_t *nvt, uint32_t addr, uint8_t val) {
    int rc = nvt_set_page(nvt, addr);
    if (rc) return rc;
    uint8_t buf[2] = {(uint8_t)((addr & 0x7FU) | NVT_SPI_WRITE_CMD), val};
    return bb_spi_xfer(nvt, buf, NULL, 2U);
}

static int nvt_read_buf(kshim_nvt_touch_t *nvt, uint32_t addr, uint8_t *out, uint32_t len) {
    if (len > 60U) return -1;
    int rc = nvt_set_page(nvt, addr);
    if (rc) return rc;
    uint8_t tx[64] = {0}, rx[64] = {0};
    tx[0] = (uint8_t)((addr & 0x7FU) | NVT_SPI_READ_CMD);
    rc = bb_spi_xfer(nvt, tx, rx, len + 2U);
    if (!rc) memcpy(out, &rx[2], len);
    return rc;
}

static int nvt_write_block(kshim_nvt_touch_t *nvt, uint32_t sram_addr, const uint8_t *data, uint32_t size) {
    uint32_t off = 0;
    while (off < size) {
        uint32_t chunk = size - off;
        if (chunk > 60U) chunk = 60U;
        uint32_t dst = sram_addr + off;
        uint32_t page_rem = 128U - (dst & 0x7FU);
        if (chunk > page_rem) chunk = page_rem;
        int rc = nvt_set_page(nvt, dst);
        if (rc) return rc;
        uint8_t tx[64];
        tx[0] = (uint8_t)((dst & 0x7FU) | NVT_SPI_WRITE_CMD);
        memcpy(&tx[1], &data[off], chunk);
        rc = bb_spi_xfer(nvt, tx, NULL, chunk + 1U);
        if (rc) return rc;
        off += chunk;
    }
    return 0;
}

static uint32_t rd_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

int kshim_nvt_init(kshim_nvt_touch_t *nvt, kshim_touch_t *touch,
                   const struct CrQupResources *qup,
                   uintptr_t scratch_addr, uint32_t scratch_size,
                   void (*delay_us)(void *, uint32_t), void *delay_ctx) {
    if (!nvt || !touch || !qup || !qup->bus_pins[0] || !qup->bus_pins[1] ||
        !qup->bus_pins[2] || !qup->bus_pins[3] || !qup->irq_pin ||
        !scratch_addr || scratch_size < NVT_CSOT_FW_RAW_SIZE) return 31;
    memset(nvt, 0, sizeof(*nvt));
    nvt->miso_base = qup->bus_pins[0];
    nvt->mosi_base = qup->bus_pins[1];
    nvt->sclk_base = qup->bus_pins[2];
    nvt->cs_gpio_addr = qup->bus_pins[3] + 0x04ULL;
    nvt->irq_gpio_addr = qup->irq_pin + 0x04ULL;
    nvt->touch = touch;
    nvt->delay_us = delay_us;
    nvt->delay_context = delay_ctx;

    /* Configure GPIO 9=MISO(in), 8=MOSI(out), 10=SCLK(out), 11=CS(out high), 39=IRQ(in pull-up) */
    mmio_w32(nvt->miso_base, (2U << 6) | 1U);
    mmio_w32(nvt->mosi_base, (1U << 9) | (2U << 6) | 0U);
    mmio_w32(nvt->sclk_base, (1U << 9) | (2U << 6) | 0U);
    mmio_w32(qup->bus_pins[3], (1U << 9) | (2U << 6) | 0U);
    __asm__ volatile("dsb sy" ::: "memory");
    gpio_out(nvt->sclk_base + 0x04ULL, false);
    gpio_out(nvt->cs_gpio_addr, true);
    mmio_w32(qup->irq_pin, (3U << 6) | 3U);
    __asm__ volatile("dsb sy" ::: "memory");

    uint32_t cfg10 = mmio_r32(nvt->sclk_base);
    gpio_out(nvt->mosi_base + 4ULL, false); nvt_delay(nvt, 2);
    uint32_t m_lo = gpio_in(nvt->mosi_base + 4ULL) ? 1U : 0U;
    gpio_out(nvt->mosi_base + 4ULL, true); nvt_delay(nvt, 2);
    uint32_t m_hi = gpio_in(nvt->mosi_base + 4ULL) ? 1U : 0U;
    gpio_out(nvt->sclk_base + 4ULL, false); nvt_delay(nvt, 2);
    uint32_t k_lo = gpio_in(nvt->sclk_base + 4ULL) ? 1U : 0U;
    gpio_out(nvt->sclk_base + 4ULL, true); nvt_delay(nvt, 2);
    uint32_t k_hi = gpio_in(nvt->sclk_base + 4ULL) ? 1U : 0U;
    gpio_out(nvt->sclk_base + 4ULL, false);
    nvt->last_irq_stat = (m_lo << 12) | (m_hi << 8) | (k_lo << 4) | k_hi;
    nvt->last_clk_cfg = cfg10;

    /* Enter Bootloader mode (0x69) FIRST, then test write/read 0xA5 at 0x021C00 */
    (void)nvt_write_byte(nvt, NVT_SWRST_N8_ADDR, 0x69U);
    nvt_delay(nvt, 35000U);
    (void)nvt_write_byte(nvt, NVT_EVENT_BUF_ADDR, 0xA5U);

    /* Inflate CSOT firmware into unused tail of Display Reserved */
    uint8_t *fw = (uint8_t *)scratch_addr;
    int inflated = raw_inflate(kNvtCsotFwDeflate, NVT_CSOT_FW_DEF_SIZE, fw, NVT_CSOT_FW_RAW_SIZE);
    if (inflated != (int)NVT_CSOT_FW_RAW_SIZE) return 33;

    uint32_t ilm_bin  = rd_le32(fw + 0x00);
    uint32_t ilm_sram = 0x100000U + rd_le32(fw + 0x04);
    uint32_t ilm_sz   = rd_le32(fw + 0x08);
    uint32_t dlm_sram = 0x100000U + rd_le32(fw + 0x0C);
    uint32_t dlm_bin  = rd_le32(fw + 0x10);
    uint32_t dlm_sz   = rd_le32(fw + 0x14);
    if (ilm_bin + ilm_sz > NVT_CSOT_FW_RAW_SIZE || dlm_bin + dlm_sz > NVT_CSOT_FW_RAW_SIZE) return 34;

    /* Bootloader reset -> write ILM & DLM -> boot ready */
    (void)nvt_write_byte(nvt, NVT_SWRST_N8_ADDR, 0x69U);
    nvt_delay(nvt, 35000U);

    (void)nvt_write_block(nvt, ilm_sram, fw + ilm_bin, ilm_sz);
    (void)nvt_write_block(nvt, dlm_sram, fw + dlm_bin, dlm_sz);

    (void)nvt_write_byte(nvt, NVT_BOOT_RDY_ADDR, 0xAAU);
    (void)nvt_write_byte(nvt, NVT_SWRST_N8_ADDR, 0x00U);
    nvt_delay(nvt, 50000U);

    nvt->initialized = true;
    return 0;
}

int kshim_nvt_poll(kshim_nvt_touch_t *nvt) {
    if (!nvt || !nvt->initialized) return 0;
    if (gpio_in(nvt->irq_gpio_addr)) return 0;

    uint8_t pt[16] = {0};
    int rc = nvt_read_buf(nvt, NVT_EVENT_BUF_ADDR, pt, 16U);
    if (rc != 0) return rc;

    nvt->last_pt0 = pt[0];
    uint8_t input_id = (uint8_t)(pt[0] >> 3);
    uint8_t status_bit = (uint8_t)(pt[0] & 0x07U);
    if (input_id == 1U && (status_bit == 1U || status_bit == 2U)) {
        uint32_t x = ((uint32_t)pt[1] << 4) | ((uint32_t)pt[3] >> 4);
        uint32_t y = ((uint32_t)pt[2] << 4) | ((uint32_t)pt[3] & 0x0FU);
        kshim_touch_contact_action_t act =
            nvt->active ? KSHIM_TOUCH_CONTACT_MOVE : KSHIM_TOUCH_CONTACT_ENTER;
        nvt->active = true;
        kshim_touch_update(nvt->touch, 0U, act, x, y);
    } else if (nvt->active && (status_bit == 3U || input_id == 0x1FU)) {
        nvt->active = false;
        kshim_touch_update(nvt->touch, 0U, KSHIM_TOUCH_CONTACT_LEAVE, 0U, 0U);
    }
    return 1;
}

void kshim_nvt_quiesce(kshim_nvt_touch_t *nvt) {
    if (!nvt) return;
    nvt->initialized = false;
    nvt->active = false;
}
