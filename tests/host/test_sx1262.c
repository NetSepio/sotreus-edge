// Host test of the SX1262 driver against a simulated chip: the receive check, recovery and recalibration.
// The model keeps the rules that matter for these: SetSleep only works from standby, the chip needs 500 us before it
// can be woken, a reset loses the configuration, and a full calibration tunes the image for 902-928 MHz.
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "board.h"
#include "driver/spi_master.h"
#include "esp_rom_sys.h"
#include "sx1262.h"

static int fails, checks;
#define CHECK(c) do { checks++; if (!(c)) { fails++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

enum { STDBY = 2, RX = 5 };

/* What a configuration leaves in the chip. Plain bytes, so two states compare with memcmp. */
typedef struct {
    uint8_t reg[0x1000];
    uint8_t tcxo[4], dio2, regulator, packet_type, base[2], image[2], freq[4], pa[4], tx[2], mod[4], pkt[6], irq[8];
} setup_t;

static struct {
    setup_t s;
    uint8_t mode;
    bool sleeping, slept;
    bool dead;            /* BUSY stuck high, also through a reset */
    bool rx_refused;      /* SetRx has no effect until a reset */
    bool gain_stuck;      /* cleared by a full calibration after a sleep, not by anything less */
    int64_t now_us, slept_at;
    int resets, calibrations, violations;
} chip;

static void chip_power_on(void)
{
    memset(&chip.s, 0, sizeof(chip.s));
    chip.s.reg[0x740] = 0x14;
    chip.s.reg[0x741] = 0x24;
    chip.s.reg[0x736] = 0x0d;
    chip.s.reg[0x889] = 0x01;
    chip.s.reg[0x8ac] = 0x94;
    chip.s.reg[0x8d8] = 0xc8;
    chip.mode = STDBY;
    chip.sleeping = chip.slept = chip.rx_refused = false;
}

void esp_rom_delay_us(uint32_t us) { chip.now_us += us; }
void vTaskDelay(TickType_t ticks) { chip.now_us += (int64_t)ticks * 1000; }

int gpio_get_level(gpio_num_t pin)
{
    return pin == PIN_LORA_BUSY && (chip.dead || chip.sleeping);
}

esp_err_t gpio_set_level(gpio_num_t pin, uint32_t level)
{
    static uint32_t rst = 1;
    if (pin != PIN_LORA_RST) return ESP_OK;
    if (level && !rst && !chip.dead) {
        chip_power_on();
        chip.resets++;
    }
    rst = level;
    return ESP_OK;
}

#define TAKE(field) memcpy(chip.s.field, p, sizeof(chip.s.field))

esp_err_t spi_device_polling_transmit(spi_device_handle_t dev, spi_transaction_t *t)
{
    (void)dev;
    const uint8_t *tx = t->tx_buffer, *p = tx + 1;
    uint8_t *rx = t->rx_buffer;
    size_t n = t->length / 8;
    if (rx) memset(rx, 0, n);
    if (chip.dead) return ESP_OK;
    if (chip.sleeping) { /* the falling NSS edge wakes it; the command itself is lost */
        if (tx[0] != 0xc0 || chip.now_us - chip.slept_at < 500) chip.violations++;
        chip.sleeping = false;
        chip.mode = STDBY;
        return ESP_OK;
    }
    unsigned addr = n >= 3 ? (unsigned)(p[0] << 8 | p[1]) & 0xfff : 0;
    switch (tx[0]) {
    case 0x84: /* SetSleep */
        if (chip.mode != STDBY || p[0] != 0x04) chip.violations++;
        chip.sleeping = chip.slept = true;
        chip.slept_at = chip.now_us;
        chip.s.reg[0x8ac] = 0x94; /* the RX gain register is not kept in sleep */
        break;
    case 0x80: chip.mode = STDBY; break;
    case 0x82: if (!chip.rx_refused) chip.mode = RX; break;
    case 0x89: /* Calibrate */
        if (chip.mode != STDBY) chip.violations++;
        chip.calibrations++;
        if (p[0] == 0x7f && chip.slept) chip.gain_stuck = false;
        chip.slept = false;
        chip.s.image[0] = 0xe1;
        chip.s.image[1] = 0xe9;
        break;
    case 0x98: TAKE(image); break;
    case 0x97: TAKE(tcxo); break;
    case 0x9d: chip.s.dio2 = p[0]; break;
    case 0x96: chip.s.regulator = p[0]; break;
    case 0x8a: chip.s.packet_type = p[0]; break;
    case 0x8f: TAKE(base); break;
    case 0x86: TAKE(freq); break;
    case 0x95: TAKE(pa); break;
    case 0x8e: TAKE(tx); break;
    case 0x8b: TAKE(mod); break;
    case 0x8c: TAKE(pkt); break;
    case 0x08: TAKE(irq); break;
    case 0x0d: chip.s.reg[addr] = p[2]; break;
    case 0x1d: rx[4] = chip.s.reg[addr]; break;
    case 0xc0: rx[1] = (uint8_t)(chip.mode << 4); break;
    default: break;
    }
    return ESP_OK;
}

int main(void)
{
    static setup_t good;
    chip_power_on();

    /* Nothing to check or recalibrate before the radio is set up. */
    CHECK(sx1262_check_rx() == SX_RX_FAILED && sx1262_recalibrate() == ESP_ERR_INVALID_STATE);
    CHECK(sx1262_init(NULL) == ESP_OK && chip.resets == 1);
    CHECK(sx1262_check_rx() == SX_RX_FAILED && sx1262_recalibrate() == ESP_ERR_INVALID_STATE);

    /* India LongFast, boosted receive gain: the image calibration must be the one for 863-870 MHz. */
    sx1262_cfg_t c = {.freq_mhz = 865.875f, .bw_khz = 250, .sf = 11, .cr = 5, .power_dbm = 30, .preamble = 16,
                      .sync_word = 0x2b, .rx_boosted = true};
    CHECK(sx1262_configure(&c) == ESP_OK && sx1262_start_rx() == ESP_OK && chip.mode == RX);
    good = chip.s;
    CHECK(good.image[0] == 0xd7 && good.image[1] == 0xdb && good.reg[0x8ac] == 0x96 && good.tx[0] == 22);
    CHECK(good.reg[0x740] == 0x24 && good.reg[0x741] == 0xb4 && good.dio2 == 1 && good.packet_type == 1);

    /* Receiving: the check leaves it alone. */
    CHECK(sx1262_check_rx() == SX_RX_OK && chip.resets == 1 && memcmp(&chip.s, &good, sizeof(good)) == 0);

    /* Dropped to standby without an interrupt: receive is started again, without a reset. */
    chip.mode = STDBY;
    CHECK(sx1262_check_rx() == SX_RX_RESTARTED && chip.mode == RX && chip.resets == 1);

    /* Asleep: the chip keeps its settings except the receive gain, so a restart has to put them all back. */
    sx1262_standby();
    sx1262_sleep();
    vTaskDelay(1);
    CHECK(sx1262_check_rx() == SX_RX_RESTARTED && chip.mode == RX && chip.resets == 1);
    CHECK(memcmp(&chip.s, &good, sizeof(good)) == 0);

    /* Restarting is not enough: reset, with the whole configuration put back. */
    chip.mode = STDBY;
    chip.rx_refused = true;
    CHECK(sx1262_check_rx() == SX_RX_RESET && chip.mode == RX && chip.resets == 2);
    CHECK(memcmp(&chip.s, &good, sizeof(good)) == 0);

    /* Radio gone: reported in bounded time, and picked up again once it answers. */
    chip.dead = true;
    int64_t t0 = chip.now_us;
    CHECK(sx1262_check_rx() == SX_RX_FAILED && chip.now_us - t0 < 2000000);
    chip.dead = false;
    CHECK(sx1262_check_rx() != SX_RX_FAILED && chip.mode == RX && memcmp(&chip.s, &good, sizeof(good)) == 0);

    /* The chip reset itself: its settings are gone, so starting receive alone would listen on the wrong channel. */
    chip_power_on();
    CHECK(sx1262_check_rx() == SX_RX_RESET && chip.mode == RX && memcmp(&chip.s, &good, sizeof(good)) == 0);
    chip_power_on();
    chip.mode = RX;
    CHECK(sx1262_check_rx() == SX_RX_RESET && memcmp(&chip.s, &good, sizeof(good)) == 0);

    /* A stuck gain survives a restart of receive, and goes with the recalibration. */
    chip.gain_stuck = true;
    sx1262_standby();
    sx1262_start_rx();
    CHECK(chip.gain_stuck);
    int resets = chip.resets;
    t0 = chip.now_us;
    CHECK(sx1262_recalibrate() == ESP_OK && !chip.gain_stuck && chip.mode == RX && chip.resets == resets);
    CHECK(chip.now_us - t0 < 30000);
    CHECK(memcmp(&chip.s, &good, sizeof(good)) == 0);
    CHECK(sx1262_check_rx() == SX_RX_OK);

    CHECK(chip.violations == 0);
    printf("sx1262: %d checks, %d failures\n", checks, fails);
    return fails ? 1 : 0;
}
