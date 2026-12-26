/*
 * LilyGO T-FPGA: the AXP2101 power chip feeds the FPGA. Until its supplies are on, the
 * Gowin programmer does not find the FPGA.
 *
 * The I/O voltages are for signals of 3.3 V, except for bank 3 (connector P3): that is
 * fixed at 1.8 V, because the RAM inside the FPGA shares it.
 * The supply pins of the PMOD connectors (BLDO1, BLDO2) and the charger are not touched.
 * Registers as in https://github.com/lewisxhe/XPowersLib
 */
#include "board_power.h"
#include "app-config.h"

#if CONFIG_BOARD_LILYGO_T_FPGA
#include "driver/i2c_master.h"
#include "esp_log.h"

static const char *TAG = "power";

#define AXP2101_ADDR    0x34
#define REG_CHIP_ID     0x03                    // reads 0x4A
#define REG_DC_ON       0x80                    // bit 3: DC4
#define REG_DC4_VOLT    0x85                    // 0.5 V + n * 10 mV, up to 1.2 V
#define REG_LDO_ON      0x90                    // bits 0-3: ALDO1-4
#define REG_ALDO1_VOLT  0x92                    // 0.5 V + n * 100 mV, ALDO2-4 follow

static i2c_master_dev_handle_t dev;

static esp_err_t rd(uint8_t reg, uint8_t *val)
{
    return i2c_master_transmit_receive(dev, &reg, 1, val, 1, 50);
}

// Changes only the bits in 'mask', and checks that they arrived
static esp_err_t wr(uint8_t reg, uint8_t mask, uint8_t bits)
{
    uint8_t v, back;
    esp_err_t err = rd(reg, &v);
    if (err != ESP_OK) return err;
    const uint8_t buf[2] = { reg, (uint8_t)((v & ~mask) | bits) };
    err = i2c_master_transmit(dev, buf, sizeof(buf), 50);
    if (err == ESP_OK) err = rd(reg, &back);
    if (err == ESP_OK && (back & mask) != bits) err = ESP_ERR_INVALID_RESPONSE;
    return err;
}

esp_err_t board_power_init(void)
{
    i2c_master_bus_handle_t bus;
    const i2c_master_bus_config_t bc = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = PMU_SDA_PIN,
        .scl_io_num = PMU_SCL_PIN,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    const i2c_device_config_t dc = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = AXP2101_ADDR,
        .scl_speed_hz = 100000,
    };
    esp_err_t err = i2c_new_master_bus(&bc, &bus);
    if (err == ESP_OK) err = i2c_master_bus_add_device(bus, &dc, &dev);
    uint8_t id = 0;
    if (err == ESP_OK) err = i2c_master_probe(bus, AXP2101_ADDR, 50);
    if (err == ESP_OK) err = rd(REG_CHIP_ID, &id);
    if (err != ESP_OK || id != 0x4A) {
        ESP_LOGW(TAG, "no AXP2101 (%s, id 0x%02x): the FPGA stays off", esp_err_to_name(err), id);
        return err != ESP_OK ? err : ESP_ERR_NOT_FOUND;
    }
    // First all voltages, then on
    static const uint16_t aldo_mv[4] = { 3300, 3300, 3300, 1800 };      // I/O banks 0-3
    err = wr(REG_DC4_VOLT, 0x7f, (1200 - 500) / 10);                    // FPGA core 1.2 V
    for (int i = 0; i < 4 && err == ESP_OK; i++) {
        err = wr(REG_ALDO1_VOLT + i, 0x1f, (aldo_mv[i] - 500) / 100);
    }
    if (err == ESP_OK) err = wr(REG_DC_ON, 1 << 3, 1 << 3);
    if (err == ESP_OK) err = wr(REG_LDO_ON, 0x0f, 0x0f);
    if (err == ESP_OK) ESP_LOGI(TAG, "FPGA power on: core 1.2 V, P5 3.3 V, P3 1.8 V");
    else ESP_LOGE(TAG, "AXP2101: %s", esp_err_to_name(err));
    return err;
}
#else
esp_err_t board_power_init(void) { return ESP_OK; }
#endif
