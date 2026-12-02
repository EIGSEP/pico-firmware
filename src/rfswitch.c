#include "rfswitch.h"
#include "pico/stdlib.h"
#include "cJSON.h"
#include <math.h>
#include <stdlib.h>
#include "temp_simple.h"

static RFSwitch rfswitch;

// EEPROM select pins, index = address bit (LSB first). This table IS
// the wiring spec for the harness — see "RF Switch Wiring" in README.md.
static const uint rfswitch_addr_pins[RFSWITCH_ADDR_LINES] = {8, 10, 12, 14, 15};

void rfswitch_init(uint8_t app_id) {
    rfswitch.commanded_state = RF_PATH_LNA_FEED;
    rfswitch.reported_state = RF_PATH_LNA_FEED;
    // Boot starts a transition: the physical switch position is not
    // knowable until the settle timer elapses, even though the address
    // lines drive to 0 (the LNA->Feed fail-safe) immediately.
    rfswitch.in_transition = true;
    rfswitch.transition_end = make_timeout_time_ms(SWITCH_SETTLE_MS);
    for (int i = 0; i < RFSWITCH_ADDR_LINES; i++) {
        gpio_init(rfswitch_addr_pins[i]);
        gpio_set_dir(rfswitch_addr_pins[i], GPIO_OUT);
    }
    for (uint i = 0; i < RFSWITCH_NUM_THERM; i++) {
        uint adc_input;
        // GP26..GP28 are always ADC-capable; adc_input == i by layout.
        (void)adc_channel_init(RFSWITCH_THERM0_GPIO + i, &adc_input);
    }
    // External noise source: boot OFF (the failsafe level).
    gpio_init(RFSWITCH_GPIO_EXT_NS);
    gpio_set_dir(RFSWITCH_GPIO_EXT_NS, GPIO_OUT);
    gpio_put(RFSWITCH_GPIO_EXT_NS, RFSWITCH_EXT_NS_OFF);
}


void rfswitch_server(uint8_t app_id, const char *json_str) {
    cJSON *root = cJSON_Parse(json_str);
    if (!root || !cJSON_IsObject(root)) {
        cJSON_Delete(root);
        return;
    }
    cJSON *sw_state_json = cJSON_GetObjectItem(root, "sw_state");
    if (sw_state_json && cJSON_IsNumber(sw_state_json)) {
        double new_state_value = cJSON_GetNumberValue(sw_state_json);
        double integral_part = 0.0;
        bool is_exact_int = (
            isfinite(new_state_value) &&
            modf(new_state_value, &integral_part) == 0.0
        );
        // Addresses >= RFSWITCH_NUM_PATHS hold 0xFF on the EEPROMs
        // (every switch input closed, noise diode on) and must never
        // be presented on the bus.
        bool is_valid_state = (
            is_exact_int &&
            new_state_value >= 0 &&
            new_state_value < RFSWITCH_NUM_PATHS
        );
        // Only re-enter a transition when the commanded state actually
        // changes; repeated commands at the current state are no-ops
        // so we don't smear a settled position into UNKNOWN.
        if (is_valid_state) {
            int new_state = (int)new_state_value;
            if (new_state != rfswitch.commanded_state) {
                rfswitch.commanded_state = new_state;
                rfswitch.transition_end = make_timeout_time_ms(SWITCH_SETTLE_MS);
                rfswitch.in_transition = true;
            }
        }
    }
    // External noise source control line: exact 0 or 1 only; anything
    // else (missing, non-number, other values) is ignored. Independent
    // of sw_state, so one command may carry either or both.
    cJSON *ext_ns_json = cJSON_GetObjectItem(root, "ext_ns");
    if (ext_ns_json && cJSON_IsNumber(ext_ns_json)) {
        double v = cJSON_GetNumberValue(ext_ns_json);
        if (v == 0.0 || v == 1.0) {
            gpio_put(RFSWITCH_GPIO_EXT_NS, v == 1.0);
        }
    }
    cJSON_Delete(root);
}


void rfswitch_status(uint8_t app_id) {
    int reported = rfswitch.in_transition
        ? SW_STATE_UNKNOWN
        : rfswitch.reported_state;
    float volt_therm[RFSWITCH_NUM_THERM];
    for (uint i = 0; i < RFSWITCH_NUM_THERM; i++) {
        volt_therm[i] = adc_read_avg_voltage(i);
    }
    send_json(8,
        KV_STR, "sensor_name", "rfswitch",
        KV_STR, "status", "update",
        KV_INT, "app_id", app_id,
        KV_INT, "sw_state", reported,
        KV_FLOAT, "volt_therm0", volt_therm[0],
        KV_FLOAT, "volt_therm1", volt_therm[1],
        KV_FLOAT, "volt_therm2", volt_therm[2],
        KV_INT, "ext_ns", (int)gpio_get(RFSWITCH_GPIO_EXT_NS)
    );
}

void rfswitch_op(uint8_t app_id) {
    // Update all five address lines in one register write so the
    // EEPROM never sees a transient intermediate address.
    uint32_t mask = 0, vals = 0;
    for (int i = 0; i < RFSWITCH_ADDR_LINES; i++) {
        mask |= 1u << rfswitch_addr_pins[i];
        if ((rfswitch.commanded_state >> i) & 0x1) {
            vals |= 1u << rfswitch_addr_pins[i];
        }
    }
    gpio_put_masked(mask, vals);
    if (rfswitch.in_transition && time_reached(rfswitch.transition_end)) {
        rfswitch.reported_state = rfswitch.commanded_state;
        rfswitch.in_transition = false;
    }
}
