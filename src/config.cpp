#include "config.h"
#include "storage.h"
#include "pico.h"   // __not_in_flash_func (Getter im Core1-Hot-Path)

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cerrno>

namespace config {

namespace {

PinMap   g_pin_map{};
bool     g_autostart   = false;
bool     g_cli_enable    = true;
bool     g_gdb_enable    = true;
bool     g_serial_enable = true;
bool     g_isp_enable    = true;
bool     g_isp_dtr_rts   = true;
bool     g_isp_autosync  = true;
bool     g_isp_pins      = false;
uint32_t g_isp_baud      = 0;
bool     g_reset_in      = false;
bool     g_uart_bridge_en = false;
int      g_uart_bridge_tx = -1;
int      g_uart_bridge_rx = -1;
bool     g_uart0_cdc      = false;
int      g_uart0_tx_gpio  = -1;
int      g_uart0_rx_gpio  = -1;
bool     g_i2c_bridge_en   = false;
int      g_i2c_bridge_inst = 0;
int      g_i2c_bridge_sda  = -1;
int      g_i2c_bridge_scl  = -1;
uint32_t g_i2c_bridge_hz   = 100'000;
bool     g_spi_bridge_en   = false;
int      g_spi_bridge_inst = 0;
int      g_spi_bridge_lpc  = 0;
int      g_spi_bridge_sck  = -1;
int      g_spi_bridge_mosi = -1;
int      g_spi_bridge_miso = -1;
uint32_t g_spi_bridge_hz   = 1'000'000;
bool     g_adc_bridge_en   = false;
// LPC-ADC-Kanal (AD0..AD7) -> RP2350-ADC-GPIO (26..29), -1 = kein Eingang
// (Kanal liefert den Mittenwert). Default: AD0..AD3 -> GP26..29 (bisheriges
// festes Verhalten); Boards ordnen per adc.<ch>=<gpio> beliebig zu.
constexpr int8_t kAdcDefault[8] = { 26, 27, 28, 29, -1, -1, -1, -1 };
int8_t   g_adc_gpio[8]     = { 26, 27, 28, 29, -1, -1, -1, -1 };
// CRC der zuletzt aus dem INI-Import-Sektor uebernommenen INI (0 = keine).
uint32_t g_ini_crc         = 0;
bool     g_board_profile_active = false;  // Live-Werte stammen aus dem Board-Profil
bool     g_ncn_en          = false;   // virtueller NCN5130
int      g_ncn_ssp         = 0;       // 0=SSP0, 1=SSP1
int      g_ncn_rx_pin      = -1;      // Sekundaerbus RX-GPIO
int      g_ncn_tx_pin      = -1;      // Sekundaerbus TX-GPIO
bool     g_ncn_loopback    = false;   // Loopback/Monitor-Selbsttest
bool     g_wfi_pin_wakeup  = false;
bool     g_primask_shadow  = false;
uint32_t g_app_start       = 0x3000;
uint32_t g_desc_addr       = 0;       // 0 = automatisch app_start - 0x100
bool     g_autodesc        = true;
char     g_firmware_name[64] = {0};   // Langname der geladenen Firmware-Datei

// Timer-Capture-/Match-Pin-Bindung (4 Timer, je 1 Capture + 4 Match).
// -1 = nicht gebunden.
int8_t   g_ct_cap[4]    = { -1, -1, -1, -1 };
int8_t   g_ct_mat[4][4] = {
    { -1, -1, -1, -1 }, { -1, -1, -1, -1 },
    { -1, -1, -1, -1 }, { -1, -1, -1, -1 },
};
bool     g_tcap_pio = true;     // PIO: noetig fuer KNX-Bit-Timing (Software-Pfad zu grob)
bool     g_tmatch_pio = true;
uint32_t g_tmatch_delay_us = 20;
bool     g_sblib_bus = false;

constexpr int      MAX_GPIO    = 47;          // RP2350-Pinanzahl konservativ

// Sicherer strtoul, lehnt Überlauf, Leerstring, Vorzeichen ab.
bool parse_uint32(const char* s, uint32_t& out) {
    if (!s || !*s) return false;
    char* end = nullptr;
    errno = 0;
    unsigned long v = std::strtoul(s, &end, 10);
    if (errno != 0 || end == s || *end != '\0') return false;
    if (v > 0xFFFF'FFFFul) return false;
    out = static_cast<uint32_t>(v);
    return true;
}

// Wie parse_uint32, akzeptiert aber zusaetzlich Hex mit "0x"/"0X"-Praefix
// (Basis-Autodetektion). Fuer Adress-Konfiguration (app_start, desc_addr).
bool parse_uint32_auto(const char* s, uint32_t& out) {
    if (!s || !*s) return false;
    char* end = nullptr;
    errno = 0;
    unsigned long v = std::strtoul(s, &end, 0);
    if (errno != 0 || end == s || *end != '\0') return false;
    if (v > 0xFFFF'FFFFul) return false;
    out = static_cast<uint32_t>(v);
    return true;
}

// Default-Pinmap: Weist LPC1115-Pins sinnvolle RP2350-GPIOs zu.
// Layout orientiert sich an der physischen Anordnung am LQFP48-Gehäuse:
//   Port 0 (P0_0..P0_11) → GP2..GP13 (linke Seite des Pico 2)
//   Port 1 (P1_0..P1_7)  → GP14..GP21 (rechte Seite)
//   Port 1 UART: P1_8 → GP1 (UART0 RX), P1_9 → GP0 (UART0 TX)
//   P1_10 → GP22
//   Port 2/3: standardmäßig NICHT gemappt.
// GP25 = Onboard-LED (reserviert für Status).
// GP26..GP29 bleiben absichtlich UNGEMAPPT: Das sind die einzigen ADC-
// fähigen RP2350A-Pins (ADC0..3). Die ADC-Bridge (config::adc_bridge_en)
// belegt sie exklusiv; ein paralleles GPIO-Mapping würde mit dem ADC
// kollidieren. Wer P1_10/11 bzw. Port 2/3 als GPIO braucht und kein ADC
// nutzt, kann sie per CONFIG.INI (pin.<port>_<pin>=<gpio>) frei zuordnen.
void apply_default_pinmap_impl() {
    // KEIN Default-GPIO-Mapping mehr. Die Pinmap startet LEER (alle -1); jeder
    // LPC-Pin muss explizit per CONFIG.INI (pin.<port>_<pin>=<gpio>) oder CLI
    // (pinmap set) zugeordnet werden.
    //
    // Grund: Ein automatisches Default-Mapping (frueher P0_x->GP2.., P1_x->GP14..)
    // kollidierte mit den UART-Pads GP0/GP1 (uart0_tx/uart0_rx) und liess sich
    // nicht dauerhaft entfernen — die geraetegenerierte CONFIG.INI schrieb die
    // Default-Zuordnungen nach jedem 'cfg clear' wieder zurueck, und eine
    // GPIO-Belegung von GP0/GP1 uebersteuerte das UART-Routing (GP0 als GPIO-low
    // -> uart0-RX las Dauer-0x00 -> serial.begin() haing). Ohne Default entsteht
    // dieser Konflikt nie; der Anwender bestimmt die Belegung vollstaendig selbst.
    for (auto& v : g_pin_map.lpc_to_rp) v = -1;
}

void apply_defaults() {
    apply_default_pinmap_impl();
    g_autostart   = false;
    g_cli_enable    = true;
    g_gdb_enable    = true;
    g_serial_enable = true;
    g_isp_enable    = true;
    g_isp_dtr_rts   = true;
    g_isp_autosync  = true;
    g_isp_pins      = false;
    g_isp_baud      = 0;
    g_reset_in      = false;
    g_uart_bridge_en = false;
    g_uart_bridge_tx = -1;
    g_uart_bridge_rx = -1;
    g_uart0_cdc      = false;
    g_uart0_tx_gpio  = -1;
    g_uart0_rx_gpio  = -1;
    g_i2c_bridge_en   = false;
    g_i2c_bridge_inst = 0;
    g_i2c_bridge_sda  = -1;
    g_i2c_bridge_scl  = -1;
    g_i2c_bridge_hz   = 100'000;
    g_spi_bridge_en   = false;
    g_spi_bridge_inst = 0;
    g_spi_bridge_lpc  = 0;
    g_spi_bridge_sck  = -1;
    g_spi_bridge_mosi = -1;
    g_spi_bridge_miso = -1;
    g_spi_bridge_hz   = 1'000'000;
    g_adc_bridge_en   = false;
    for (int c = 0; c < 8; ++c) g_adc_gpio[c] = kAdcDefault[c];
    g_ini_crc         = 0;
    g_wfi_pin_wakeup  = false;
    g_primask_shadow  = false;
    g_app_start       = 0x3000;
    g_desc_addr       = 0;
    g_autodesc        = true;
    for (int t = 0; t < 4; ++t) {
        g_ct_cap[t] = -1;
        for (int m = 0; m < 4; ++m) g_ct_mat[t][m] = -1;
    }
    g_tcap_pio = true;
    g_tmatch_pio = true;
    g_tmatch_delay_us = 20;
    g_sblib_bus = false;
}

// Weist einem LPC-Pin einen RP2350-GPIO zu und erzwingt dabei Eindeutigkeit:
// ein physischer GPIO gehoert immer nur EINEM LPC-Pin. Ist der Ziel-GPIO schon
// einem anderen Pin (z. B. der Default-Belegung) zugeordnet, wird die alte
// Zuordnung geloest. verbose=true gibt das auf der CLI aus (Nutzer-Aktion),
// verbose=false bleibt still (Boot-Ladepfad).
void assign_pin_unique(uint8_t lpc_pin, int gpio, bool verbose) {
    if (gpio >= 0) {
        for (std::size_t i = 0; i < LPC_PIN_COUNT; ++i) {
            if (i != lpc_pin && g_pin_map.lpc_to_rp[i] == gpio) {
                if (verbose) {
                    std::printf("[CFG] GP%d: P%u_%u -> P%u_%u (Neuzuordnung, alte geloest)\n",
                                gpio,
                                static_cast<unsigned>(i / 12), static_cast<unsigned>(i % 12),
                                static_cast<unsigned>(lpc_pin / 12), static_cast<unsigned>(lpc_pin % 12));
                }
                g_pin_map.lpc_to_rp[i] = -1;
            }
        }
    }
    g_pin_map.lpc_to_rp[lpc_pin] = static_cast<int8_t>(gpio);
}

void load_pin_map_from_storage() {
    char buf[16];
    char key[24];
    for (std::size_t i = 0; i < LPC_PIN_COUNT; ++i) {
        // Schluesselformat konsistent mit CONFIG.INI + save(): pin.<port>_<pin>
        // (z. B. pin.1_8). Frueher wurde hier der reine Pin-INDEX genutzt
        // (pin.20), was NICHT zur INI-/build_config_ini-Nomenklatur passte und
        // 'cfg dump' unverstaendlich + inkonsistent zur INI machte.
        std::snprintf(key, sizeof key, "%s%u_%u", KEY_PIN_PREFIX,
                      static_cast<unsigned>(i / 12), static_cast<unsigned>(i % 12));
        if (!storage::config_get(key, buf, sizeof buf)) continue;
        uint32_t v;
        if (!parse_uint32(buf, v)) continue;
        if (v > static_cast<uint32_t>(MAX_GPIO)) continue;
        // Ueber die Eindeutigkeits-Zuweisung: eine persistierte Zuordnung
        // verdraengt einen kollidierenden Default (der von apply_defaults davor
        // gesetzt wurde), damit nach einem Reboot keine doppelte Belegung
        // wieder auftaucht. Still (kein CLI-Spam beim Boot).
        assign_pin_unique(static_cast<uint8_t>(i), static_cast<int>(v), /*verbose=*/false);
    }
}

// Eine vorzeichenlose Dezimalzahl am Anfang von s parsen. Liefert false, wenn
// dort keine Ziffer steht; setzt *endp hinter die Zahl (falls endp != nullptr).
bool cfg_parse_int(const char* s, int& out, const char** endp = nullptr) {
    char* end = nullptr;
    long v = std::strtol(s, &end, 10);
    if (end == s) return false;
    out = static_cast<int>(v);
    if (endp) *endp = end;
    return true;
}

// Boards mit CLI auf einer UART (EMU_STDIO_UART): deren Pads gehoeren der CLI.
// Konfigurationen, die sie belegen wuerden (Board-Profil, INI-Import, CONFIG.INI,
// 'cfg set'), werden hier entschaerft - sonst waere die CLI nach dem Boot taub.
void reserve_cli_uart_pins() {
#if defined(EMU_STDIO_UART)
    constexpr int tx = PICO_DEFAULT_UART_TX_PIN;
    constexpr int rx = PICO_DEFAULT_UART_RX_PIN;
    auto hit = [](int g) { return g == tx || g == rx; };
    bool changed = false;
    if (hit(g_uart0_tx_gpio) || hit(g_uart0_rx_gpio)) {
        g_uart0_tx_gpio = -1; g_uart0_rx_gpio = -1; changed = true;
    }
    // ISP ueber Pins braucht die (jetzt fehlenden) UART0-Pads.
    if (g_isp_pins && (g_uart0_tx_gpio < 0 || g_uart0_rx_gpio < 0)) {
        g_isp_pins = false; changed = true;
    }
    for (std::size_t i = 0; i < LPC_PIN_COUNT; ++i)
        if (hit(g_pin_map.lpc_to_rp[i])) { g_pin_map.lpc_to_rp[i] = -1; changed = true; }
    if (hit(g_uart_bridge_tx) || hit(g_uart_bridge_rx)) {
        g_uart_bridge_en = false; g_uart_bridge_tx = -1; g_uart_bridge_rx = -1; changed = true;
    }
    if (hit(g_i2c_bridge_sda) || hit(g_i2c_bridge_scl)) { g_i2c_bridge_en = false; changed = true; }
    if (hit(g_spi_bridge_sck) || hit(g_spi_bridge_mosi) || hit(g_spi_bridge_miso)) {
        g_spi_bridge_en = false; changed = true;
    }
    if (hit(g_ncn_rx_pin)) { g_ncn_rx_pin = -1; changed = true; }
    if (hit(g_ncn_tx_pin)) { g_ncn_tx_pin = -1; changed = true; }
    for (int t = 0; t < 4; ++t) {
        if (hit(g_ct_cap[t])) { g_ct_cap[t] = -1; changed = true; }
        for (int m = 0; m < 4; ++m)
            if (hit(g_ct_mat[t][m])) { g_ct_mat[t][m] = -1; changed = true; }
    }
    if (changed)
        std::printf("[CFG] GP%d/GP%d = CLI-UART: dort konfigurierte Funktionen "
                    "(uart0_tx/rx, isp_pins, Pins) abgeschaltet\n", tx, rx);
#endif
}

} // namespace

// Board-Profil: zur Build-Zeit eingebettete INI (boards/<PICO_BOARD>.ini, per
// CMake generiert in board_profile.cpp). Leer, wenn das Board keine hat.
extern "C" const char     emu_board_name[];
extern "C" const char     emu_board_ini[];
extern "C" const uint32_t emu_board_ini_len;

const char* board_name()              { return emu_board_name; }
bool        board_profile_available() { return emu_board_ini_len > 0; }

// Steht im eingebetteten Board-Profil eine Zeile "<key>=on" bzw. "=1"?
bool board_ini_flag_on(const char* key) {
    const std::size_t kl = std::strlen(key);
    const char* p = emu_board_ini;
    const char* end = emu_board_ini + emu_board_ini_len;
    while (p < end) {
        const char* nl = static_cast<const char*>(std::memchr(p, '\n', static_cast<std::size_t>(end - p)));
        const char* le = nl ? nl : end;
        if (static_cast<std::size_t>(le - p) > kl && std::strncmp(p, key, kl) == 0 && p[kl] == '=')
            return (le - p >= static_cast<long>(kl + 3) && std::strncmp(p + kl + 1, "on", 2) == 0) || p[kl + 1] == '1';
        p = le + 1;
    }
    return false;
}

bool apply_board_profile() {
    if (!board_profile_available()) return false;
    apply_defaults();
    apply_ini(emu_board_ini, emu_board_ini_len);
    return true;
}

bool load() {
    // Leerer/ungueltiger Config-Slot (frisches Board oder 'cfg clear'):
    // statt der generischen Defaults das Board-Profil verwenden (nicht
    // gespeichert; erst 'cfg save' bzw. CONFIG.INI-Uebernahme persistiert).
    const bool stored = storage::config_load() &&
                        storage::config_persist_info().key_count > 0;
    const bool ok = apply_from_store();
    if (!stored) g_board_profile_active = apply_board_profile();
    else         g_board_profile_active = false;
    return ok;
}

bool board_profile_active() { return g_board_profile_active; }

bool apply_from_store() {
    apply_defaults();
    char buf[32];
    if (storage::config_get(KEY_AUTOSTART, buf, sizeof buf)) {
        g_autostart = (buf[0] == '1');
    }
    // USB-CDC-Praesenz (Default on, wenn Key fehlt).
    if (storage::config_get(KEY_CLI_ENABLE, buf, sizeof buf))
        g_cli_enable = (buf[0] == '1');
    if (storage::config_get(KEY_GDB_ENABLE, buf, sizeof buf))
        g_gdb_enable = (buf[0] == '1');
    if (storage::config_get(KEY_SERIAL_ENABLE, buf, sizeof buf))
        g_serial_enable = (buf[0] == '1');
    if (storage::config_get(KEY_ISP_ENABLE, buf, sizeof buf))   g_isp_enable   = (buf[0] == '1');
    if (storage::config_get(KEY_ISP_DTR_RTS, buf, sizeof buf))  g_isp_dtr_rts  = (buf[0] == '1');
    if (storage::config_get(KEY_ISP_AUTOSYNC, buf, sizeof buf)) g_isp_autosync = (buf[0] == '1');
    if (storage::config_get(KEY_ISP_PINS, buf, sizeof buf))     g_isp_pins     = (buf[0] == '1');
    if (storage::config_get(KEY_RESET_IN, buf, sizeof buf))     g_reset_in     = (buf[0] == '1');
    if (storage::config_get(KEY_ISP_BAUD, buf, sizeof buf)) {
        uint32_t v;
        if (parse_uint32(buf, v)) g_isp_baud = v;
    }
    if (storage::config_get(KEY_UART_BRIDGE_EN, buf, sizeof buf)) {
        g_uart_bridge_en = (buf[0] == '1');
    }
    if (storage::config_get(KEY_UART_BRIDGE_TX, buf, sizeof buf)) {
        uint32_t v;
        if (parse_uint32(buf, v) && v <= static_cast<uint32_t>(MAX_GPIO))
            g_uart_bridge_tx = static_cast<int>(v);
    }
    if (storage::config_get(KEY_UART_BRIDGE_RX, buf, sizeof buf)) {
        uint32_t v;
        if (parse_uint32(buf, v) && v <= static_cast<uint32_t>(MAX_GPIO))
            g_uart_bridge_rx = static_cast<int>(v);
    }
    if (storage::config_get(KEY_UART0_CDC, buf, sizeof buf)) {
        g_uart0_cdc = (buf[0] == '1');
    }
    if (storage::config_get(KEY_UART0_TX_GPIO, buf, sizeof buf)) {
        // -1 (kein Routing) explizit zulassen.
        int v = static_cast<int>(std::atol(buf));
        g_uart0_tx_gpio = (v >= -1 && v <= MAX_GPIO) ? v : -1;
    }
    if (storage::config_get(KEY_UART0_RX_GPIO, buf, sizeof buf)) {
        int v = static_cast<int>(std::atol(buf));
        g_uart0_rx_gpio = (v >= -1 && v <= MAX_GPIO) ? v : -1;
    }
    if (storage::config_get(KEY_I2C_BRIDGE_EN, buf, sizeof buf)) {
        g_i2c_bridge_en = (buf[0] == '1');
    }
    if (storage::config_get(KEY_I2C_BRIDGE_INST, buf, sizeof buf)) {
        uint32_t v;
        if (parse_uint32(buf, v) && v <= 1) g_i2c_bridge_inst = static_cast<int>(v);
    }
    if (storage::config_get(KEY_I2C_BRIDGE_SDA, buf, sizeof buf)) {
        uint32_t v;
        if (parse_uint32(buf, v) && v <= static_cast<uint32_t>(MAX_GPIO))
            g_i2c_bridge_sda = static_cast<int>(v);
    }
    if (storage::config_get(KEY_I2C_BRIDGE_SCL, buf, sizeof buf)) {
        uint32_t v;
        if (parse_uint32(buf, v) && v <= static_cast<uint32_t>(MAX_GPIO))
            g_i2c_bridge_scl = static_cast<int>(v);
    }
    if (storage::config_get(KEY_I2C_BRIDGE_HZ, buf, sizeof buf)) {
        uint32_t v;
        if (parse_uint32(buf, v) && v > 0 && v <= 1'000'000) g_i2c_bridge_hz = v;
    }
    if (storage::config_get(KEY_SPI_BRIDGE_EN, buf, sizeof buf)) {
        g_spi_bridge_en = (buf[0] == '1');
    }
    if (storage::config_get(KEY_SPI_BRIDGE_INST, buf, sizeof buf)) {
        uint32_t v;
        if (parse_uint32(buf, v) && v <= 1) g_spi_bridge_inst = static_cast<int>(v);
    }
    if (storage::config_get(KEY_SPI_BRIDGE_LPC, buf, sizeof buf)) {
        uint32_t v;
        if (parse_uint32(buf, v) && v <= 1) g_spi_bridge_lpc = static_cast<int>(v);
    }
    if (storage::config_get(KEY_SPI_BRIDGE_SCK, buf, sizeof buf)) {
        uint32_t v;
        if (parse_uint32(buf, v) && v <= static_cast<uint32_t>(MAX_GPIO))
            g_spi_bridge_sck = static_cast<int>(v);
    }
    if (storage::config_get(KEY_SPI_BRIDGE_MOSI, buf, sizeof buf)) {
        uint32_t v;
        if (parse_uint32(buf, v) && v <= static_cast<uint32_t>(MAX_GPIO))
            g_spi_bridge_mosi = static_cast<int>(v);
    }
    if (storage::config_get(KEY_SPI_BRIDGE_MISO, buf, sizeof buf)) {
        uint32_t v;
        if (parse_uint32(buf, v) && v <= static_cast<uint32_t>(MAX_GPIO))
            g_spi_bridge_miso = static_cast<int>(v);
    }
    if (storage::config_get(KEY_SPI_BRIDGE_HZ, buf, sizeof buf)) {
        uint32_t v;
        if (parse_uint32(buf, v) && v > 0 && v <= 50'000'000) g_spi_bridge_hz = v;
    }
    if (storage::config_get(KEY_ADC_BRIDGE_EN, buf, sizeof buf)) {
        g_adc_bridge_en = (buf[0] == '1');
    }
    {
        char key[24];
        for (int c = 0; c < 8; ++c) {
            std::snprintf(key, sizeof key, "%s%d", KEY_ADC_PREFIX, c);
            if (storage::config_get(key, buf, sizeof buf))
                set_adc_gpio(c, static_cast<int>(std::atol(buf)));
        }
    }
    if (storage::config_get(KEY_INI_CRC, buf, sizeof buf)) {
        uint32_t v;
        if (parse_uint32_auto(buf, v)) g_ini_crc = v;
    }
    if (storage::config_get(KEY_NCN_EN, buf, sizeof buf)) g_ncn_en = (buf[0] == '1');
    if (storage::config_get(KEY_NCN_SSP, buf, sizeof buf)) {
        uint32_t v; if (parse_uint32(buf, v) && v <= 1u) g_ncn_ssp = static_cast<int>(v);
    }
    if (storage::config_get(KEY_NCN_RX_PIN, buf, sizeof buf)) {
        int v = static_cast<int>(std::atol(buf));
        g_ncn_rx_pin = (v >= -1 && v <= MAX_GPIO) ? v : -1;
    }
    if (storage::config_get(KEY_NCN_TX_PIN, buf, sizeof buf)) {
        int v = static_cast<int>(std::atol(buf));
        g_ncn_tx_pin = (v >= -1 && v <= MAX_GPIO) ? v : -1;
    }
    if (storage::config_get(KEY_NCN_LOOPBACK, buf, sizeof buf)) g_ncn_loopback = (buf[0] == '1');
    if (storage::config_get(KEY_WFI_PIN_WAKEUP, buf, sizeof buf)) {
        g_wfi_pin_wakeup = (buf[0] == '1');
    }
    if (storage::config_get(KEY_PRIMASK_SHADOW, buf, sizeof buf)) {
        g_primask_shadow = (buf[0] == '1');
    }
    if (storage::config_get(KEY_APP_START, buf, sizeof buf)) {
        uint32_t v;
        if (parse_uint32_auto(buf, v) && v < 0x10000u) g_app_start = v;
    }
    if (storage::config_get(KEY_DESC_ADDR, buf, sizeof buf)) {
        uint32_t v;
        if (parse_uint32_auto(buf, v) && v < 0x10000u) g_desc_addr = v;
    }
    if (storage::config_get(KEY_AUTODESC, buf, sizeof buf)) {
        g_autodesc = (buf[0] == '1');
    }
    if (!storage::config_get(KEY_FW_NAME, g_firmware_name, sizeof g_firmware_name)) {
        g_firmware_name[0] = '\0';   // kein persistierter Name -> unbekannt
    }
    {
        char key[24];
        for (int t = 0; t < 4; ++t) {
            std::snprintf(key, sizeof key, "%s%d", KEY_TCAP_PREFIX, t);
            if (storage::config_get(key, buf, sizeof buf)) {
                uint32_t v;
                if (parse_uint32(buf, v) && v <= static_cast<uint32_t>(MAX_GPIO))
                    g_ct_cap[t] = static_cast<int8_t>(v);
            }
            for (int m = 0; m < 4; ++m) {
                std::snprintf(key, sizeof key, "%s%d.%d", KEY_TMAT_PREFIX, t, m);
                if (storage::config_get(key, buf, sizeof buf)) {
                    uint32_t v;
                    if (parse_uint32(buf, v) && v <= static_cast<uint32_t>(MAX_GPIO))
                        g_ct_mat[t][m] = static_cast<int8_t>(v);
                }
            }
        }
    }
    if (storage::config_get(KEY_TCAP_PIO, buf, sizeof buf)) {
        g_tcap_pio = (buf[0] == '1');
    }
    if (storage::config_get(KEY_TMATCH_PIO, buf, sizeof buf)) {
        g_tmatch_pio = (buf[0] == '1');
    }
    if (storage::config_get(KEY_TMATCH_DELAY, buf, sizeof buf)) {
        uint32_t v;
        if (parse_uint32(buf, v)) set_tmatch_delay_us(v);
    }
    // Aeltere gespeicherte Konfigurationen kennen den Schluessel nicht: dann den
    // Wert des eingebetteten Board-Profils nehmen (Selfbus-Boards: an).
    if (storage::config_get(KEY_SBLIB_BUS, buf, sizeof buf)) g_sblib_bus = (buf[0] == '1');
    else                                                     g_sblib_bus = board_ini_flag_on("sblib_bus");
    load_pin_map_from_storage();
    reserve_cli_uart_pins();
    return true;
}

bool save() {
    if (!sync_to_store()) return false;
    return storage::config_commit();
}

bool sync_to_store() {
    // Kompletter Neuaufbau des KV-Snapshots: erst leeren, dann NUR die aktuell
    // gueltigen Werte schreiben. Ohne das blieben veraltete Schluessel (z. B.
    // eine per assign_pin_unique geloeste Pinmap-Zuordnung oder ein entfernter
    // tmat-Eintrag) als Karteileichen im Flash -> 'cfg dump' zeigte Duplikate/
    // Werte, die weder dem Live-Zustand noch der CONFIG.INI entsprachen.
    storage::config_clear();
    char buf[24];
    std::snprintf(buf, sizeof buf, "%u", static_cast<unsigned>(g_autostart ? 1 : 0));
    if (!storage::config_set(KEY_AUTOSTART, buf)) return false;
    std::snprintf(buf, sizeof buf, "%u", static_cast<unsigned>(g_cli_enable ? 1 : 0));
    if (!storage::config_set(KEY_CLI_ENABLE, buf)) return false;
    std::snprintf(buf, sizeof buf, "%u", static_cast<unsigned>(g_gdb_enable ? 1 : 0));
    if (!storage::config_set(KEY_GDB_ENABLE, buf)) return false;
    std::snprintf(buf, sizeof buf, "%u", static_cast<unsigned>(g_serial_enable ? 1 : 0));
    if (!storage::config_set(KEY_SERIAL_ENABLE, buf)) return false;
    {
        const struct { const char* k; bool v; } flags[] = {
            {KEY_ISP_ENABLE, g_isp_enable}, {KEY_ISP_DTR_RTS, g_isp_dtr_rts},
            {KEY_ISP_AUTOSYNC, g_isp_autosync}, {KEY_ISP_PINS, g_isp_pins},
            {KEY_RESET_IN, g_reset_in},
        };
        for (const auto& f : flags)
            if (!storage::config_set(f.k, f.v ? "1" : "0")) return false;
        std::snprintf(buf, sizeof buf, "%lu", static_cast<unsigned long>(g_isp_baud));
        if (!storage::config_set(KEY_ISP_BAUD, buf)) return false;
    }
    std::snprintf(buf, sizeof buf, "%u", static_cast<unsigned>(g_uart_bridge_en ? 1 : 0));
    if (!storage::config_set(KEY_UART_BRIDGE_EN, buf)) return false;
    if (g_uart_bridge_tx >= 0) {
        std::snprintf(buf, sizeof buf, "%d", g_uart_bridge_tx);
        if (!storage::config_set(KEY_UART_BRIDGE_TX, buf)) return false;
    }
    if (g_uart_bridge_rx >= 0) {
        std::snprintf(buf, sizeof buf, "%d", g_uart_bridge_rx);
        if (!storage::config_set(KEY_UART_BRIDGE_RX, buf)) return false;
    }
    std::snprintf(buf, sizeof buf, "%u", static_cast<unsigned>(g_uart0_cdc ? 1 : 0));
    if (!storage::config_set(KEY_UART0_CDC, buf)) return false;
    if (g_uart0_tx_gpio >= 0) {
        std::snprintf(buf, sizeof buf, "%d", g_uart0_tx_gpio);
        if (!storage::config_set(KEY_UART0_TX_GPIO, buf)) return false;
    }
    if (g_uart0_rx_gpio >= 0) {
        std::snprintf(buf, sizeof buf, "%d", g_uart0_rx_gpio);
        if (!storage::config_set(KEY_UART0_RX_GPIO, buf)) return false;
    }
    std::snprintf(buf, sizeof buf, "%u", static_cast<unsigned>(g_i2c_bridge_en ? 1 : 0));
    if (!storage::config_set(KEY_I2C_BRIDGE_EN, buf)) return false;
    std::snprintf(buf, sizeof buf, "%d", g_i2c_bridge_inst);
    if (!storage::config_set(KEY_I2C_BRIDGE_INST, buf)) return false;
    if (g_i2c_bridge_sda >= 0) {
        std::snprintf(buf, sizeof buf, "%d", g_i2c_bridge_sda);
        if (!storage::config_set(KEY_I2C_BRIDGE_SDA, buf)) return false;
    }
    if (g_i2c_bridge_scl >= 0) {
        std::snprintf(buf, sizeof buf, "%d", g_i2c_bridge_scl);
        if (!storage::config_set(KEY_I2C_BRIDGE_SCL, buf)) return false;
    }
    std::snprintf(buf, sizeof buf, "%lu", static_cast<unsigned long>(g_i2c_bridge_hz));
    if (!storage::config_set(KEY_I2C_BRIDGE_HZ, buf)) return false;
    std::snprintf(buf, sizeof buf, "%u", static_cast<unsigned>(g_spi_bridge_en ? 1 : 0));
    if (!storage::config_set(KEY_SPI_BRIDGE_EN, buf)) return false;
    std::snprintf(buf, sizeof buf, "%d", g_spi_bridge_inst);
    if (!storage::config_set(KEY_SPI_BRIDGE_INST, buf)) return false;
    std::snprintf(buf, sizeof buf, "%d", g_spi_bridge_lpc);
    if (!storage::config_set(KEY_SPI_BRIDGE_LPC, buf)) return false;
    if (g_spi_bridge_sck >= 0) {
        std::snprintf(buf, sizeof buf, "%d", g_spi_bridge_sck);
        if (!storage::config_set(KEY_SPI_BRIDGE_SCK, buf)) return false;
    }
    if (g_spi_bridge_mosi >= 0) {
        std::snprintf(buf, sizeof buf, "%d", g_spi_bridge_mosi);
        if (!storage::config_set(KEY_SPI_BRIDGE_MOSI, buf)) return false;
    }
    if (g_spi_bridge_miso >= 0) {
        std::snprintf(buf, sizeof buf, "%d", g_spi_bridge_miso);
        if (!storage::config_set(KEY_SPI_BRIDGE_MISO, buf)) return false;
    }
    std::snprintf(buf, sizeof buf, "%lu", static_cast<unsigned long>(g_spi_bridge_hz));
    if (!storage::config_set(KEY_SPI_BRIDGE_HZ, buf)) return false;
    std::snprintf(buf, sizeof buf, "%u", static_cast<unsigned>(g_adc_bridge_en ? 1 : 0));
    if (!storage::config_set(KEY_ADC_BRIDGE_EN, buf)) return false;
    {
        // Nur Abweichungen vom Default ablegen (spart KV-Eintraege).
        char key[24];
        for (int c = 0; c < 8; ++c) {
            if (g_adc_gpio[c] == kAdcDefault[c]) continue;
            std::snprintf(key, sizeof key, "%s%d", KEY_ADC_PREFIX, c);
            std::snprintf(buf, sizeof buf, "%d", g_adc_gpio[c]);
            if (!storage::config_set(key, buf)) return false;
        }
    }
    if (g_ini_crc != 0) {
        std::snprintf(buf, sizeof buf, "0x%08lx", static_cast<unsigned long>(g_ini_crc));
        if (!storage::config_set(KEY_INI_CRC, buf)) return false;
    }
    std::snprintf(buf, sizeof buf, "%u", static_cast<unsigned>(g_ncn_en ? 1 : 0));
    if (!storage::config_set(KEY_NCN_EN, buf)) return false;
    std::snprintf(buf, sizeof buf, "%d", g_ncn_ssp);
    if (!storage::config_set(KEY_NCN_SSP, buf)) return false;
    if (g_ncn_rx_pin >= 0) {
        std::snprintf(buf, sizeof buf, "%d", g_ncn_rx_pin);
        if (!storage::config_set(KEY_NCN_RX_PIN, buf)) return false;
    }
    if (g_ncn_tx_pin >= 0) {
        std::snprintf(buf, sizeof buf, "%d", g_ncn_tx_pin);
        if (!storage::config_set(KEY_NCN_TX_PIN, buf)) return false;
    }
    std::snprintf(buf, sizeof buf, "%u", static_cast<unsigned>(g_ncn_loopback ? 1 : 0));
    if (!storage::config_set(KEY_NCN_LOOPBACK, buf)) return false;
    std::snprintf(buf, sizeof buf, "%u", static_cast<unsigned>(g_wfi_pin_wakeup ? 1 : 0));
    if (!storage::config_set(KEY_WFI_PIN_WAKEUP, buf)) return false;
    std::snprintf(buf, sizeof buf, "%u", static_cast<unsigned>(g_primask_shadow ? 1 : 0));
    if (!storage::config_set(KEY_PRIMASK_SHADOW, buf)) return false;
    std::snprintf(buf, sizeof buf, "0x%lx", static_cast<unsigned long>(g_app_start));
    if (!storage::config_set(KEY_APP_START, buf)) return false;
    std::snprintf(buf, sizeof buf, "0x%lx", static_cast<unsigned long>(g_desc_addr));
    if (!storage::config_set(KEY_DESC_ADDR, buf)) return false;
    std::snprintf(buf, sizeof buf, "%u", static_cast<unsigned>(g_autodesc ? 1 : 0));
    if (!storage::config_set(KEY_AUTODESC, buf)) return false;
    if (g_firmware_name[0] != '\0') {
        if (!storage::config_set(KEY_FW_NAME, g_firmware_name)) return false;
    }
    {
        char key[24];
        for (int t = 0; t < 4; ++t) {
            if (g_ct_cap[t] >= 0) {
                std::snprintf(key, sizeof key, "%s%d", KEY_TCAP_PREFIX, t);
                std::snprintf(buf, sizeof buf, "%d", g_ct_cap[t]);
                if (!storage::config_set(key, buf)) return false;
            }
            for (int m = 0; m < 4; ++m) {
                if (g_ct_mat[t][m] < 0) continue;
                std::snprintf(key, sizeof key, "%s%d.%d", KEY_TMAT_PREFIX, t, m);
                std::snprintf(buf, sizeof buf, "%d", g_ct_mat[t][m]);
                if (!storage::config_set(key, buf)) return false;
            }
        }
    }
    std::snprintf(buf, sizeof buf, "%u", static_cast<unsigned>(g_tcap_pio ? 1 : 0));
    if (!storage::config_set(KEY_TCAP_PIO, buf)) return false;
    std::snprintf(buf, sizeof buf, "%u", static_cast<unsigned>(g_tmatch_pio ? 1 : 0));
    if (!storage::config_set(KEY_TMATCH_PIO, buf)) return false;
    std::snprintf(buf, sizeof buf, "%u", static_cast<unsigned>(g_tmatch_delay_us));
    if (!storage::config_set(KEY_TMATCH_DELAY, buf)) return false;
    if (!storage::config_set(KEY_SBLIB_BUS, g_sblib_bus ? "1" : "0")) return false;
    char key[24];
    for (std::size_t i = 0; i < LPC_PIN_COUNT; ++i) {
        if (g_pin_map.lpc_to_rp[i] < 0) continue;
        // Konsistent mit CONFIG.INI: pin.<port>_<pin> (z. B. pin.1_8=1).
        std::snprintf(key, sizeof key, "%s%u_%u", KEY_PIN_PREFIX,
                      static_cast<unsigned>(i / 12), static_cast<unsigned>(i % 12));
        std::snprintf(buf, sizeof buf, "%d", g_pin_map.lpc_to_rp[i]);
        if (!storage::config_set(key, buf)) return false;
    }
    return true;
}

// Setzt NUR die "listenartigen" Pin-Zuordnungen (Pinmap + Timer-Capture/Match)
// auf ihren Default zurueck. Wird von parse_config (usb_msc) VOR dem Einlesen
// einer CONFIG.INI aufgerufen, damit die INI fuer diese Familie AUTORITATIV ist:
// ein entfernter/auskommentierter Eintrag (z. B. tmat.2.1) verschwindet dann
// wirklich, statt aus dem alten Zustand "haengen zu bleiben". Skalare Keys
// (autostart/freq/Bridges) sind eindeutig und werden weiterhin gemerged.
void reset_pin_mappings() {
    apply_default_pinmap_impl();
    for (int c = 0; c < 8; ++c) g_adc_gpio[c] = kAdcDefault[c];
    for (int t = 0; t < 4; ++t) {
        g_ct_cap[t] = -1;
        for (int m = 0; m < 4; ++m) g_ct_mat[t][m] = -1;
    }
}

bool        autostart()                    { return g_autostart; }
void        set_autostart(bool v)          { g_autostart = v; }

const char* firmware_name()                { return g_firmware_name; }
void        set_firmware_name(const char* name) {
    if (!name) { g_firmware_name[0] = '\0'; return; }
    std::snprintf(g_firmware_name, sizeof g_firmware_name, "%s", name);
}
bool        cli_enabled()                  { return g_cli_enable; }
void        set_cli_enabled(bool v)        { g_cli_enable = v; }
bool        gdb_enabled()                  { return g_gdb_enable; }
void        set_gdb_enabled(bool v)        { g_gdb_enable = v; }
bool        serial_cdc_enabled()           { return g_serial_enable; }
void        set_serial_cdc_enabled(bool v) { g_serial_enable = v; }
bool        isp_cdc_enabled()              { return g_isp_enable; }
void        set_isp_cdc_enabled(bool v)    { g_isp_enable = v; }
bool        isp_dtr_rts()                  { return g_isp_dtr_rts; }
void        set_isp_dtr_rts(bool v)        { g_isp_dtr_rts = v; }
bool        isp_autosync()                 { return g_isp_autosync; }
void        set_isp_autosync(bool v)       { g_isp_autosync = v; }
bool        isp_pins()                     { return g_isp_pins; }
void        set_isp_pins(bool v)           { g_isp_pins = v; }
uint32_t    isp_baud()                     { return g_isp_baud; }
void        set_isp_baud(uint32_t v)       { g_isp_baud = v; }
bool        reset_in()                     { return g_reset_in; }
void        set_reset_in(bool v)           { g_reset_in = v; }

const PinMap& pin_map() { return g_pin_map; }

bool set_pin_map(uint8_t lpc_pin, int rp2350_gpio, bool verbose) {
    if (lpc_pin >= LPC_PIN_COUNT) return false;
    if (rp2350_gpio < -1 || rp2350_gpio > MAX_GPIO) return false;
#if defined(EMU_STDIO_UART)
    if (rp2350_gpio == PICO_DEFAULT_UART_TX_PIN || rp2350_gpio == PICO_DEFAULT_UART_RX_PIN) {
        if (verbose) std::printf("[CFG] GP%d gehoert der CLI-UART - nicht zuweisbar\n", rp2350_gpio);
        return false;
    }
#endif
    // Eindeutigkeit erzwingen (siehe assign_pin_unique): ein physischer GPIO
    // kann nur EINEM LPC-Pin gehoeren. Eine kollidierende alte Zuordnung (z. B.
    // die Default-Belegung P1_3->GP17) wird geloest, damit die neue tatsaechlich
    // greift und `pinmap show` keine doppelte, mehrdeutige Belegung mehr zeigt.
    assign_pin_unique(lpc_pin, rp2350_gpio, verbose);
    return true;
}

void apply_default_pinmap() {
    apply_default_pinmap_impl();
}

bool uart_bridge_enabled()           { return g_uart_bridge_en; }
void set_uart_bridge_enabled(bool v) { g_uart_bridge_en = v; }
int  uart_bridge_tx_pin()            { return g_uart_bridge_tx; }
void set_uart_bridge_tx_pin(int gpio){ g_uart_bridge_tx = (gpio >= -1 && gpio <= MAX_GPIO) ? gpio : -1; }
int  uart_bridge_rx_pin()            { return g_uart_bridge_rx; }
void set_uart_bridge_rx_pin(int gpio){ g_uart_bridge_rx = (gpio >= -1 && gpio <= MAX_GPIO) ? gpio : -1; }
bool __not_in_flash_func(uart0_cdc_enabled)()             { return g_uart0_cdc; }
void set_uart0_cdc_enabled(bool v)   { g_uart0_cdc = v; }
int  uart0_tx_gpio()                 { return g_uart0_tx_gpio; }
void set_uart0_tx_gpio(int gpio)     { g_uart0_tx_gpio = (gpio >= -1 && gpio <= MAX_GPIO) ? gpio : -1; }
int  uart0_rx_gpio()                 { return g_uart0_rx_gpio; }
void set_uart0_rx_gpio(int gpio)     { g_uart0_rx_gpio = (gpio >= -1 && gpio <= MAX_GPIO) ? gpio : -1; }

bool i2c_bridge_enabled()            { return g_i2c_bridge_en; }
void set_i2c_bridge_enabled(bool v)  { g_i2c_bridge_en = v; }
int  i2c_bridge_instance()           { return g_i2c_bridge_inst; }
void set_i2c_bridge_instance(int inst){ g_i2c_bridge_inst = (inst == 1) ? 1 : 0; }
int  i2c_bridge_sda_pin()            { return g_i2c_bridge_sda; }
void set_i2c_bridge_sda_pin(int gpio){ g_i2c_bridge_sda = (gpio >= -1 && gpio <= MAX_GPIO) ? gpio : -1; }
int  i2c_bridge_scl_pin()            { return g_i2c_bridge_scl; }
void set_i2c_bridge_scl_pin(int gpio){ g_i2c_bridge_scl = (gpio >= -1 && gpio <= MAX_GPIO) ? gpio : -1; }
uint32_t i2c_bridge_hz()             { return g_i2c_bridge_hz; }
void set_i2c_bridge_hz(uint32_t hz)  { if (hz > 0 && hz <= 1'000'000) g_i2c_bridge_hz = hz; }

bool spi_bridge_enabled()            { return g_spi_bridge_en; }
void set_spi_bridge_enabled(bool v)  { g_spi_bridge_en = v; }
int  spi_bridge_instance()           { return g_spi_bridge_inst; }
void set_spi_bridge_instance(int inst){ g_spi_bridge_inst = (inst == 1) ? 1 : 0; }
int  spi_bridge_lpc()                { return g_spi_bridge_lpc; }
void set_spi_bridge_lpc(int idx)     { g_spi_bridge_lpc = (idx == 1) ? 1 : 0; }
int  spi_bridge_sck_pin()            { return g_spi_bridge_sck; }
void set_spi_bridge_sck_pin(int gpio){ g_spi_bridge_sck = (gpio >= -1 && gpio <= MAX_GPIO) ? gpio : -1; }
int  spi_bridge_mosi_pin()           { return g_spi_bridge_mosi; }
void set_spi_bridge_mosi_pin(int gpio){ g_spi_bridge_mosi = (gpio >= -1 && gpio <= MAX_GPIO) ? gpio : -1; }
int  spi_bridge_miso_pin()           { return g_spi_bridge_miso; }
void set_spi_bridge_miso_pin(int gpio){ g_spi_bridge_miso = (gpio >= -1 && gpio <= MAX_GPIO) ? gpio : -1; }
uint32_t spi_bridge_hz()             { return g_spi_bridge_hz; }
void set_spi_bridge_hz(uint32_t hz)  { if (hz > 0 && hz <= 50'000'000) g_spi_bridge_hz = hz; }

bool adc_bridge_enabled()            { return g_adc_bridge_en; }
void set_adc_bridge_enabled(bool v)  { g_adc_bridge_en = v; }

bool ncn_enabled()                   { return g_ncn_en; }
void set_ncn_enabled(bool v)         { g_ncn_en = v; }
int  ncn_ssp()                       { return g_ncn_ssp; }
void set_ncn_ssp(int idx)            { if (idx == 0 || idx == 1) g_ncn_ssp = idx; }
int  ncn_rx_pin()                    { return g_ncn_rx_pin; }
void set_ncn_rx_pin(int gpio)        { g_ncn_rx_pin = gpio; }
int  ncn_tx_pin()                    { return g_ncn_tx_pin; }
void set_ncn_tx_pin(int gpio)        { g_ncn_tx_pin = gpio; }
bool ncn_loopback()                  { return g_ncn_loopback; }
void set_ncn_loopback(bool v)        { g_ncn_loopback = v; }

int  ct_capture_pin(int t) {
    return (t >= 0 && t < 4) ? g_ct_cap[t] : -1;
}
void set_ct_capture_pin(int t, int gpio) {
    if (t < 0 || t >= 4) return;
    g_ct_cap[t] = (gpio >= 0 && gpio <= MAX_GPIO) ? static_cast<int8_t>(gpio) : -1;
}
int  ct_match_pin(int t, int m) {
    return (t >= 0 && t < 4 && m >= 0 && m < 4) ? g_ct_mat[t][m] : -1;
}
void set_ct_match_pin(int t, int m, int gpio) {
    if (t < 0 || t >= 4 || m < 0 || m >= 4) return;
    g_ct_mat[t][m] = (gpio >= 0 && gpio <= MAX_GPIO) ? static_cast<int8_t>(gpio) : -1;
}

bool __not_in_flash_func(tcap_pio)()            { return g_tcap_pio; }
void set_tcap_pio(bool v)  { g_tcap_pio = v; }
bool __not_in_flash_func(tmatch_pio)()            { return g_tmatch_pio; }
void set_tmatch_pio(bool v)  { g_tmatch_pio = v; }
uint32_t __not_in_flash_func(tmatch_delay_us)() { return g_tmatch_delay_us; }
void set_tmatch_delay_us(uint32_t v) { g_tmatch_delay_us = (v > 25u) ? 25u : v; }
bool __not_in_flash_func(sblib_bus)()             { return g_sblib_bus; }
void set_sblib_bus(bool v)  { g_sblib_bus = v; }

bool __not_in_flash_func(wfi_pin_wakeup)()                { return g_wfi_pin_wakeup; }
void set_wfi_pin_wakeup(bool v)      { g_wfi_pin_wakeup = v; }

bool __not_in_flash_func(primask_shadow)()                { return g_primask_shadow; }
void set_primask_shadow(bool v)      { g_primask_shadow = v; }

int adc_gpio(int ch) {
    return (ch >= 0 && ch < 8) ? g_adc_gpio[ch] : -1;
}
void set_adc_gpio(int ch, int gpio) {
    if (ch < 0 || ch >= 8) return;
    g_adc_gpio[ch] = (gpio >= 26 && gpio <= 29) ? static_cast<int8_t>(gpio) : -1;
}

uint32_t ini_import_crc()            { return g_ini_crc; }
void set_ini_import_crc(uint32_t c)  { g_ini_crc = c; }

uint32_t app_start_addr()            { return g_app_start; }
void set_app_start_addr(uint32_t a)  { if (a < 0x10000u) g_app_start = a; }
uint32_t descriptor_addr() {
    if (g_desc_addr != 0) return g_desc_addr;
    // Automatik: eine Flash-Page (256 B) vor der Applikation.
    return (g_app_start >= 0x100u) ? (g_app_start - 0x100u) : 0u;
}
void set_descriptor_addr(uint32_t a) { if (a < 0x10000u) g_desc_addr = a; }
bool autodesc()                      { return g_autodesc; }
void set_autodesc(bool v)            { g_autodesc = v; }

uint32_t apply_ini(const char* buf, uint32_t len, bool* erase_request, bool authoritative) {
    uint32_t parsed = 0;
    // CONFIG.INI ist fuer die Pin-Zuordnungen (Pinmap + Timer-Capture/Match)
    // AUTORITATIV: vor dem Einlesen auf Default zuruecksetzen, damit ein aus der
    // Datei ENTFERNTER (oder mit '#' auskommentierter) Eintrag wirklich
    // verschwindet. Sonst bliebe eine alte Zuordnung (z. B. tmat.2.1) aus dem
    // vorherigen Zustand haengen. Die vom Geraet generierte CONFIG.INI enthaelt
    // stets alle aktiven Zuordnungen -> beim Editieren gehen keine verloren.
    // Skalare Keys (autostart/freq/Bridges) bleiben Merge (eindeutig, kein
    // Loesch-Problem).
    // Merge-Modus (INI-Import-Sektor): nur ergaenzen/ueberschreiben; Entfernen
    // per Wert -1 (z. B. pin.0_1=-1, tcap.1=-1, adc.7=-1).
    if (authoritative) reset_pin_mappings();

    char line[96];
    uint32_t i = 0;
    while (i < len) {
        uint32_t j = 0;
        while (i < len && j < sizeof(line) - 1 && buf[i] != '\n') {
            if (buf[i] != '\r') line[j++] = buf[i];
            ++i;
        }
        line[j] = 0;
        if (i < len) ++i;
        if (line[0] == '#' || line[0] == ';' || line[0] == 0) continue;
        char* eq = std::strchr(line, '=');
        if (!eq) continue;
        *eq++ = 0;
        // Whitespace trimmen
        while (*line == ' ' || *line == '\t') {
            char* p = line; do { p[0] = p[1]; } while (*p++);
        }
        char* end = line + std::strlen(line);
        while (end > line && (end[-1] == ' ' || end[-1] == '\t')) *--end = 0;

        ++parsed;
        if (std::strncmp(line, "pin.", 4) == 0) {
            // pin.<port>_<pin>=<rp-gpio>
            int port = 0, pin = 0, rp = 0;
            const char* p = nullptr;
            if (cfg_parse_int(line + 4, port, &p) && *p == '_' &&
                cfg_parse_int(p + 1, pin) && cfg_parse_int(eq, rp)) {
                // Still (verbose=false): CONFIG.INI ist autoritativ + wird als
                // Batch neu eingelesen -> etwaige GPIO-Kollisionen sind kein
                // Nutzer-Fehler, sondern werden deterministisch aufgeloest.
                set_pin_map(static_cast<uint8_t>(port * 12 + pin), rp,
                                    /*verbose=*/false);
            }
        } else if (std::strncmp(line, "adc.", 4) == 0) {
            // adc.<lpc-kanal>=<rp-gpio 26..29 | -1>
            int ch = 0, rp = 0;
            if (cfg_parse_int(line + 4, ch) && cfg_parse_int(eq, rp)) {
                set_adc_gpio(ch, rp);
            }
        } else if (std::strncmp(line, "tcap.", 5) == 0) {
            // tcap.<t>=<rp-gpio>
            int t = 0, rp = 0;
            if (cfg_parse_int(line + 5, t) && cfg_parse_int(eq, rp)) {
                set_ct_capture_pin(t, rp);
            }
        } else if (std::strncmp(line, "tmat.", 5) == 0) {
            // tmat.<t>.<m>=<rp-gpio>
            int t = 0, m = 0, rp = 0;
            const char* p = nullptr;
            if (cfg_parse_int(line + 5, t, &p) && *p == '.' &&
                cfg_parse_int(p + 1, m) && cfg_parse_int(eq, rp)) {
                set_ct_match_pin(t, m, rp);
            }
        } else if (std::strcmp(line, "autostart") == 0) {
            set_autostart(std::strcmp(eq, "on") == 0 ||
                                  std::strcmp(eq, "1")  == 0);
        } else if (std::strcmp(line, "cli_enable") == 0) {
            set_cli_enabled(std::strcmp(eq, "on") == 0 ||
                                    std::strcmp(eq, "1")  == 0);
        } else if (std::strcmp(line, "gdb_enable") == 0) {
            set_gdb_enabled(std::strcmp(eq, "on") == 0 ||
                                    std::strcmp(eq, "1")  == 0);
        } else if (std::strcmp(line, "serial_enable") == 0) {
            set_serial_cdc_enabled(std::strcmp(eq, "on") == 0 ||
                                           std::strcmp(eq, "1")  == 0);
        } else if (std::strcmp(line, "uart_bridge_en") == 0) {
            set_uart_bridge_enabled(std::strcmp(eq, "on") == 0 ||
                                            std::strcmp(eq, "1")  == 0);
        } else if (std::strcmp(line, "uart_bridge_tx") == 0) {
            set_uart_bridge_tx_pin(static_cast<int>(std::atol(eq)));
        } else if (std::strcmp(line, "uart_bridge_rx") == 0) {
            set_uart_bridge_rx_pin(static_cast<int>(std::atol(eq)));
        } else if (std::strcmp(line, "isp_enable") == 0) {
            set_isp_cdc_enabled(std::strcmp(eq, "on") == 0 || std::strcmp(eq, "1") == 0);
        } else if (std::strcmp(line, "isp_dtr_rts") == 0) {
            set_isp_dtr_rts(std::strcmp(eq, "on") == 0 || std::strcmp(eq, "1") == 0);
        } else if (std::strcmp(line, "isp_autosync") == 0) {
            set_isp_autosync(std::strcmp(eq, "on") == 0 || std::strcmp(eq, "1") == 0);
        } else if (std::strcmp(line, "isp_pins") == 0) {
            set_isp_pins(std::strcmp(eq, "on") == 0 || std::strcmp(eq, "1") == 0);
        } else if (std::strcmp(line, "reset_in") == 0) {
            set_reset_in(std::strcmp(eq, "on") == 0 || std::strcmp(eq, "1") == 0);
        } else if (std::strcmp(line, "isp_baud") == 0) {
            set_isp_baud(static_cast<uint32_t>(std::strtoul(eq, nullptr, 0)));
        } else if (std::strcmp(line, "uart0_cdc") == 0) {
            set_uart0_cdc_enabled(std::strcmp(eq, "on") == 0 ||
                                          std::strcmp(eq, "1")  == 0);
        } else if (std::strcmp(line, "uart0_tx") == 0) {
            set_uart0_tx_gpio(static_cast<int>(std::atol(eq)));
        } else if (std::strcmp(line, "uart0_rx") == 0) {
            set_uart0_rx_gpio(static_cast<int>(std::atol(eq)));
        } else if (std::strcmp(line, "i2c_bridge_en") == 0) {
            set_i2c_bridge_enabled(std::strcmp(eq, "on") == 0 ||
                                           std::strcmp(eq, "1")  == 0);
        } else if (std::strcmp(line, "i2c_bridge_inst") == 0) {
            set_i2c_bridge_instance(static_cast<int>(std::atol(eq)));
        } else if (std::strcmp(line, "i2c_bridge_sda") == 0) {
            set_i2c_bridge_sda_pin(static_cast<int>(std::atol(eq)));
        } else if (std::strcmp(line, "i2c_bridge_scl") == 0) {
            set_i2c_bridge_scl_pin(static_cast<int>(std::atol(eq)));
        } else if (std::strcmp(line, "i2c_bridge_hz") == 0) {
            set_i2c_bridge_hz(static_cast<uint32_t>(std::atol(eq)));
        } else if (std::strcmp(line, "spi_bridge_en") == 0) {
            set_spi_bridge_enabled(std::strcmp(eq, "on") == 0 ||
                                           std::strcmp(eq, "1")  == 0);
        } else if (std::strcmp(line, "spi_bridge_inst") == 0) {
            set_spi_bridge_instance(static_cast<int>(std::atol(eq)));
        } else if (std::strcmp(line, "spi_bridge_lpc") == 0) {
            set_spi_bridge_lpc(static_cast<int>(std::atol(eq)));
        } else if (std::strcmp(line, "spi_bridge_sck") == 0) {
            set_spi_bridge_sck_pin(static_cast<int>(std::atol(eq)));
        } else if (std::strcmp(line, "spi_bridge_mosi") == 0) {
            set_spi_bridge_mosi_pin(static_cast<int>(std::atol(eq)));
        } else if (std::strcmp(line, "spi_bridge_miso") == 0) {
            set_spi_bridge_miso_pin(static_cast<int>(std::atol(eq)));
        } else if (std::strcmp(line, "spi_bridge_hz") == 0) {
            set_spi_bridge_hz(static_cast<uint32_t>(std::atol(eq)));
        } else if (std::strcmp(line, "adc_bridge_en") == 0) {
            set_adc_bridge_enabled(std::strcmp(eq, "on") == 0 ||
                                           std::strcmp(eq, "1")  == 0);
        } else if (std::strcmp(line, "ncn_en") == 0) {
            set_ncn_enabled(std::strcmp(eq, "on") == 0 ||
                                    std::strcmp(eq, "1")  == 0);
        } else if (std::strcmp(line, "ncn_ssp") == 0) {
            set_ncn_ssp(static_cast<int>(std::atol(eq)));
        } else if (std::strcmp(line, "ncn_rx_pin") == 0) {
            set_ncn_rx_pin(static_cast<int>(std::atol(eq)));
        } else if (std::strcmp(line, "ncn_tx_pin") == 0) {
            set_ncn_tx_pin(static_cast<int>(std::atol(eq)));
        } else if (std::strcmp(line, "ncn_loopback") == 0) {
            set_ncn_loopback(std::strcmp(eq, "on") == 0 ||
                                     std::strcmp(eq, "1")  == 0);
        } else if (std::strcmp(line, "tcap_pio") == 0) {
            set_tcap_pio(std::strcmp(eq, "on") == 0 ||
                                 std::strcmp(eq, "1")  == 0);
        } else if (std::strcmp(line, "tmatch_pio") == 0) {
            set_tmatch_pio(std::strcmp(eq, "on") == 0 ||
                                   std::strcmp(eq, "1")  == 0);
        } else if (std::strcmp(line, "tmatch_delay") == 0) {
            set_tmatch_delay_us(static_cast<uint32_t>(std::strtoul(eq, nullptr, 0)));
        } else if (std::strcmp(line, "sblib_bus") == 0) {
            set_sblib_bus(std::strcmp(eq, "on") == 0 ||
                                  std::strcmp(eq, "1")  == 0);
        } else if (std::strcmp(line, "wfi_pin_wakeup") == 0) {
            set_wfi_pin_wakeup(std::strcmp(eq, "on") == 0 ||
                                       std::strcmp(eq, "1")  == 0);
        } else if (std::strcmp(line, "primask_shadow") == 0) {
            set_primask_shadow(std::strcmp(eq, "on") == 0 ||
                                       std::strcmp(eq, "1")  == 0);
        } else if (std::strcmp(line, "app_start") == 0) {
            set_app_start_addr(
                static_cast<uint32_t>(std::strtoul(eq, nullptr, 0)));
        } else if (std::strcmp(line, "desc_addr") == 0) {
            set_descriptor_addr(
                static_cast<uint32_t>(std::strtoul(eq, nullptr, 0)));
        } else if (std::strcmp(line, "autodesc") == 0) {
            set_autodesc(std::strcmp(eq, "on") == 0 ||
                                 std::strcmp(eq, "1")  == 0);
        } else if (std::strcmp(line, "flash_erase") == 0 ||
                   std::strcmp(line, "erase") == 0) {
            // Loescht den gesamten Firmware-Slot, bevor eine evtl. ebenfalls
            // abgelegte BOOT.HEX angewendet wird. Ohne diesen Schluessel wird
            // BOOT.HEX additiv (mergend) in den Slot geschrieben.
            if (erase_request)
                *erase_request = (std::strcmp(eq, "on") == 0 ||
                                  std::strcmp(eq, "1")  == 0);
        }
    }
    reserve_cli_uart_pins();
    return parsed;
}

} // namespace config
