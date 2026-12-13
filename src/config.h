#pragma once
//
// Konfiguration des Emulators. Persistent in `storage` abgelegt.
// Schlüssel sind als Konstanten exportiert, damit die CLI sie validieren kann.
//

#include <cstdint>
#include <cstddef>

namespace config {

// Schlüssel
inline constexpr const char* KEY_AUTOSTART       = "autostart";        // "0"/"1"
// USB-Schnittstellen: einzelne CDC-Ports am USB komplett ein/ausblenden. Bei
// "off" verschwindet das zugehoerige CDC-Interface aus dem USB-Deskriptor (der
// Host sieht dann einen COM-Port weniger). MSC (Laufwerk) bleibt IMMER da, damit
// CONFIG.INI zur Wiederherstellung erreichbar ist. Default alle on.
inline constexpr const char* KEY_CLI_ENABLE      = "cli_enable";       // "0"/"1" CDC-CLI
inline constexpr const char* KEY_GDB_ENABLE      = "gdb_enable";       // "0"/"1" CDC-GDB
inline constexpr const char* KEY_SERIAL_ENABLE   = "serial_enable";    // "0"/"1" CDC-Serial(#2)
inline constexpr const char* KEY_ISP_ENABLE      = "isp_enable";       // "0"/"1" CDC-ISP
inline constexpr const char* KEY_ISP_DTR_RTS     = "isp_dtr_rts";      // "0"/"1" DTR=RESET, RTS=ISP
inline constexpr const char* KEY_ISP_AUTOSYNC    = "isp_autosync";     // "0"/"1" '?' startet ISP
inline constexpr const char* KEY_ISP_PINS        = "isp_pins";         // "0"/"1" ISP-Pin P0_1 + UART0-Pads
inline constexpr const char* KEY_ISP_BAUD        = "isp_baud";         // 0 = Autobaud
inline constexpr const char* KEY_RESET_IN        = "reset_in";         // "0"/"1" P0_0 = RESET-Eingang
inline constexpr const char* KEY_PIN_PREFIX      = "pin.";             // pin.<lpc>=<rp2350>
inline constexpr const char* KEY_UART_BRIDGE_EN  = "uart_bridge_en";   // "0"/"1"
inline constexpr const char* KEY_UART_BRIDGE_TX  = "uart_bridge_tx";   // GPIO-Nummer
inline constexpr const char* KEY_UART_BRIDGE_RX  = "uart_bridge_rx";   // GPIO-Nummer
// LPC-UART0 virtuell direkt an USB CDC#2 koppeln (statt HW-uart0-Pins). "0"/"1".
// Wenn aktiv, gehen Gast-UART0-TX-Bytes ohne Draht/Pin an CDC#2 und CDC#2-
// Eingaben an den Gast-UART0-RX. Schliesst die PIO-UART-Bridge auf CDC#2 aus.
inline constexpr const char* KEY_UART0_CDC       = "uart0_cdc";        // "0"/"1"
// LPC-UART0 auf echte RP2350-UART-Pads routen (Hardwareentwurf). GPIO-Nummer,
// -1 = kein Routing. TX/RX muessen zum SELBEN RP-Peripheral (uart0 ODER uart1)
// gehoeren: uart0 TX GP0/12/16 RX GP1/13/17; uart1 TX GP4/8/20/24 RX GP5/9/21/25.
inline constexpr const char* KEY_UART0_TX_GPIO   = "uart0_tx";         // RP-GPIO oder -1
inline constexpr const char* KEY_UART0_RX_GPIO   = "uart0_rx";         // RP-GPIO oder -1
inline constexpr const char* KEY_I2C_BRIDGE_EN   = "i2c_bridge_en";    // "0"/"1"
inline constexpr const char* KEY_I2C_BRIDGE_INST = "i2c_bridge_inst";  // 0=i2c0, 1=i2c1
inline constexpr const char* KEY_I2C_BRIDGE_SDA  = "i2c_bridge_sda";   // GPIO-Nummer
inline constexpr const char* KEY_I2C_BRIDGE_SCL  = "i2c_bridge_scl";   // GPIO-Nummer
inline constexpr const char* KEY_I2C_BRIDGE_HZ   = "i2c_bridge_hz";    // Bus-Takt in Hz
inline constexpr const char* KEY_SPI_BRIDGE_EN   = "spi_bridge_en";    // "0"/"1"
inline constexpr const char* KEY_SPI_BRIDGE_INST = "spi_bridge_inst";  // 0=spi0, 1=spi1
inline constexpr const char* KEY_SPI_BRIDGE_LPC  = "spi_bridge_lpc";   // 0=SSP0, 1=SSP1
inline constexpr const char* KEY_SPI_BRIDGE_SCK  = "spi_bridge_sck";   // GPIO-Nummer
inline constexpr const char* KEY_SPI_BRIDGE_MOSI = "spi_bridge_mosi";  // GPIO-Nummer
inline constexpr const char* KEY_SPI_BRIDGE_MISO = "spi_bridge_miso";  // GPIO-Nummer
inline constexpr const char* KEY_SPI_BRIDGE_HZ   = "spi_bridge_hz";    // Bus-Takt in Hz
inline constexpr const char* KEY_ADC_BRIDGE_EN   = "adc_bridge_en";    // "0"/"1"
inline constexpr const char* KEY_ADC_PREFIX      = "adc.";             // adc.<lpc-ch>=<gpio 26..29|-1>
// CRC der zuletzt aus dem INI-Import-Sektor uebernommenen INI (siehe storage.h).
inline constexpr const char* KEY_INI_CRC         = "ini_crc";
// Virtueller NCN5130 (KNX-Sekundaerinterface am LPC-SSP). Siehe
// docs/NCN5130_EMULATION_SPEC.md. ncn_ssp = welcher LPC-SSP (0/1) der NCN ist.
inline constexpr const char* KEY_NCN_EN          = "ncn_en";           // "0"/"1"
inline constexpr const char* KEY_NCN_SSP         = "ncn_ssp";          // 0=SSP0, 1=SSP1
inline constexpr const char* KEY_NCN_RX_PIN      = "ncn_rx_pin";       // Sekundaerbus RX-GPIO (-1=aus)
inline constexpr const char* KEY_NCN_TX_PIN      = "ncn_tx_pin";       // Sekundaerbus TX-GPIO (-1=aus)
inline constexpr const char* KEY_NCN_LOOPBACK    = "ncn_loopback";     // "0"/"1" Selbsttest
// Timer-Capture-/Match-Pin-Bridges (für KNX-Bus-Empfang/-Senden via CT16/CT32).
//   tcap.<t>=<gpio>        Capture-Eingang CAP0 von Timer t (0..3)
//   tmat.<t>.<m>=<gpio>    Match-Ausgang MATm von Timer t (m=0..3)
// t: 0=CT16B0, 1=CT16B1, 2=CT32B0, 3=CT32B1.
inline constexpr const char* KEY_TCAP_PREFIX     = "tcap.";
inline constexpr const char* KEY_TMAT_PREFIX     = "tmat.";
inline constexpr const char* KEY_TCAP_PIO        = "tcap_pio";        // "0"/"1" (opt-in)
inline constexpr const char* KEY_TMATCH_PIO      = "tmatch_pio";      // "0"/"1" (opt-in, Match/PWM)
inline constexpr const char* KEY_TMATCH_DELAY    = "tmatch_delay";    // us, Latenzausgleich der Match-Pulse
inline constexpr const char* KEY_SBLIB_BUS       = "sblib_bus";       // "0"/"1": sblib-Bus-Heuristiken (Selfbus)
inline constexpr const char* KEY_WFI_PIN_WAKEUP  = "wfi_pin_wakeup";   // "0"/"1" (opt-in)
inline constexpr const char* KEY_PRIMASK_SHADOW  = "primask_shadow";   // "0"/"1" (opt-in)
// Bootloader->Applikation: Erkennungs-/Descriptor-Adressen (hex oder dezimal).
inline constexpr const char* KEY_APP_START       = "app_start";        // Flash-Adresse der Applikation (Default 0x3000)
inline constexpr const char* KEY_DESC_ADDR       = "desc_addr";        // Adresse des Boot-Descriptors (Default app_start-0x100)
inline constexpr const char* KEY_AUTODESC        = "autodesc";         // "0"/"1": Descriptor automatisch erzeugen (Default 1)
// Name der zuletzt geladenen Firmware-Datei (Langname der via USB-MSC geflashten
// HEX). Rein informativ (fuer 'info'/'stats'), persistiert damit nach einem
// Reboot/Autostart sichtbar ist, WELCHES Programm im Flash-Slot liegt.
inline constexpr const char* KEY_FW_NAME         = "fw_name";

// Pin-Mapping LPC1115 -> RP2350 GPIO. -1 = nicht zugeordnet.
constexpr std::size_t LPC_PIN_COUNT = 64;
struct PinMap {
    int8_t lpc_to_rp[LPC_PIN_COUNT];
};

bool load();                         // ruft storage::config_load + bedient Defaults
                                     // (leerer Slot -> Board-Profil, falls vorhanden)
// Board-Profil (boards/<PICO_BOARD>.ini, zur Build-Zeit eingebettet).
const char* board_name();            // PICO_BOARD des Builds
bool        board_profile_available();
bool        board_profile_active();  // letzte load(): Werte aus dem Board-Profil
bool        apply_board_profile();   // Defaults + Board-INI live setzen (ohne save)
bool save();
// KV-Tabelle (RAM) <-> Live-Werte ohne Flash-Zugriff: sync_to_store() schreibt
// die Live-Werte in die Tabelle, apply_from_store() uebernimmt die Tabelle in die
// Live-Werte. 'cfg set' nutzt beides, damit ein roher Schluessel nicht beim
// naechsten save() (Neuaufbau aus den Live-Werten) verloren geht.
bool sync_to_store();
bool apply_from_store();

bool        autostart();
void        set_autostart(bool v);

// Name der geladenen Firmware-Datei (persistent, fuer 'info'/'stats'). Leerer
// String = unbekannt (z. B. nie via MSC geladen). set_firmware_name persistiert
// NICHT selbst — der Aufrufer ruft danach save().
const char* firmware_name();
void        set_firmware_name(const char* name);

// USB-CDC-Praesenz (wirkt beim Boot: baut den USB-Deskriptor entsprechend).
bool        cli_enabled();
void        set_cli_enabled(bool v);
bool        gdb_enabled();
void        set_gdb_enabled(bool v);
bool        serial_cdc_enabled();
void        set_serial_cdc_enabled(bool v);
bool        isp_cdc_enabled();
void        set_isp_cdc_enabled(bool v);

// ISP-Bootloader / Reset-Eingang (siehe isp.h).
bool        isp_dtr_rts();
void        set_isp_dtr_rts(bool v);
bool        isp_autosync();
void        set_isp_autosync(bool v);
bool        isp_pins();
void        set_isp_pins(bool v);
uint32_t    isp_baud();
void        set_isp_baud(uint32_t v);
bool        reset_in();
void        set_reset_in(bool v);


const PinMap& pin_map();
// verbose=true (CLI 'pinmap set'): meldet eine geloeste Kollision auf der Konsole.
// verbose=false (autoritatives CONFIG.INI-Batch-Parsen): still, da intra-Batch-
// GPIO-Kollisionen deterministisch (last-wins) aufgeloest werden und keine
// Nutzer-Aktion sind (sonst Spam beim Neueinlesen einer generierten INI).
bool         set_pin_map(uint8_t lpc_pin, int rp2350_gpio, bool verbose = true);
void         apply_default_pinmap();

// Setzt Pinmap + Timer-Capture/Match auf Default zurueck (fuer autoritatives
// CONFIG.INI-Parsen: entfernte Eintraege verschwinden statt haengenzubleiben).
void         reset_pin_mappings();

// UART-Bridge-Konfiguration
bool        uart_bridge_enabled();
void        set_uart_bridge_enabled(bool v);
int         uart_bridge_tx_pin();
void        set_uart_bridge_tx_pin(int gpio);
int         uart_bridge_rx_pin();
void        set_uart_bridge_rx_pin(int gpio);

// LPC-UART0 <-> USB CDC#2 virtuelle Kopplung (statt HW-uart0-Pins).
bool        uart0_cdc_enabled();
void        set_uart0_cdc_enabled(bool v);

// LPC-UART0 auf echte RP2350-UART-Pads (uart0/uart1). -1 = kein HW-Routing.
int         uart0_tx_gpio();
void        set_uart0_tx_gpio(int gpio);
int         uart0_rx_gpio();
void        set_uart0_rx_gpio(int gpio);

// I²C-Bridge-Konfiguration (LPC-I²C-Master → RP2350-Hardware-I²C)
bool        i2c_bridge_enabled();
void        set_i2c_bridge_enabled(bool v);
int         i2c_bridge_instance();         // 0=i2c0, 1=i2c1
void        set_i2c_bridge_instance(int inst);
int         i2c_bridge_sda_pin();
void        set_i2c_bridge_sda_pin(int gpio);
int         i2c_bridge_scl_pin();
void        set_i2c_bridge_scl_pin(int gpio);
uint32_t    i2c_bridge_hz();
void        set_i2c_bridge_hz(uint32_t hz);

// SPI-Bridge-Konfiguration (LPC-SSP-Master → RP2350-Hardware-SPI)
bool        spi_bridge_enabled();
void        set_spi_bridge_enabled(bool v);
int         spi_bridge_instance();         // 0=spi0, 1=spi1
void        set_spi_bridge_instance(int inst);
int         spi_bridge_lpc();              // 0=SSP0, 1=SSP1 (welcher LPC-SSP)
void        set_spi_bridge_lpc(int idx);
int         spi_bridge_sck_pin();
void        set_spi_bridge_sck_pin(int gpio);
int         spi_bridge_mosi_pin();
void        set_spi_bridge_mosi_pin(int gpio);
int         spi_bridge_miso_pin();
void        set_spi_bridge_miso_pin(int gpio);
uint32_t    spi_bridge_hz();
void        set_spi_bridge_hz(uint32_t hz);

// ADC-Bridge-Konfiguration (LPC-ADC-Kanäle → RP2350-Hardware-ADC).
// adc_gpio(ch): RP2350-ADC-GPIO (26..29) fuer LPC-Kanal AD<ch>, -1 = keiner
// (Kanal liefert den Mittenwert). Default AD0..3 -> GP26..29, AD4..7 -> -1;
// per CONFIG.INI adc.<ch>=<gpio> umzuordnen (z. B. adc.7=29).
bool        adc_bridge_enabled();
void        set_adc_bridge_enabled(bool v);
int         adc_gpio(int ch);
void        set_adc_gpio(int ch, int gpio);

// CRC der zuletzt aus dem INI-Import-Sektor uebernommenen INI (0 = keine).
uint32_t    ini_import_crc();
void        set_ini_import_crc(uint32_t crc);

// Wertet INI-Text im CONFIG.INI-Format aus und setzt die Live-Werte (nicht
// persistiert; danach ggf. save()). authoritative=true (CONFIG.INI, Board-
// Profil): Pinmap/Timer/ADC-Zuordnung vorher auf Default -> fehlende Zeilen
// verschwinden. false (INI-Import): nur ergaenzen/ueberschreiben, Entfernen per
// Wert -1. erase_request (optional) meldet flash_erase=on.
// Rueckgabe: Anzahl ausgewerteter Zeilen.
uint32_t    apply_ini(const char* buf, uint32_t len, bool* erase_request = nullptr,
                      bool authoritative = true);

// Virtueller NCN5130 (KNX-Sekundaerinterface). ncn_ssp = LPC-SSP-Instanz (0/1),
// die als NCN5130 (SPI-Master, LPC=Slave) modelliert wird; die andere SSP bleibt
// normaler Master fuer weitere SPI-Geraete. rx/tx_pin = Sekundaerbus-PHY-Pins.
bool        ncn_enabled();
void        set_ncn_enabled(bool v);
int         ncn_ssp();
void        set_ncn_ssp(int idx);
int         ncn_rx_pin();
void        set_ncn_rx_pin(int gpio);
int         ncn_tx_pin();
void        set_ncn_tx_pin(int gpio);
bool        ncn_loopback();
void        set_ncn_loopback(bool v);

// Timer-Capture-/Match-Pin-Bridge (CT16B0/1, CT32B0/1 → echte RP2350-GPIOs).
// Wird primär für den Selfbus-KNX-Buszugriff benötigt: Capture-Eingang =
// Bus-Empfang (Flanken-Timestamps), Match-Ausgänge = Bus-Senden.
//   t = Timer-Index 0..3 (0=CT16B0, 1=CT16B1, 2=CT32B0, 3=CT32B1)
//   m = Match-Kanal 0..3
// Rückgabe < 0 = kein Pin gebunden.
int         ct_capture_pin(int t);
void        set_ct_capture_pin(int t, int gpio);
int         ct_match_pin(int t, int m);
void        set_ct_match_pin(int t, int m, int gpio);

// Opt-in: Timer-Capture per PIO statt Software-Polling. Eine PIO-State-
// Machine erfasst Flanken-Timestamps am Capture-Pin flankengenau und ohne
// Core-Last; die CPU rechnet die Zaehlerdifferenzen in TC-Ticks um. Default
// aus (Software-Capture als Fallback).
bool        tcap_pio();
void        set_tcap_pio(bool v);
// Opt-in: Match-/PWM-Ausgangspuls per PIO statt Software-Bit-Bang. Bei
// aktivem PWM-Match erzeugt eine PIO-State-Machine die Ausgangspulse
// (steigende Flanke an MRm, Pulsbreite bis Timer-Reset) hardware-getaktet,
// frei vom Poll-Jitter. Default aus (Software-PWM als generischer Fallback).
// Nutzbar fuer praezise PWM-/Trigger-/Bit-Timing-Ausgaben (z. B. KNX-Senden).
bool        tmatch_pio();
void        set_tmatch_pio(bool v);
// Latenzausgleich (us, 0..25, Default 20): Match-PIO-Pulse erscheinen um diese
// feste Zeit verzoegert am Pin. Der Gast-Handler, der MRm fuer die laufende
// Periode setzt, kommt im Emulator spaeter als am LPC (Trap-Kosten); die
// Verzoegerung gibt ihm diese Reserve. Das eigene Echo loest dabei keinen
// eigenen Capture-Interrupt aus. Deutlich unter der KNX-Pulsbreite (35 us):
// ab ~30 us faellt das Echo zu nah ans Periodenende (sblib sendete fehlerhaft).
uint32_t    tmatch_delay_us();
void        set_tmatch_delay_us(uint32_t v);
// sblib-spezifische Sende-Heuristiken am Bus-Timer (Startbit-Arbitrierung,
// Kollision in der High-Phase, nachgeholter Perioden-Match). Aus fuer generische
// LPC-Programme; das Selfbus-Board-Profil schaltet sie ein.
bool        sblib_bus();
void        set_sblib_bus(bool v);
// WFI-Pin-Wakeup (opt-in, Default aus): patcht WFI der Gast-Firmware auf
// einen SVC-Trap, sodass eine reine WFI-Warteschleife durch echte
// RP2350-Pin-Flanken (und zeitbasierte Modelle) geweckt werden kann.
bool        wfi_pin_wakeup();
void        set_wfi_pin_wakeup(bool v);

// PRIMASK-Schatten (opt-in, Default aus): patcht CPSID i / CPSIE i der
// Gast-Firmware auf SVC-Traps und fuehrt einen Schatten-PRIMASK nach. Da der
// Gast unprivilegiert laeuft, ignoriert die Hardware diese Instruktionen sonst
// (Kritische Sektionen via __disable_irq() blieben wirkungslos). Solange der
// Schatten gesetzt ist, haelt die IRQ-Injektion neue IRQs pending zurueck.
bool        primask_shadow();
void        set_primask_shadow(bool v);

// Bootloader->Applikation-Uebergang: Flash-Adresse, an der die Applikation
// (eigene Vektortabelle) erwartet wird, sowie die Adresse, an der der Selfbus-
// Boot-Descriptor liegt/erzeugt wird. Beide frei konfigurierbar, damit
// verschiedene Bootloader-Groessen/-Layouts unterstuetzt werden.
uint32_t    app_start_addr();
void        set_app_start_addr(uint32_t addr);
uint32_t    descriptor_addr();          // 0 = automatisch app_start - 0x100
void        set_descriptor_addr(uint32_t addr);
// Auto-Descriptor (Default an): erzeugt beim Laden einen gueltigen Boot-
// Descriptor, falls eine Applikation an app_start liegt und noch keiner da ist.
bool        autodesc();
void        set_autodesc(bool v);

} // namespace config
