#include "fast_time.h"
#include "peripherals.h"
#include "config.h"
#include "vnvic.h"
#include "irq_inject.h"
#include "lpc_irqs.h"
#include "emulator.h"
#include "pio_glue.h"
#include "debug_bridge.h"
#include "ncn5130.h"

#include <cstring>
#include <cstdio>
#include <atomic>

#include "hardware/gpio.h"
#include "hardware/clocks.h"
#include "hardware/uart.h"
#include "hardware/i2c.h"
#include "hardware/spi.h"
#include "hardware/adc.h"
#include "hardware/timer.h"
#include "hardware/structs/m33_eppb.h"
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "hardware/powman.h"
#include "hardware/structs/powman.h"
#include "hardware/structs/clocks.h"
#include "hardware/structs/scb.h"
#include "hardware/structs/systick.h"
#include "hardware/regs/powman.h"
#include "pico/stdlib.h"

// ---------------------------------------------------------------------------
// ECHTE RP2350-Hardware-UART-Zeiger — MUESSEN vor dem folgenden
// '#undef UART0_BASE' festgehalten werden.
//
// Der Emulator widmet UART0_BASE weiter unten fuer die LPC-Sicht um
// (#undef + 'constexpr uint32_t UART0_BASE = 0x40008000'). Das SDK-Makro
//     #define uart0 ((uart_inst_t *)UART0_BASE)
// wird aber erst BEI VERWENDUNG expandiert und setzte dann die LPC-Adresse ein
// -> jedes uart_init(uart0)/uart_get_hw(uart0)/... im Emulator zielte auf
// 0x40008000 statt auf die echte RP2350-uart0 (0x40070000). uart1 blieb dabei
// zufaellig korrekt, weil UART1_BASE NICHT umdefiniert wird. Genau das war die
// Ursache, dass die HW-UART0 nie ansprach (cr/lcr_h lasen 0, Writes verpufften),
// waehrend uart1 (GP4/5) einwandfrei lief. Hier die korrekten SDK-Adressen
// EINMAL sichern (Makros noch gueltig) und ueberall statt uart0/uart1 nutzen.
// Namen bewusst NICHT uart0_hw/uart1_hw: das sind bereits SDK-Makros
// (#define uart0_hw ((uart_hw_t *)UART0_BASE)) -> Namenskollision.
namespace rp2350_hw {
inline uart_inst_t* inst0() { return reinterpret_cast<uart_inst_t*>(UART0_BASE); }
inline uart_inst_t* inst1() { return reinterpret_cast<uart_inst_t*>(UART1_BASE); }
}

// Pico-SDK 2.x definiert in addressmap.h Makros wie WDT_BASE, ADC_BASE,
// I2C_BASE, … für RP2350. Wir modellieren hier LPC1115-Adressen und
// brauchen die RP2350-Adressen nicht — Makros wegnehmen.
#undef  WDT_BASE
#undef  ADC_BASE
#undef  I2C_BASE
#undef  PMU_BASE
#undef  SSP0_BASE
#undef  SSP1_BASE
#undef  UART0_BASE
#undef  UART_BASE
#undef  IOCON_BASE
#undef  GPIO_BASE
#undef  SYSCON_BASE

// Forward-Declaration für die WDT-Bridge nach emulator::request_guest_reset().
extern "C" void peripherals_wdt_reset_guest();

// LPC1115 Peripheral-Adressen (Auswahl).
// SYSCON Block bei 0x40048000.
namespace peripherals { int lpc_out_gpio(uint8_t lpc); }   // gecachte RP-GPIO eines LPC-Pins

namespace {

// SYSCON
constexpr uint32_t SYSCON_BASE        = 0x4004'8000;
constexpr uint32_t SYSMEMREMAP        = SYSCON_BASE + 0x000;
constexpr uint32_t SYSPLLCTRL         = SYSCON_BASE + 0x008;
constexpr uint32_t SYSPLLSTAT         = SYSCON_BASE + 0x00C;
constexpr uint32_t SYSOSCCTRL         = SYSCON_BASE + 0x020;
constexpr uint32_t WDTOSCCTRL         = SYSCON_BASE + 0x024;
constexpr uint32_t IRCCTRL            = SYSCON_BASE + 0x028;
constexpr uint32_t SYSPLLCLKSEL       = SYSCON_BASE + 0x040;
constexpr uint32_t SYSPLLCLKUEN       = SYSCON_BASE + 0x044;
// BODCTRL (UM10398 Kap. 3.5.34): BODRSTLEV[1:0], BODINTVAL[3:2], BODRSTENA[4].
constexpr uint32_t BODCTRL            = SYSCON_BASE + 0x048;
constexpr uint32_t BODCTRL_BODRSTENA  = 1u << 4;
constexpr uint32_t MAINCLKSEL         = SYSCON_BASE + 0x070;
constexpr uint32_t MAINCLKUEN         = SYSCON_BASE + 0x074;
constexpr uint32_t SYSAHBCLKDIV       = SYSCON_BASE + 0x078;
constexpr uint32_t SYSAHBCLKCTRL      = SYSCON_BASE + 0x080;
constexpr uint32_t UARTCLKDIV         = SYSCON_BASE + 0x098;
constexpr uint32_t PDRUNCFG           = SYSCON_BASE + 0x238;

// IOCON Block bei 0x40044000 — Pinmux. Modellieren wir als RAM (kein Effekt).
constexpr uint32_t IOCON_BASE         = 0x4004'4000;
constexpr uint32_t IOCON_END          = 0x4004'4100;

// Start-Logik (UM10398 Kap. 3.5.35ff): Flanken an PIO0_0..PIO0_11 und PIO1_0
// loesen die Interrupts 0..12 aus (Wakeup, auch im Aktivbetrieb nutzbar).
constexpr uint32_t STARTAPRP0         = SYSCON_BASE + 0x200;  // Flanke: 0=fallend, 1=steigend
constexpr uint32_t STARTERP0          = SYSCON_BASE + 0x204;  // Freigabe je Eingang
constexpr uint32_t STARTRSRP0CLR      = SYSCON_BASE + 0x208;  // W: Status loeschen
constexpr uint32_t STARTSRP0          = SYSCON_BASE + 0x20C;  // R: Status
constexpr uint32_t START_MASK         = 0x1FFFu;              // 13 Eingaenge

// GPIO0..GPIO3 @ 0x50000000 + N*0x10000.
// Pro Port:  0x0000-0x3FFC = maskierter DATA-Zugriff (Adress-Bits[11:2] = pin-mask)
//            0x8000 = DIR, 0x8004..0x801C = IRQ-Register (vereinfacht).
constexpr uint32_t GPIO_BASE          = 0x5000'0000;
constexpr uint32_t GPIO_PORT_STRIDE   = 0x0001'0000;
constexpr uint32_t GPIO_PORTS_END     = 0x5004'0000;
constexpr uint32_t GPIO_DATA_END      = 0x4000;   // 0x0000..0x3FFC = masked DATA
constexpr uint32_t GPIO_DIR_OFFSET    = 0x8000;

// SysTick im PPB
constexpr uint32_t SYSTICK_CTRL = 0xE000'E010;
constexpr uint32_t SYSTICK_LOAD = 0xE000'E014;
constexpr uint32_t SYSTICK_VAL  = 0xE000'E018;

// LPC1115 UART0 @ 0x40008000 (16550-kompatibel)
constexpr uint32_t UART0_BASE   = 0x4000'8000;
constexpr uint32_t UART0_END    = 0x4000'8100;
constexpr uint32_t UART0_RBR    = UART0_BASE + 0x000;   // R: rx data
constexpr uint32_t UART0_THR    = UART0_BASE + 0x000;   // W: tx data
constexpr uint32_t UART0_DLL    = UART0_BASE + 0x000;   // mit LCR.DLAB
constexpr uint32_t UART0_DLM    = UART0_BASE + 0x004;   // mit LCR.DLAB
constexpr uint32_t UART0_IER    = UART0_BASE + 0x004;
constexpr uint32_t UART0_IIR    = UART0_BASE + 0x008;
constexpr uint32_t UART0_FCR    = UART0_BASE + 0x008;
constexpr uint32_t UART0_LCR    = UART0_BASE + 0x00C;
constexpr uint32_t UART0_MCR    = UART0_BASE + 0x010;
constexpr uint32_t UART0_LSR    = UART0_BASE + 0x014;
constexpr uint32_t UART0_SCR    = UART0_BASE + 0x01C;
constexpr uint32_t UART0_FDR    = UART0_BASE + 0x028;   // DIVADDVAL[3:0], MULVAL[7:4]

// CT16B0/CT16B1 @ 0x4000C000 / 0x40010000
// CT32B0/CT32B1 @ 0x40014000 / 0x40018000
constexpr uint32_t CT16B0_BASE  = 0x4000'C000;
constexpr uint32_t CT16B1_BASE  = 0x4001'0000;
constexpr uint32_t CT32B0_BASE  = 0x4001'4000;
constexpr uint32_t CT32B1_BASE  = 0x4001'8000;
constexpr uint32_t CT_BLOCK_SIZE = 0x4000;

// LPC1115 Watchdog (WWDT) @ 0x40004000.
constexpr uint32_t WDT_BASE     = 0x4000'4000;
constexpr uint32_t WDT_MOD      = WDT_BASE + 0x000;
constexpr uint32_t WDT_TC       = WDT_BASE + 0x004;
constexpr uint32_t WDT_FEED     = WDT_BASE + 0x008;
constexpr uint32_t WDT_TV       = WDT_BASE + 0x00C;
constexpr uint32_t WDT_END      = WDT_BASE + 0x100;

// LPC1115 ADC @ 0x4001C000.
constexpr uint32_t ADC_BASE     = 0x4001'C000;
constexpr uint32_t ADC_CR       = ADC_BASE + 0x000;
constexpr uint32_t ADC_GDR      = ADC_BASE + 0x004;
constexpr uint32_t ADC_INTEN    = ADC_BASE + 0x00C;
constexpr uint32_t ADC_DR0      = ADC_BASE + 0x010;
constexpr uint32_t ADC_STAT     = ADC_BASE + 0x030;
constexpr uint32_t ADC_END      = ADC_BASE + 0x100;

// LPC1115 SSP0/SSP1 @ 0x40040000 / 0x40058000.
constexpr uint32_t SSP0_BASE    = 0x4004'0000;
constexpr uint32_t SSP1_BASE    = 0x4005'8000;
constexpr uint32_t SSP_BLOCK    = 0x4000;
constexpr uint32_t SSP_CR0      = 0x000;
constexpr uint32_t SSP_CR1      = 0x004;
constexpr uint32_t SSP_DR       = 0x008;
constexpr uint32_t SSP_SR       = 0x00C;
constexpr uint32_t SSP_CPSR     = 0x010;
constexpr uint32_t SSP_IMSC     = 0x014;
constexpr uint32_t SSP_RIS      = 0x018;
constexpr uint32_t SSP_MIS      = 0x01C;
constexpr uint32_t SSP_ICR      = 0x020;

// LPC1115 I²C0 @ 0x40000000.
constexpr uint32_t I2C_BASE     = 0x4000'0000;
constexpr uint32_t I2C_CONSET   = I2C_BASE + 0x000;
constexpr uint32_t I2C_STAT     = I2C_BASE + 0x004;
constexpr uint32_t I2C_DAT      = I2C_BASE + 0x008;
constexpr uint32_t I2C_ADR0     = I2C_BASE + 0x00C;
constexpr uint32_t I2C_SCLH     = I2C_BASE + 0x010;
constexpr uint32_t I2C_SCLL     = I2C_BASE + 0x014;
constexpr uint32_t I2C_CONCLR   = I2C_BASE + 0x018;
constexpr uint32_t I2C_END      = I2C_BASE + 0x100;

// PMU @ 0x40038000 (General Purpose Reg 0..3 + PCON).
constexpr uint32_t PMU_BASE     = 0x4003'8000;
constexpr uint32_t PMU_END      = PMU_BASE + 0x100;

inline uint32_t cyccnt() { return *reinterpret_cast<volatile uint32_t*>(0xE000'1004u); }  // DWT->CYCCNT

struct GpioPort {
    uint32_t dir;
    uint32_t data;
    // LPC111x-GPIO-Interrupt (UM10398 Kap. 12.3): IS (1=Pegel), IBE (beide
    // Flanken), IEV (1=steigend/high), IE (Maske), RIS (Rohstatus).
    uint32_t is, ibe, iev, ie, ris;
    uint32_t prev_live;      // letzter abgetasteter Pegel (Flankenerkennung)
    uint32_t mis_signaled;   // MIS-Bits, fuer die bereits ein IRQ gepended wurde
};

GpioPort        g_gpio[4]{};
bool            g_gpio_irq_primed = false;
bool            g_pin_irq_dirty = true;
uint32_t        g_trap_epoch = 1;          // je MMIO-Trap +1 (Timer nur einmal pro Trap fortschreiben)   // GPIO-IRQ-/Start-Logik-Register geaendert -> neu auswerten

// GPIO-Interrupt-Register relativ zur Port-Basis.
constexpr uint32_t GPIO_IS_OFFSET  = 0x8004;
constexpr uint32_t GPIO_IBE_OFFSET = 0x8008;
constexpr uint32_t GPIO_IEV_OFFSET = 0x800C;
constexpr uint32_t GPIO_IE_OFFSET  = 0x8010;
constexpr uint32_t GPIO_RIS_OFFSET = 0x8014;
constexpr uint32_t GPIO_MIS_OFFSET = 0x8018;
constexpr uint32_t GPIO_IC_OFFSET  = 0x801C;

// LPC-Pin-Index in der Pinmap = port*12 + pin (LPC1115 hat max. 12 Pins/Port).
constexpr uint8_t lpc_pin_idx(uint8_t port, uint8_t pin) {
    return static_cast<uint8_t>(port * 12u + pin);
}

void apply_gpio_to_hw(uint8_t lpc_pin, bool out, bool level);
void uart0_ensure_hw();
void uart0_clock_changed();

// Aktuell auf GPIO_FUNC_UART geroutete RP2350-Pads fuer den LPC-UART0 (-1 =
// keins). Werden von uart0_apply_pins gesetzt und von bridge_owns_gpio geprueft.
int g_uart0_tx_gpio = -1;
int g_uart0_rx_gpio = -1;

// RP2350 UART-faehige Pads (Bank0), verifiziert gegen das Datenblatt (RP2350
// DS, GPIO-Funktionstabelle Bank 0). Jeder Pin hat eine PRIMAERE UART-Funktion
// auf F2 (das waehlt GPIO_FUNC_UART) und viele zusaetzlich eine ALTERNATIVE auf
// F11 (GPIO_FUNC_UART_AUX). Tabelle deckt beide ab -> maximale Pin-Freiheit fuer
// Hardwareentwuerfe. GP28/GP29 (am Silizium uart0 F2) BEWUSST weggelassen: beim
// Pico 2 (RP2350A) nicht sinnvoll nutzbar (GP29 nicht herausgefuehrt, GP28 ADC);
// fuer eigene RP2350B-Hardware ggf. ergaenzen.
//   inst: 0=uart0, 1=uart1.   func: 0=F2 (GPIO_FUNC_UART), 1=F11 (…_AUX).
struct UartPad { uint8_t gpio; bool tx; uint8_t inst; bool aux; };
constexpr UartPad UART_PADS[] = {
    // uart0 primaer (F2)
    {0,true,0,false},  {12,true,0,false}, {16,true,0,false},
    {1,false,0,false}, {13,false,0,false},{17,false,0,false},
    // uart1 primaer (F2)
    {4,true,1,false},  {8,true,1,false},  {20,true,1,false}, {24,true,1,false},
    {5,false,1,false}, {9,false,1,false}, {21,false,1,false},{25,false,1,false},
    // uart0 alternativ (F11)
    {2,true,0,true},   {14,true,0,true},  {18,true,0,true},
    {3,false,0,true},  {15,false,0,true}, {19,false,0,true},
    // uart1 alternativ (F11)
    {6,true,1,true},   {10,true,1,true},  {22,true,1,true},  {26,true,1,true},
    {7,false,1,true},  {11,false,1,true}, {23,false,1,true}, {27,false,1,true},
};

const UartPad* lookup_uart_pad(int gpio, bool want_tx) {
    for (const auto& p : UART_PADS)
        if (p.gpio == gpio && p.tx == want_tx) return &p;
    return nullptr;
}

// Loest ein TX/RX-Pad-Paar zu (Peripheral, GPIO-Funktion) auf. Beide Pins
// muessen zum SELBEN uart-Peripheral gehoeren. Liefert false bei ungueltiger/
// gemischter Kombination.
bool resolve_uart_pins(int tx, int rx, uart_inst_t*& inst,
                       gpio_function_t& tx_func, gpio_function_t& rx_func) {
    const UartPad* pt = lookup_uart_pad(tx, /*tx=*/true);
    const UartPad* pr = lookup_uart_pad(rx, /*tx=*/false);
    if (!pt || !pr || pt->inst != pr->inst) return false;
    inst    = pt->inst == 0 ? rp2350_hw::inst0() : rp2350_hw::inst1();
    tx_func = pt->aux ? GPIO_FUNC_UART_AUX : GPIO_FUNC_UART;
    rx_func = pr->aux ? GPIO_FUNC_UART_AUX : GPIO_FUNC_UART;
    return true;
}

// Prüft, ob ein RP2350-GPIO exklusiv von einer Hardware-Bridge belegt ist
// (ADC, SPI, Timer-Capture/Match). Solche Pins darf das GPIO-Modell nicht
// als digitalen Aus-/Eingang übersteuern, sonst kollidiert es mit der Bridge.
bool bridge_owns_gpio(int g) {
    if (g < 0) return false;
    // ADC: nur die GP26..29, die tatsaechlich einem LPC-ADC-Kanal zugeordnet
    // sind (adc.<ch>=<gpio>). Frueher alle vier - auf dem IO-8x (nur AD7 ->
    // GP29) waren so die Digitalkanaele IO1..IO3 an GP26..28 tot.
    if (config::adc_bridge_enabled() && g >= 26 && g <= 29)
        for (int ch = 0; ch < 8; ++ch)
            if (config::adc_gpio(ch) == g) return true;
    // SPI: SCK/MOSI/MISO.
    if (config::spi_bridge_enabled()) {
        if (g == config::spi_bridge_sck_pin() ||
            g == config::spi_bridge_mosi_pin() ||
            g == config::spi_bridge_miso_pin()) return true;
    }
    // Timer-Capture-/Match-Pins.
    for (int t = 0; t < 4; ++t) {
        if (g == config::ct_capture_pin(t)) return true;
        for (int m = 0; m < 4; ++m)
            if (g == config::ct_match_pin(t, m)) return true;
    }
    // LPC-UART0-Pins: sobald der Gast uart0 initialisiert hat, gehoeren die auf
    // GPIO_FUNC_UART gerouteten Pads dem Hardware-uart0 (uart0_apply_pins) -> das
    // GPIO-Modell darf sie nicht als digitale I/O uebersteuern.
    if (g == g_uart0_tx_gpio || g == g_uart0_rx_gpio) return true;
    // Auch die KONFIGURIERTEN uart0-Pads (uart0_tx/uart0_rx) schuetzen, BEVOR
    // uart0_apply_pins lief. Sonst wuerde das GPIO-Modell die Pads beim Gast-
    // Start (Default-GPIO-Zustand) kurz als digitale I/O treiben -> GP0 low ->
    // uart0-RX (ggf. gebrueckt) liest Dauer-0x00.
    if (g == config::uart0_tx_gpio() || g == config::uart0_rx_gpio()) return true;
    // Ebenso die PIO-UART-Bridge-Pads (uart_bridge_tx/rx), wenn aktiv.
    if (config::uart_bridge_enabled()) {
        if (g == config::uart_bridge_tx_pin() ||
            g == config::uart_bridge_rx_pin()) return true;
    }
    return false;
}


// Nur geaenderte Pins anfassen. Reiner Pegelwechsel eines Ausgangs (der
// Normalfall: LED, Schaltausgang) -> direkter SIO-Schreibzugriff ueber die
// gecachte GPIO-Nummer. Richtungswechsel -> volle Konfiguration. Frueher wurden
// bei JEDEM Byte-Zugriff alle 12 Pins komplett neu konfiguriert (Pinmap-Kopie,
// Bridge-Pruefung, gpio_init) - mit Abstand der teuerste Trap.
void gpio_apply_port(uint8_t port, uint32_t old_data, uint32_t new_data,
                     uint32_t old_dir, uint32_t new_dir) {
    const uint32_t changed = ((old_data ^ new_data) | (old_dir ^ new_dir)) & 0xFFFu;
    if (!changed) return;
    for (uint8_t pin = 0; pin < 12; ++pin) {
        if (!((changed >> pin) & 1u)) continue;
        const bool out = (new_dir >> pin) & 1u;
        const bool lvl = (new_data >> pin) & 1u;
        const uint8_t lpc = lpc_pin_idx(port, pin);
        if (((old_dir ^ new_dir) >> pin) & 1u) { apply_gpio_to_hw(lpc, out, lvl); continue; }
        if (!out) continue;                              // Eingang: Pegel im Schatten egal
        const int g = peripherals::lpc_out_gpio(lpc);
        if (g >= 0) gpio_put(static_cast<uint>(g), lvl);
    }
}
uint32_t        g_systick_load = 0, g_systick_val = 0, g_systick_ctrl = 0;

// =========================================================================
// SysTick (0xE000E010-0xE000E01F). Der unprivilegierte Gast kann SysTick auf
// dem Cortex-M33 nicht selbst bedienen (SCS ist privilegiert-only) -> die MPU
// (mmu.cpp) laesst den Block 0xE000E000-0xE000E01F trappen. Zwei Ebenen:
//
//  1) Register-Schatten (g_systick): liefert dem Gast beim (getrappten) Lesen
//     konsistente CSR/RVR/CVR-Werte, zeitbasiert weitergezaehlt (systick_advance,
//     Wall-Clock time_us_64 skaliert mit g_current_hz).
//  2) ECHTER Core1-SysTick (systick_hw_sync): Da Core1s VTOR auf die Gast-
//     Vektortabelle zeigt und Slot 15 (SysTick) dem Gast gehoert, konfigurieren
//     wir den realen Core1-SysTick passend zum Gast-Wunsch. Er feuert dann den
//     Gast-SysTick_Handler NATIV (Handler-Mode) -> systemTime tickt in Echtzeit,
//     ein natives WFI im Gast wird geweckt, und ICSR.VECTACTIVE ist im Handler
//     korrekt. Dadurch entfaellt die fruehere PendSV-Injektion des SysTick-
//     Handlers (die nur bei Gast-MMIO-Aktivitaet lief und WFI nie weckte).
//
// Skalierung: der Gast rechnet in g_current_hz (LPC-Soll-Takt), der reale Core1
// laeuft mit clk_sys -> Reload hochskalieren (systick_hw_sync).
extern uint32_t g_current_hz;   // weiter unten definiert (SYSCON-Takt-Schatten)
struct SysTick {
    uint32_t csr;      // [0]=ENABLE [1]=TICKINT [2]=CLKSOURCE [16]=COUNTFLAG
    uint32_t rvr;      // 24-bit Reload
    uint32_t cvr;      // 24-bit Current
    uint64_t last_us;  // Zeitpunkt des letzten advance
    uint32_t frac;     // Rest-Tick-Bruchteil in 1/1e6 Ticks
    // Diagnose:
    uint32_t trap_reads;   // Anzahl getrappter SysTick-Reads
    uint32_t trap_writes;  // Anzahl getrappter SysTick-Writes
    uint64_t irq_ticks;    // Anzahl emulierter SysTick-Unterlaeufe
    uint32_t guest_ticks_pending; // vom Host-Shim noch auszufuehrende Gast-Handler-Aufrufe
};
SysTick g_systick{};

constexpr uint32_t SYST_CSR_ENABLE    = 1u << 0;
constexpr uint32_t SYST_CSR_TICKINT   = 1u << 1;
constexpr uint32_t SYST_CSR_COUNTFLAG = 1u << 16;

// Treibt den SysTick-SCHATTEN entsprechend der verstrichenen Zeit weiter (nur
// fuer konsistente Gast-Lesewerte). Die tatsaechliche SysTick-Exception liefert
// der reale Core1-SysTick nativ (systick_hw_sync) — hier wird daher NICHT mehr
// injiziert. Wird aus poll_timed_sources() und dem SysTick-MMIO-Read aufgerufen.
void __not_in_flash_func(systick_advance)() {
    uint64_t now = fast_time_us();
    if (!(g_systick.csr & SYST_CSR_ENABLE) || g_systick.rvr == 0) {
        g_systick.last_us = now;
        return;
    }
    uint64_t dt = now - g_systick.last_us;
    g_systick.last_us = now;
    uint32_t hz = g_current_hz ? g_current_hz : 12'000'000u;
    // Verstrichene SysTick-Ticks (Prozessortakt) = dt[us] * hz / 1e6, ganzzahlig
    // mit Rest (double/64-Bit-Division laufen auf dem M33 in Software - kostete
    // ~1400 Takte je Shim-Aufruf). Ganze MHz (Normalfall): nur Multiplikation.
    uint64_t ticks;
    if (hz % 1'000'000u == 0u) {
        ticks = dt * (hz / 1'000'000u);
    } else {
        const uint64_t num = dt * hz + g_systick.frac;
        ticks = num / 1'000'000u;
        g_systick.frac = static_cast<uint32_t>(num - ticks * 1'000'000u);
    }
    if (ticks == 0) return;

    uint32_t period = (g_systick.rvr & 0xFF'FFFFu) + 1u;   // RELOAD+1 Ticks/Zyklus
    uint32_t cur = g_systick.cvr & 0xFF'FFFFu;
    uint32_t underflows = 0;
    // cur zaehlt abwaerts; jeder Durchlauf durch 0 = ein SysTick-Ereignis. Es
    // koennen mehrere Perioden in einem dt liegen -> alle zaehlen (Nachholen).
    if (ticks > cur) {
        uint64_t after = ticks - (cur + 1u);       // Ticks nach dem 1. Nulldurchgang
        uint32_t rem;
        if (after <= 0xFFFF'FFFFull) {             // Normalfall: 32-Bit-Division (Hardware)
            const uint32_t a32 = static_cast<uint32_t>(after);
            underflows = 1u + a32 / period;
            rem = a32 % period;
        } else {
            underflows = 1u + static_cast<uint32_t>(after / period);
            rem = static_cast<uint32_t>(after % period);
        }
        cur = period - 1u - rem;
    } else {
        cur -= static_cast<uint32_t>(ticks);
    }
    g_systick.cvr = cur & 0xFF'FFFFu;
    if (underflows) {
        // Schatten-COUNTFLAG setzen. Die tatsaechlichen Gast-SysTick_Handler-
        // Aufrufe liefert der Host-Shim (emulator.cpp isr_systick_shim) anhand
        // von guest_ticks_pending — so bleibt systemTime korrekt, auch wenn der
        // reale SysTick fuer Sub-ms-Timer schneller feuert als die Gast-Periode.
        g_systick.csr |= SYST_CSR_COUNTFLAG;
        g_systick.irq_ticks += underflows;
        if (g_systick.csr & SYST_CSR_TICKINT)
            g_systick.guest_ticks_pending += underflows;
    }
}

// Vorwaertsdeklaration: absolute Zeit (time_us_64-Domain) des naechsten
// faelligen CT-Match-INTERRUPTS, ~0 wenn keiner ansteht. Definition nach
// ct_advance (braucht CtModel/g_ct). Treibt die adaptive SysTick-Reload-Wahl.
uint64_t next_ct_irq_deadline_us();

// Programmiert den ECHTEN Core1-SysTick als HOST-Zeitbasis ("HW-Alarm"). Slot 15
// zeigt auf unseren isr_systick_shim (emulator.cpp). Nur auf Core1 (SysTick ist
// per-Core; Core1s VTOR = Gast-Tabelle). Ein nativer RP2350-Timer-Alarm-IRQ
// koennte hier NICHT genutzt werden: seine IRQ-Nummer wuerde in einen LPC-IRQ-
// Slot der Gast-Vektortabelle zeigen. Der M33-SysTick ist der einzige Core1-
// Hardware-Timer, dessen Vektor der Host besitzt.
//
// Reload ist ADAPTIV = Minimum aus:
//   - Host-Obergrenze 1 ms (garantiert regelmaessiges Advance / PWM-Update),
//   - Gast-SysTick-Periode (falls der Gast SysTick aktiviert hat),
//   - Zeit bis zum naechsten faelligen CT-Match-Interrupt (bis in den us-Bereich)
// nach unten auf ~30 us begrenzt (bounded IRQ-/Injektions-Overhead). Damit
// bekommen auch Sub-ms-Timer-Matches einen rechtzeitigen Wakeup aus __WFI(),
// ohne eine starre Hochfrequenz-ISR. Der reale SysTick laeuft, wenn der Gast
// SysTick+TICKINT nutzt ODER ein CT-Match-Interrupt aussteht; sonst gestoppt
// (reines MMIO-Polling treibt das Advance dann selbst).
uint32_t s_cyc_per_us = 0;   // clk_sys-Takte je us (von systick_program_hw gesetzt)
// Host-SysTick erst scharf schalten, wenn Core1 die Gast-Vektortabelle (mit
// dem SysTick-Shim in Slot 15) aktiv hat. Beim (Neu)start ruft guest_reset()
// reset() -> systick_program_hw(), solange VTOR noch auf die SDK-Tabelle zeigt
// und die CT-Modelle noch den alten Zustand tragen (z. B. 2-us-Periode): der
// SysTick feuerte dann in den SDK-Standardhandler (BKPT) - mit C_DEBUGEN haelt
// Core1 an, sonst HardFault. Der Gast startete nie, nur 'reboot' half.
volatile bool g_host_vectors_ok = false;

void __not_in_flash_func(systick_program_hw)() {
    if (get_core_num() != 1u) return;   // SysTick ist per-Core; nur Core1 relevant
    if (!g_host_vectors_ok) { systick_hw->csr = 0u; return; }
    const uint64_t now = fast_time_us();
    const bool guest_en  = (g_systick.csr & SYST_CSR_ENABLE) && (g_systick.rvr != 0u);
    const bool guest_irq = guest_en && (g_systick.csr & SYST_CSR_TICKINT);
    const uint64_t ct_deadline = next_ct_irq_deadline_us();
    const bool ct_pending = (ct_deadline != ~uint64_t(0));
    // Sicherheitsnetz: sind bereits LPC-IRQs pending (z. B. mehrere Timer haben
    // gleichzeitig gematcht, aber pro PendSV-Lauf wird nur einer injiziert), muss
    // der Host-Tick weiterlaufen, bis alle ausgeliefert sind — auch wenn der Gast
    // kein SysTick nutzt und kein weiterer Match ansteht. Sonst blieben die
    // uebrigen IRQs bis zum naechsten Ausloeser liegen.
    // Nur IRQs, die JETZT zustellbar sind, rechtfertigen einen schnellen
    // Re-Arm. Laeuft gerade ein injizierter Handler, wird der pendende IRQ bei
    // dessen Ruecksprung nachgeliefert (note_injected_return). Frueher erzwang
    // jeder pendende IRQ einen 30-us-Takt; da der Shim selbst etwa so lange
    // braucht, bekam der Handler keine Rechenzeit mehr -> Livelock (Gast fror
    // z. B. im CT16B1-Handler ein, waehrend UART0 wartete).
    const bool irq_waiting = vnvic::irq_pending() && irq_inject::can_inject_now();
    const bool ncn_busy    = ncn5130::busy();   // NCN-Sendung/PHY braucht Takt

    if (!guest_irq && !ct_pending && !irq_waiting && !ncn_busy) {
        systick_hw->csr = 0u;           // nichts braucht eine Host-Taktquelle
        return;
    }
    // Takte/Umrechnungen nur bei Aenderung neu bestimmen (64-Bit-Division
    // laeuft auf dem M33 in Software; clock_get_hz liegt im Flash).
    static uint32_t s_guest_hz = 0, s_real_hz = 0;
    static uint32_t s_rvr = ~0u;
    static uint64_t s_guest_cycles = 0;
    const uint32_t guest_hz = g_current_hz ? g_current_hz : 12'000'000u;
    if (guest_hz != s_guest_hz || !s_real_hz) {
        uint32_t rh = clock_get_hz(clk_sys);
        s_real_hz    = rh ? rh : 150'000'000u;
        s_cyc_per_us = s_real_hz / 1'000'000u;
        s_guest_hz   = guest_hz;
        s_rvr        = ~0u;
    }
    const uint32_t real_hz = s_real_hz;

    // Host-Obergrenze: mindestens jede 1 ms ein Advance.
    uint64_t reload = real_hz / 1000u;
    if (guest_en) {
        const uint32_t rvr = g_systick.rvr & 0xFF'FFFFu;
        if (rvr != s_rvr) {
            s_rvr = rvr;
            s_guest_cycles = (static_cast<uint64_t>(rvr) + 1u) * real_hz / guest_hz;
        }
        if (s_guest_cycles < reload) reload = s_guest_cycles;
    }
    if (ct_pending) {
        const uint64_t d_us = (ct_deadline > now) ? ct_deadline - now : 0u;
        if (d_us < reload) {                           // reload/cyc_per_us >= 1 ms
            const uint64_t d_cycles = d_us * s_cyc_per_us;
            if (d_cycles < reload) reload = d_cycles;
        }
    }
    // Warten IRQs auf Auslieferung, schnellstmoeglich erneut feuern (Floor).
    if (irq_waiting) reload = 0u;
    // Untergrenze: ~30 us fuer das Nachliefern wartender IRQs (Livelock-Schutz,
    // s. o.), fuer einen Match-Deadline nur ~3 us - der Shim kostet heute
    // ~10 us, ein 30-us-Boden verspaetete den Periodenreset-IRQ unnoetig.
    const uint64_t floor_cycles = static_cast<uint64_t>(s_cyc_per_us) * (irq_waiting ? 30u : 3u);
    if (reload < floor_cycles)     reload = floor_cycles;
    if (reload < 1u)               reload = 1u;
    if (reload > 0x0100'0000ull)   reload = 0x0100'0000ull;   // 24-bit RVR + 1
    systick_hw->rvr = static_cast<uint32_t>(reload - 1u);
    systick_hw->cvr = 0u;               // Zaehler + COUNTFLAG zuruecksetzen
    systick_hw->csr = (1u << 2) | (1u << 1) | (1u << 0);   // CLKSOURCE|TICKINT|ENABLE
}

uint32_t __not_in_flash_func(systick_read32)(uint32_t addr) {
    ++g_systick.trap_reads;
    switch (addr & 0xFFu) {
        case 0x10:                          // SYST_CSR
        {
            systick_advance();
            uint32_t v = g_systick.csr;
            g_systick.csr &= ~SYST_CSR_COUNTFLAG;   // COUNTFLAG liest sich clear
            return v;
        }
        case 0x14: return g_systick.rvr;    // SYST_RVR
        case 0x18: systick_advance(); return g_systick.cvr;   // SYST_CVR
        case 0x1C: return 0x4000'0000u;     // SYST_CALIB: NOREF=0, kein exakter 10ms
        default:   return 0;                // ICTR/ACTLR-Bereich (0x00..0x0C)
    }
}

void __not_in_flash_func(systick_write32)(uint32_t addr, uint32_t value) {
    ++g_systick.trap_writes;
    switch (addr & 0xFFu) {
        case 0x10:                          // SYST_CSR
            systick_advance();
            g_systick.csr = value & 0x7u;   // ENABLE|TICKINT|CLKSOURCE
            g_systick.last_us = fast_time_us();
            g_systick.frac = 0;
            break;
        case 0x14: g_systick.rvr = value & 0xFF'FFFFu; break;  // SYST_RVR
        case 0x18:                          // SYST_CVR: jeder Write -> 0, COUNTFLAG clear
            g_systick.cvr = 0;
            g_systick.csr &= ~SYST_CSR_COUNTFLAG;
            g_systick.frac = 0;
            break;
        default: break;                     // ICTR (RO) / ACTLR: ignorieren
    }
    // Realen Core1-SysTick (Host-Zeitbasis) an den neuen Gast-Zustand angleichen.
    systick_program_hw();
}

// Byteweiser SysTick-Write-Sammler: buendelt die 4 Bytes eines STR zu einem
// 32-bit-Wort und ruft systick_write32 beim letzten Byte des Registers. Nutzt
// den aktuellen Registerwert als Default fuer nicht (mit)geschriebene Bytes.
struct SysTickCollector { uint32_t aligned; uint8_t bytes[4]; uint8_t mask; };
SysTickCollector g_systick_collector{0, {0,0,0,0}, 0};

void __not_in_flash_func(systick_collect_byte)(uint32_t addr, uint8_t val) {
    uint32_t aligned = addr & ~3u;
    if (g_systick_collector.mask != 0 &&
        g_systick_collector.aligned != aligned) {
        // Vorheriges Wort unvollstaendig -> mit aktuellem Wert flushen.
        uint32_t cur = systick_read32(g_systick_collector.aligned);
        for (int i = 0; i < 4; ++i)
            if (g_systick_collector.mask & (1u << i))
                cur = (cur & ~(0xFFu << (i * 8))) |
                      (static_cast<uint32_t>(g_systick_collector.bytes[i]) << (i * 8));
        systick_write32(g_systick_collector.aligned, cur);
        g_systick_collector = {0, {0,0,0,0}, 0};
    }
    g_systick_collector.aligned = aligned;
    uint32_t lane = addr & 3u;
    g_systick_collector.bytes[lane] = val;
    g_systick_collector.mask |= static_cast<uint8_t>(1u << lane);
    if (g_systick_collector.mask == 0xF) {
        uint32_t v = static_cast<uint32_t>(g_systick_collector.bytes[0])
                   | (static_cast<uint32_t>(g_systick_collector.bytes[1]) << 8)
                   | (static_cast<uint32_t>(g_systick_collector.bytes[2]) << 16)
                   | (static_cast<uint32_t>(g_systick_collector.bytes[3]) << 24);
        systick_write32(aligned, v);
        g_systick_collector = {0, {0,0,0,0}, 0};
    }
}

// SYSCON-Schattenregister
uint32_t        g_syspllctrl   = 0;       // MSEL[4:0], PSEL[6:5]
uint32_t        g_syspllclksel = 0;       // 0 = IRC, 1 = SYSOSC
uint32_t        g_mainclksel   = 0;       // 0 = IRC, 2 = SYSPLLOUT
uint32_t        g_sysahbclkdiv = 1;
uint32_t        g_pdruncfg     = 0xFFFF;
uint32_t        g_bodctrl      = 0;        // LPC BODCTRL-Schatten
// SYSAHBCLKCTRL (Peripherie-Takt-Gates) + UARTCLKDIV (UART-Teiler). Beide MUESSEN
// modelliert werden: sblib serial.begin() setzt UARTCLKDIV=1 und berechnet daraus
// den Baud-Divisor `SystemCoreClock*SYSAHBCLKDIV/UARTCLKDIV/16/baud`. Ohne Modell
// las UARTCLKDIV 0 -> Division durch 0 -> divisor=0 -> uart0_ensure_hw brach ab
// (apply_format uebersprungen) -> UART blieb im uart_init-Default 115200 8N1
// statt 19200 8E1 (per 'stats' lcr_h=0x70). Reset-Default UARTCLKDIV=0 (UART-Takt
// aus), der Gast aktiviert ihn in begin(); SYSAHBCLKCTRL Reset-Default 0x3F.
uint32_t        g_sysahbclkctrl = 0x3F;
uint32_t        g_uartclkdiv    = 0;

// Bildet das LPC-Brownout-Detect auf die *echte* RP2350-POWMAN-BOD ab.
//
// WICHTIGE HARDWARE-EINSCHRÄNKUNG: Die LPC1115-BOD überwacht die 3,3-V-
// VDD-Versorgung (Schwellen ~1,7..2,9 V). Die RP2350-POWMAN-BOD überwacht
// dagegen die *Core-Rail* (~1,1 V, VSEL 0,473..1,204 V). Eine wörtliche
// Übersetzung der 3,3-V-Schwellen wäre physikalisch sinnlos und ein Anheben
// der Core-Schwelle würde im Feldgerät spurious Resets riskieren. Daher:
//   - VSEL bleibt auf RP2350-Default (sichere Core-Brownout-Schwelle).
//   - Setzt der Gast BODRSTENA, stellen wir nur sicher, dass die RP2350-BOD
//     überhaupt aktiv ist (EN). Damit löst echte Unterspannung am Gerät einen
//     Hardware-Reset aus — wie es die LPC-Firmware erwartet.
void bod_apply() {
    if (g_bodctrl & BODCTRL_BODRSTENA) {
        powman_set_bits(&powman_hw->bod, POWMAN_BOD_EN_BITS);
    }
}
uint8_t         g_iocon[256]{};
uint32_t        g_start_aprp = 0, g_start_erp = 0, g_start_srp = 0;
uint32_t        g_start_prev = 0;
bool            g_start_primed = false;
uint32_t        g_current_hz   = 12'000'000; // Default IRC

peripherals::Stats g_stats{};
bool            g_in_post_hook = false;
bool            g_pll_reconfig_pending = false;

// IOCON-Registeroffset (Byte, relativ zu IOCON_BASE) je LPC-Pin. Reihenfolge =
// physisches LPC11xx-IOCON-Layout (UM10398 / CMSIS LPC_IOCON_TypeDef, exakt wie
// sblib platform.cpp ioconOffsets). 0xFFFF = kein IOCON-Register. Wird genutzt,
// um die MODE-Bits (Pull-up/-down) eines Pins auf den echten RP2350-Pad
// anzuwenden — sonst floaten LPC-Input-Pins (z. B. der Selfbus-PROG-Taster mit
// INPUT|PULL_UP) auf dem RP2350-Default (Pull-down) und werden nie erkannt.
constexpr uint16_t IOCON_NONE = 0xFFFFu;
constexpr uint16_t IOCON_OFF[4][12] = {
    // Port 0: P0_0..P0_11
    { 0x00C, 0x010, 0x01C, 0x02C, 0x030, 0x034,
      0x04C, 0x050, 0x060, 0x064, 0x068, 0x074 },
    // Port 1: P1_0..P1_11
    { 0x078, 0x07C, 0x080, 0x090, 0x094, 0x0A0,
      0x0A4, 0x0A8, 0x014, 0x038, 0x06C, 0x098 },
    // Port 2: P2_0..P2_11
    { 0x008, 0x028, 0x05C, 0x08C, 0x040, 0x044,
      0x000, 0x020, 0x024, 0x054, 0x058, 0x070 },
    // Port 3: P3_0..P3_5 (Rest nicht bestueckt)
    { 0x084, 0x088, 0x09C, 0x0AC, 0x03C, 0x048,
      IOCON_NONE, IOCON_NONE, IOCON_NONE, IOCON_NONE, IOCON_NONE, IOCON_NONE },
};

// Wendet die IOCON-MODE-Bits (Pull-up/-down) eines LPC-Pins auf den gemappten
// echten RP2350-Pad an. Fuer Output-Pins werden die Pulls deaktiviert (der Pin
// treibt aktiv). Bridge-Pins (ADC/SPI/Capture/Match) bleiben unberuehrt.
// Pull-Widerstaende direkt im Pad-Register (RAM-Pfad; die SDK-Funktionen
// liegen im Flash und kosteten im Trap bis zu ~60 us).
inline void pad_pulls(uint g, bool up, bool down) {
    hw_write_masked(&pads_bank0_hw->io[g],
                    (up ? PADS_BANK0_GPIO0_PUE_BITS : 0u) | (down ? PADS_BANK0_GPIO0_PDE_BITS : 0u),
                    PADS_BANK0_GPIO0_PUE_BITS | PADS_BANK0_GPIO0_PDE_BITS);
}

bool g_e9_warned = false;   // Hinweis auf Erratum RP2350-E9 nur einmal

void __not_in_flash_func(apply_pull_to_hw)(uint8_t port, uint8_t pin) {
    if (port >= 4u || pin >= 12u) return;
    uint16_t off = IOCON_OFF[port][pin];
    if (off == IOCON_NONE) return;
    const int g = peripherals::lpc_out_gpio(lpc_pin_idx(port, pin));   // ohne Bridge-Pads
    if (g < 0) return;
    if ((g_gpio[port].dir >> pin) & 1u) {            // Output -> kein Pull
        pad_pulls(static_cast<uint>(g), false, false);
        return;
    }
    switch ((g_iocon[off] >> 3) & 0x3u) {            // IOCON MODE[1:0]
        case 0x1:                                    // pull-down
            // Erratum RP2350-E9 (Chips bis A2): Ein Eingang mit Pull-down und
            // aktivem Input-Buffer bleibt nach einem High-Pegel bei ~2 V haengen
            // und liest weiter 1. Abhilfe nur extern (Pull-down <= 8,2 kOhm).
            pad_pulls(static_cast<uint>(g), false, true);
            if (!g_e9_warned) {
                g_e9_warned = true;
                std::printf("[GPIO] Hinweis: P%u_%u (GP%d) mit Pull-down - RP2350-Erratum E9: "
                            "externen Pull-down <= 8,2 kOhm vorsehen\n", port, pin, g);
            }
            break;
        case 0x2: pad_pulls(static_cast<uint>(g), true, false);  break;   // pull-up
        default:  pad_pulls(static_cast<uint>(g), false, false); break;   // inactive/repeater
    }
}

// Reverse-Lookup: IOCON-Byteoffset (word-aligned) -> Pin, dann Pull anwenden.
void apply_iocon_pull(uint32_t byte_off) {
    for (uint8_t port = 0; port < 4u; ++port)
        for (uint8_t pin = 0; pin < 12u; ++pin)
            if (IOCON_OFF[port][pin] == byte_off) {
                apply_pull_to_hw(port, pin);
                return;
            }
}

void __not_in_flash_func(apply_gpio_to_hw)(uint8_t lpc_pin, bool out, bool level) {
    if (lpc_pin >= config::LPC_PIN_COUNT) return;
    const int g = peripherals::lpc_out_gpio(lpc_pin);   // ohne ADC/SPI/Timer-/UART-Bridge-Pads
    if (g < 0) return;
    // Nur beim ersten Mal (Pad noch nicht SIO) ueber das SDK initialisieren; ein
    // reiner Richtungswechsel laeuft ueber SIO-/Pad-Register (Firmware schaltet
    // z. B. Pins zyklisch zwischen Ein- und Ausgang).
    if (gpio_get_function(static_cast<uint>(g)) != GPIO_FUNC_SIO) gpio_init(static_cast<uint>(g));
    if (out) {
        gpio_put(static_cast<uint>(g), level);         // Pegel vor dem Umschalten
        gpio_set_dir(static_cast<uint>(g), true);
        pad_pulls(static_cast<uint>(g), false, false); // Ausgang treibt aktiv
    } else {
        gpio_set_dir(static_cast<uint>(g), false);
        // Eingang: Pull-Konfiguration aus dem IOCON-Schatten anwenden, damit ein
        // Taster gegen GND (PROG-Pin, INPUT|PULL_UP) sauber erkannt wird.
        apply_pull_to_hw(static_cast<uint8_t>(lpc_pin / 12u),
                         static_cast<uint8_t>(lpc_pin % 12u));
    }
}

// LPC1115-PLL-Modell (UM10398, Kap. 3.5.5):
//   F_CCO  = F_CLKIN * 2 * P * (M+1)
//   F_OUT  = F_CLKIN * (M+1)
//   gültig: 156 MHz <= F_CCO <= 320 MHz
uint32_t recompute_target_hz() {
    uint32_t f_in = 12'000'000; // IRC nominal 12 MHz
    if ((g_syspllclksel & 0x3u) == 1u) f_in = 12'000'000; // SYSOSC; 12 MHz Annahme
    uint32_t msel = (g_syspllctrl & 0x1Fu) + 1u;          // M + 1
    uint32_t f_pll = f_in * msel;
    uint32_t f_main = ((g_mainclksel & 0x3u) == 3u) ? f_pll
                    : ((g_mainclksel & 0x3u) == 0u) ? 12'000'000u
                    : f_in;
    uint32_t div = g_sysahbclkdiv ? g_sysahbclkdiv : 1u;
    return f_main / div;
}

// Übernimmt die vom Gast programmierte LPC-Soll-Frequenz als Zeitbasis der
// emulierten Peripherie (Timer-Tick-Skalierung in ct_advance, UART-Baud in
// uart0_ensure_hw, CLI-Anzeige). Der ECHTE RP2350-Systemtakt wird BEWUSST NICHT
// verändert.
//
// Grund: set_sys_clock_khz() von Core1 aus aufzurufen, während Core0 USB-CDC/
// CLI/Heartbeat bedient, legt Core0 lahm — die clk_sys-Transition (kurzer
// Wechsel auf clk_ref, pll_sys-Stop/Restart) plus Multicore-Hazard bringt
// USB-/Flash-Timing durcheinander, die CLI friert ein. Für die Korrektheit der
// Emulation ist der reale Takt ohnehin irrelevant: ct_advance skaliert REALE
// Wall-Clock-Zeit (time_us_64) mit g_current_hz, die UART-Baud wird aus
// g_current_hz berechnet und real über clk_peri gesetzt. Zusätzlich braucht der
// Trap-and-Emulate-Pfad die volle RP2350-Frequenz als Reserve, um die Gast-
// Peripherie in Echtzeit zu bedienen — ein Herunterregeln auf die LPC-Frequenz
// würde den Emulator selbst ausbremsen.
// Einzige Einbuße: native Busy-Loops des Gasts und die gast-eigene SysTick
// laufen mit der realen (stabilen) RP2350-Frequenz statt der LPC-Soll-Frequenz.
void retarget_rp2350_clock(uint32_t target_hz) {
    if (target_hz < 12'000'000u || target_hz > 150'000'000u) return;
    if (target_hz == g_current_hz)                            return;

    g_current_hz = target_hz;
    ++g_stats.pll_reconfigs;
    // Realen Core1-SysTick auf den neuen Soll-Takt umskalieren (Reload haengt von
    // g_current_hz ab). Wichtig, falls der Gast SysTick VOR der PLL-Konfiguration
    // aufsetzt und der Takt sich danach aendert.
    systick_program_hw();
    uart0_clock_changed();  // UART-Baud haengt am (neuen) Takt
    std::printf("[CLK] LPC-Soll-Takt %lu kHz uebernommen "
                "(emulierte Zeitbasis; RP2350-Takt unveraendert)\n",
                static_cast<unsigned long>((target_hz + 500u) / 1000u));
}

// SYSCON 32-Bit-Schreibzugriff (kommt in 4 Byte-Schritten an). Wir halten
// den Wert in einem RAM-Schatten, und merken uns für PLL-relevante Register
// dass eine Re-Konfiguration anliegt — die wird einmalig im Post-Hook nach
// dem letzten Byte ausgeführt, damit wir nicht 4× neu takten.
void syscon_write32(uint32_t addr, uint32_t value) {
    switch (addr) {
        case SYSMEMREMAP:
            // LPC SYSMEMREMAP: 0=BootROM, 1=User-RAM, 2=User-Flash. Ein
            // Schreiben in einen User-Mode markiert den Vektor-Remap. Der
            // Selfbus-Bootloader setzt 0x01 unmittelbar vor dem Sprung in die
            // Applikation (Vektortabelle wurde zuvor nach RAM kopiert). Auf dem
            // Cortex-M33 gibt es kein SYSMEMREMAP — wir bilden den Remap auf
            // VTOR ab und stellen IRQ-/Fault-Vektoren auf die Applikation um.
            // (Cortex-M0+-Reset-Default ist BootROM; nur User-Mode triggert.)
            if ((value & 0x3u) != 0u) {
                emulator::activate_bootloader_handover();
            }
            break;
        case SYSPLLCTRL:    g_syspllctrl   = value & 0x7Fu; g_pll_reconfig_pending = true; break;
        case SYSPLLCLKSEL:  g_syspllclksel = value & 0x3u;  g_pll_reconfig_pending = true; break;
        case MAINCLKSEL:    g_mainclksel   = value & 0x3u;  g_pll_reconfig_pending = true; break;
        case SYSAHBCLKDIV:  g_sysahbclkdiv = value & 0xFFu; g_pll_reconfig_pending = true; break;
        case SYSAHBCLKCTRL: g_sysahbclkctrl = value;                                         break;
        case UARTCLKDIV:    g_uartclkdiv    = value & 0xFFu; uart0_clock_changed();             break;
        case PDRUNCFG:      g_pdruncfg     = value;                                           break;
        case BODCTRL:       g_bodctrl      = value & 0x1Fu; bod_apply();                       break;
        case SYSPLLCLKUEN:
        case MAINCLKUEN:
            if (value & 1u) g_pll_reconfig_pending = true;
            break;
        case STARTAPRP0:    g_start_aprp = value & START_MASK; g_pin_irq_dirty = true;        break;
        case STARTERP0:     g_start_erp  = value & START_MASK; g_pin_irq_dirty = true;        break;
        case STARTRSRP0CLR: g_start_srp &= ~(value & START_MASK); g_pin_irq_dirty = true;     break;
        default:
            break;
    }
}

uint32_t __not_in_flash_func(syscon_read32)(uint32_t addr) {
    switch (addr) {
        case SYSPLLCTRL:   return g_syspllctrl;
        case SYSPLLSTAT:   return 1; // PLL locked (immer)
        case SYSPLLCLKSEL: return g_syspllclksel;
        case SYSPLLCLKUEN: return 1;
        case MAINCLKSEL:   return g_mainclksel;
        case MAINCLKUEN:   return 1;
        case SYSAHBCLKDIV: return g_sysahbclkdiv;
        case SYSAHBCLKCTRL: return g_sysahbclkctrl;
        case UARTCLKDIV:   return g_uartclkdiv;
        case PDRUNCFG:     return g_pdruncfg;
        case BODCTRL:      return g_bodctrl;
        case STARTAPRP0:   return g_start_aprp;
        case STARTERP0:    return g_start_erp;
        case STARTSRP0:    return g_start_srp;
        default:
            return 0;
    }
}

// Sammler für Word-Zugriffe, die in 4 Byte-Calls anliegen. Wir bündeln nur
// SYSCON, weil dort Reihenfolge und Word-Atomarität wichtig ist.
struct WordCollector {
    uint32_t addr_aligned;
    uint8_t  bytes[4];
    uint8_t  written_mask;
};
WordCollector g_syscon_collector{0,{0,0,0,0},0};

bool collector_complete(WordCollector& c) {
    return c.written_mask == 0xF;
}

void __not_in_flash_func(syscon_collect_byte)(uint32_t addr, uint8_t val) {
    uint32_t aligned = addr & ~3u;
    if (g_syscon_collector.written_mask != 0 &&
        g_syscon_collector.addr_aligned != aligned) {
        // Vorheriges Word unvollständig — flushen mit aktuellem Schatten als Default.
        uint32_t cur = syscon_read32(g_syscon_collector.addr_aligned);
        for (int i = 0; i < 4; ++i) {
            if (g_syscon_collector.written_mask & (1u << i)) {
                cur = (cur & ~(0xFFu << (i * 8))) |
                      (static_cast<uint32_t>(g_syscon_collector.bytes[i]) << (i * 8));
            }
        }
        syscon_write32(g_syscon_collector.addr_aligned, cur);
        g_syscon_collector = {0, {0,0,0,0}, 0};
    }
    g_syscon_collector.addr_aligned = aligned;
    uint32_t lane = addr & 3u;
    g_syscon_collector.bytes[lane] = val;
    g_syscon_collector.written_mask |= static_cast<uint8_t>(1u << lane);

    if (collector_complete(g_syscon_collector)) {
        uint32_t value = static_cast<uint32_t>(g_syscon_collector.bytes[0])       |
                         (static_cast<uint32_t>(g_syscon_collector.bytes[1]) << 8) |
                         (static_cast<uint32_t>(g_syscon_collector.bytes[2]) << 16) |
                         (static_cast<uint32_t>(g_syscon_collector.bytes[3]) << 24);
        syscon_write32(aligned, value);
        g_syscon_collector = {0, {0,0,0,0}, 0};
    }
}

// =========================================================================
// UART0-Modell: 16550-kompatibel; Backend = RP2350 uart0.
// =========================================================================
struct UartModel {
    uint8_t  ier;
    uint8_t  lcr;
    uint8_t  fcr;
    uint8_t  mcr;
    uint16_t divisor;
    uint8_t  fdr;        // Fractional Divider (Reset 0x10: MULVAL=1, DIVADDVAL=0)
    uint8_t  scr;        // Scratch-Register
    uart_inst_t* hw;
    bool     init_done;
    // THRE-Interrupt-Quelle (16550): wird gesetzt, sobald THR leer ist und der
    // THRE-IRQ aktiv ist (THR-Write -> sofort wieder leer; IER.THRE 0->1 bei
    // leerem THR). Geloescht durch IIR-Read, der THRE meldet, oder THR-Write.
    bool     thre_int;
};
UartModel g_uart0{};

// UART0-RX-Diagnosezaehler (via 'uart status' sichtbar). Grenzen ein, WO der
// interruptgetriebene sblib-Empfang bricht: kommt der RX-IRQ (rx_irq_pends),
// liest der Gast das RBR (rbr_reads), sendet er (tx_writes)?
uint32_t g_uart0_rx_irq_pends = 0;
uint32_t g_uart0_rbr_reads    = 0;
uint32_t g_uart0_tx_writes    = 0;
// LEVEL-Halte-Flag fuer den UART0-RX-IRQ: true = wir haben fuer die aktuell
// anliegenden Empfangsdaten bereits GENAU EINMAL gepended, der Gast hat sie noch
// nicht vollstaendig gedraint. Verhindert, dass poll_timed_sources (laeuft sehr
// oft: jeder SysTick-Shim + WFI-Loop) bei DAUERHAFT anliegenden Daten pro Zyklus
// erneut pended -> sonst UART-RX-IRQ-Sturm (RX-IRQ-pends=320996 vs RBR-reads=1,
// live=1, Gast-Thread verhungert in der ISR). Wird beim Leerlaufen der FIFO/des
// Rings zurueckgesetzt (RBR-Read + poll) -> naechste Daten penden wieder frisch.
// Analog zum Timer-IR-Flag (echter NVIC ist level-, nicht flankengetriggert).
bool g_uart0_rx_signaled = false;

// uart_init-Enter/Exit-Zaehler (Diagnose, via 'stats'). uart_init() der
// Pico-SDK enthaelt unreset_block_num_wait_blocking (Busy-Wait). Laeuft es im
// MMIO-Fault-Handler (Core1) und blockiert, kann der reale SysTick (niedrigere
// Prio als der Fault-Handler) nicht mehr preempten -> SysTick-Shim steht ->
// Core1 komplett blockiert. enter>exit beweist genau diesen Hang in uart_init.
uint32_t g_uart_init_enter = 0;
uint32_t g_uart_init_exit  = 0;

// Letzter getrappter MMIO-Zugriff (via 'uart status'). Die Adresse identifiziert
// das zuletzt beruehrte LPC-Peripherie-Register -> zeigt, wo der Gast haengt,
// wenn er in einer Nicht-MMIO-Schleife steht (Adresse aendert sich dann nicht).
uint32_t g_last_mmio_addr  = 0;
bool     g_last_mmio_write = false;

// --- Virtuelle UART0 <-> USB CDC#2 Kopplung -------------------------------
// Zwei SPSC-Ringpuffer (lock-frei, je ein Producer/Consumer auf getrennten
// Cores), damit Gast-UART0 (Core1, MMIO-Trap) und USB-CDC#2 (Core0, TinyUSB)
// ohne Draht/Pin gekoppelt werden koennen (config uart0_cdc):
//   TX-Ring: Core1 (THR-Write) -> Core0 (uart0_cdc_tx_pop -> CDC#2 write)
//   RX-Ring: Core0 (CDC#2 read -> uart0_cdc_rx_push) -> Core1 (RBR-Read)
// Umgeht die HW-uart0-Pin-Beschraenkung (nur GP0/1/12/13/16/17/28/29) und die
// pinabhaengige IOCON-Funktionsselektion komplett.
constexpr uint32_t UART0_RING = 256;   // Zweierpotenz
struct SpscRing {
    uint8_t                buf[UART0_RING];
    std::atomic<uint32_t>  head{0};     // Producer schreibt
    std::atomic<uint32_t>  tail{0};     // Consumer liest
};
SpscRing g_uart0_tx;   // Gast -> PC
SpscRing g_uart0_rx;   // PC -> Gast

bool __not_in_flash_func(ring_push)(SpscRing& r, uint8_t b) {
    uint32_t h = r.head.load(std::memory_order_relaxed);
    uint32_t n = (h + 1u) & (UART0_RING - 1u);
    if (n == (r.tail.load(std::memory_order_acquire) & (UART0_RING - 1u)))
        return false;                   // voll -> Byte verwerfen
    r.buf[h & (UART0_RING - 1u)] = b;
    r.head.store(h + 1u, std::memory_order_release);
    return true;
}
bool __not_in_flash_func(ring_pop)(SpscRing& r, uint8_t& b) {
    uint32_t t = r.tail.load(std::memory_order_relaxed);
    if ((t & (UART0_RING - 1u)) == (r.head.load(std::memory_order_acquire) & (UART0_RING - 1u)))
        return false;                   // leer
    b = r.buf[t & (UART0_RING - 1u)];
    r.tail.store(t + 1u, std::memory_order_release);
    return true;
}
bool __not_in_flash_func(ring_empty)(const SpscRing& r) {
    return (r.head.load(std::memory_order_acquire) & (UART0_RING - 1u)) ==
           (r.tail.load(std::memory_order_acquire) & (UART0_RING - 1u));
}

// Routet den LPC-UART0 auf echte RP2350-UART-Pads (config uart0_tx/uart0_rx).
// Waehlt anhand der Pads das RP-Peripheral (uart0 ODER uart1) und setzt beide
// Pins auf GPIO_FUNC_UART (analog SPI/I2C-Bridge). Ohne dieses Routing aktiviert
// uart_init() nur das Peripheral, aber KEIN Signal erreicht einen Pin. Nur
// gueltige, zum SELBEN Peripheral gehoerende TX/RX-Paare werden geroutet; sonst
// Warnung + kein Routing (der Gast blockiert nicht). Reagiert idempotent auf
// spaetere Config-Aenderungen.
void uart0_apply_pins() {
    int tx = config::uart0_tx_gpio();
    int rx = config::uart0_rx_gpio();

    // Nichts konfiguriert -> evtl. altes Routing zuruecknehmen.
    if (tx < 0 && rx < 0) {
        g_uart0_tx_gpio = -1;
        g_uart0_rx_gpio = -1;
        return;
    }
    if (tx == g_uart0_tx_gpio && rx == g_uart0_rx_gpio) return;  // unveraendert

    uart_inst_t* inst = nullptr;
    gpio_function_t tx_func, rx_func;
#if defined(EMU_STDIO_UART)
    // Die CLI-UART des Boards ist tabu: weder ihre Pads noch ihr Peripheral.
    if (tx == PICO_DEFAULT_UART_TX_PIN || tx == PICO_DEFAULT_UART_RX_PIN ||
        rx == PICO_DEFAULT_UART_TX_PIN || rx == PICO_DEFAULT_UART_RX_PIN ||
        (resolve_uart_pins(tx, rx, inst, tx_func, rx_func) &&
         inst == (PICO_DEFAULT_UART == 0 ? rp2350_hw::inst0() : rp2350_hw::inst1()))) {
        std::printf("[UART0] WARN: GP%d/GP%d bzw. uart%d gehoeren der CLI - kein Routing\n",
                    tx, rx, PICO_DEFAULT_UART);
        g_uart0_tx_gpio = -1;
        g_uart0_rx_gpio = -1;
        return;
    }
#endif
    if (!resolve_uart_pins(tx, rx, inst, tx_func, rx_func)) {
        std::printf("[UART0] WARN: GP%d/GP%d ist kein gueltiges RP-UART-Paar "
                    "(uart0 TX 0/12/16 RX 1/13/17; uart1 TX 4/8/20/24 RX 5/9/21/25; "
                    "+ Alt-Funktion GP2/3/6/7/10/11/14/15/18/19/22/23/26/27) "
                    "- kein Routing\n", tx, rx);
        g_uart0_tx_gpio = -1;
        g_uart0_rx_gpio = -1;
        return;
    }
    // Peripheral-Wechsel: g_uart0.hw wird von uart0_ensure_hw uebernommen.
    g_uart0.hw = inst;
    gpio_set_function(static_cast<uint>(tx), tx_func);
    gpio_set_function(static_cast<uint>(rx), rx_func);
    // Pull-up auf den RX-Pin: der Ruhepegel einer UART-Leitung ist HIGH. Ohne
    // angeschlossene Gegenstelle floatet der Pin sonst -> das RP-uart0 sampelt
    // Stoer-/Break-Frames -> uart_is_readable() bleibt DAUERHAFT true -> sblib
    // serial.begin() haengt in `while (LSR & RDR) val = RBR;` (RX-FIFO-Drain).
    // Der Gast fordert denselben Pull ohnehin an (FT12: pinMode(RX, SERIAL_RXD |
    // PULL_UP | HYSTERESIS)); da der Emulator die IOCON-Pull-Konfig nicht auf die
    // gerouteten Pads durchreicht, setzen wir ihn hier explizit. Auf dem Pad
    // wirkt der Pull unabhaengig von der UART-Funktionswahl.
    gpio_pull_up(static_cast<uint>(rx));
    g_uart0_tx_gpio = tx;
    g_uart0_rx_gpio = rx;
    std::printf("[UART0] TX->GP%d RX->GP%d (%s)\n", tx, rx,
                (inst == rp2350_hw::inst0()) ? "uart0" : "uart1");
}

// Uebertraegt das vom Gast programmierte LPC-LCR-Format (Datenbits, Stopbits,
// Paritaet) auf die reale RP2350-PL011 (lcr_h). OHNE das laeuft die HW-uart0 im
// uart_init-Default 8N1 -> ein externes 8E1-Geraet (knxd/FT12, LCR=0x1B) wuerde
// bei JEDEM Frame die Paritaet als Datenbit/Stopbit fehldeuten (Dauer-Framing-
// Error). Busy-wait-frei: es gibt bei der (Re-)Konfiguration keine laufenden
// Zeichen, daher entfaellt die 15-Baud-Wartezeit von uart_set_format() (die im
// MMIO-Fault-Handler ohnehin unerwuenscht waere). Nur Registerschreibzugriffe.
void uart0_apply_format() {
    if (!g_uart0.hw) return;
    const uint8_t lcr = g_uart0.lcr;
    const uint32_t data_bits = 5u + (lcr & 0x03u);         // LPC LCR[1:0]=00..11 -> 5..8
    const bool     two_stop  = (lcr & 0x04u) != 0;         // LPC LCR[2]=1 -> 2 Stopbits
    const bool     pen       = (lcr & 0x08u) != 0;         // LPC LCR[3]=1 -> Paritaet an
    const bool     even      = (lcr & 0x30u) == 0x10u;     // LPC LCR[5:4]=01 -> even
    uint32_t lcr_h = ((data_bits - 5u) << UART_UARTLCR_H_WLEN_LSB) |
                     (two_stop ? (1u << UART_UARTLCR_H_STP2_LSB) : 0u) |
                     (pen  ? UART_UARTLCR_H_PEN_BITS : 0u) |
                     (even ? UART_UARTLCR_H_EPS_BITS : 0u) |
                     UART_UARTLCR_H_FEN_BITS;
    uart_hw_t* hw = uart_get_hw(g_uart0.hw);
    const uint32_t enabled = UART_UARTCR_UARTEN_BITS |
                             UART_UARTCR_TXE_BITS | UART_UARTCR_RXE_BITS;
    uint32_t cr_save = hw->cr;
    hw->cr    = 0;                     // PL011: LCR_H nur bei DISABLED UART schreiben
    hw->lcr_h = lcr_h;
    hw->cr    = cr_save ? cr_save : enabled;
}

// Baudrate nach UM10398 Kap. 13.5.15:
//   UART_PCLK = main_clk / UARTCLKDIV
//   Baud      = UART_PCLK / (16 * DL * (1 + DIVADDVAL/MULVAL))
// main_clk = emulierter Systemtakt * SYSAHBCLKDIV. UARTCLKDIV=0 (Takt aus) wird
// tolerant wie 1 behandelt. Frueher: f_cpu/(16*DL) ohne FDR -> z. B. sblib
// 460800/576000 Baud (FDR-gestuetzt) lagen um 30 % daneben.
uint32_t uart0_baud() {
    if (g_uart0.divisor == 0) return 0;
    const uint64_t f_main = static_cast<uint64_t>(g_current_hz) *
                            (g_sysahbclkdiv ? g_sysahbclkdiv : 1u);
    const uint64_t pclk   = f_main / (g_uartclkdiv ? g_uartclkdiv : 1u);
    uint32_t mul    = (g_uart0.fdr >> 4) & 0x0Fu;
    uint32_t divadd = g_uart0.fdr & 0x0Fu;
    if (mul == 0) mul = 1;
    if (divadd >= mul) divadd = 0;   // ungueltig laut UM (DIVADDVAL < MULVAL) -> ignorieren
    const uint64_t den = 16ull * g_uart0.divisor * (mul + divadd);
    return static_cast<uint32_t>((pclk * mul + den / 2) / den);
}

void uart0_ensure_hw();

// Takt-/Teileraenderung: Baud nur nachfuehren, wenn der Gast die UART bereits
// konfiguriert hat (sonst wuerden Pads schon beim PLL-Setup geroutet).
void uart0_clock_changed() {
    if (g_uart0.divisor != 0) uart0_ensure_hw();
}

void uart0_ensure_hw() {
    // Virtueller CDC-Modus: kein HW-uart0/Pin-Routing — TX/RX laufen ueber die
    // Ringe zu CDC#2. Nur den "konfiguriert"-Status fuehren (fuer LSR/Baud).
    if (config::uart0_cdc_enabled()) {
        g_uart0.init_done = true;
        return;
    }
    // Pins ZUERST routen: waehlt g_uart0.hw (uart0/uart1) anhand der Config-Pads.
    uart0_apply_pins();
    // OHNE gueltiges Pin-Routing (uart0_tx/rx = -1) gibt es KEIN reales HW-Backing.
    // Frueher wurde blind auf uart0 (GP0/GP1) zurueckgefallen + uart_init gerufen —
    // ein so aktiviertes, aber pin-loses UART liest seinen RX-Eingang von einem
    // nicht zugewiesenen (floatenden/low) Pin und meldet DAUERHAFT "readable"
    // (Dauer-0x00-Frames). sblib serial.begin() enthaelt danach die Schleife
    // `while (LPC_UART->LSR & LSR_RDR) val = LPC_UART->RBR;` -> HING ENDLOS
    // (Gast steht in serial.begin(), beobachtet bei FT12 ohne uart0_cdc). Daher:
    // ohne Routing die LPC-UART0 als IDLE-LEITUNG modellieren (kein RX, TX
    // verworfen). Fuer echten seriellen Verkehr: 'uart pins <tx> <rx>' ODER
    // 'uart cdc on' (+ serial_enable=on) nutzen.
    if (g_uart0_rx_gpio < 0 && g_uart0_tx_gpio < 0) {
        g_uart0.hw       = nullptr;
        g_uart0.init_done = true;
        return;
    }
    if (g_uart0.divisor == 0) return;
    uint32_t baud = uart0_baud();
    if (baud == 0) baud = 9600;
    // WICHTIG: KEIN uart_init() hier! Das laeuft im MMIO-Fault-Handler (Core1,
    // Handler-Mode) und enthaelt in der SDK unreset_block_num_wait_blocking()
    // (Busy-Wait); zudem wuerde ein Zugriff auf einen noch im RESET liegenden
    // UART-Block dauerhaft "readable" liefern -> Endlos-/Blockier-Hang (bei FT12
    // beobachtet: Core1 stand im FCR-Handler/serial.begin, mmio-traps + SysTick-
    // Shim eingefroren). Die uart0/uart1-Bloecke werden EINMALIG beim Boot aus
    // dem Reset geholt (uart_hw_boot_init, Core0). Hier nur die busy-wait-freie
    // Baudrate setzen (uart_set_baudrate).
    if (g_uart0.hw) {
        uart_set_baudrate(g_uart0.hw, baud);
        uart0_apply_format();   // 8E1 (o. a.) aus Gast-LCR auf die PL011 uebernehmen
        g_uart0.init_done = true;
    }
}

// Holt uart0 + uart1 EINMALIG beim Boot (Core0, peripherals::init) aus dem Reset
// + initialisiert sie. Danach sind beide Bloecke bereit; spaetere Zugriffe im
// MMIO-Fault-Handler (Core1) brauchen nur noch uart_set_baudrate (busy-wait-frei)
// und uart_is_readable/uart_getc (Peripheral NICHT mehr im Reset -> kein Hang).
// Ohne geroutete Pins treiben/lesen die Bloecke keine echten Pins (harmlos).
void uart_hw_boot_init() {
    ++g_uart_init_enter;                 // vor dem (auf Core0 unkritischen) SDK-Call
    // clk_peri defensiv aufsetzen: ist der Peripherietakt 0, nimmt uart_init()
    // einen stillen Early-Return (uart_clock_get_hz==0) und laesst die UART
    // HW-deaktiviert. Der SDK-Runtime-Init setzt clk_peri zwar bereits auf
    // clk_sys, aber diese Zeile macht die HW-UART-Bereitschaft unabhaengig davon.
    clock_configure(clk_peri, 0,
                    CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_CLK_SYS,
                    clock_get_hz(clk_sys), clock_get_hz(clk_sys));
    // WICHTIG: rp2350_hw::inst0()/inst1() statt der SDK-Makros uart0/uart1 nutzen.
    // Der Emulator definiert UART0_BASE weiter unten auf die LPC-Adresse um,
    // wodurch das Makro 'uart0' auf 0x40008000 statt die echte RP2350-uart0
    // (0x40070000) zeigen wuerde -> uart_init/uart_get_hw traefen die falsche
    // Adresse, die HW-UART0 bliebe stumm (cr/lcr_h lesen 0). Siehe rp2350_hw oben.
    // Die CLI/stdio-UART des Boards (EMU_STDIO_UART, PICO_DEFAULT_UART) hat
    // stdio_init_all() schon eingerichtet -> nicht erneut zuruecksetzen. Die
    // Gast-UART0 kann dann nur das andere Peripheral nutzen.
#if !(defined(EMU_STDIO_UART) && PICO_DEFAULT_UART == 0)
    uart_init(rp2350_hw::inst0(), 115200);
#endif
#if !(defined(EMU_STDIO_UART) && PICO_DEFAULT_UART == 1)
    uart_init(rp2350_hw::inst1(), 115200);
#endif
    ++g_uart_init_exit;                  // nur erreicht, wenn beide zurueckkehrten
}

uint8_t __not_in_flash_func(uart0_read_reg)(uint32_t addr) {
    bool dlab = (g_uart0.lcr & 0x80u) != 0;
    const bool cdc = config::uart0_cdc_enabled();
    switch (addr) {
        case UART0_RBR:
            if (dlab) return static_cast<uint8_t>(g_uart0.divisor & 0xFFu);
            if (cdc) {
                uint8_t b = 0;
                if (ring_pop(g_uart0_rx, b)) ++g_uart0_rbr_reads;
                // Level-getriggerter RBR-IRQ: sind noch Bytes da + IRQ aktiv,
                // sofort erneut penden (laeuft auf Core1) -> naechstes Byte ohne
                // 1-ms-Wartezeit. Kette endet, wenn der Ring leer ist.
                if ((g_uart0.ier & 0x01u) && !ring_empty(g_uart0_rx)) {
                    ++g_uart0_rx_irq_pends;
                    irq_inject::pend(lpc_irq::UART0);
                } else if (ring_empty(g_uart0_rx)) {
                    g_uart0_rx_signaled = false;   // Ring leer -> fuer neue Daten neu scharf
                }
                return b;
            }
            if (g_uart0.hw && uart_is_readable(g_uart0.hw)) {
                uint8_t b = static_cast<uint8_t>(uart_getc(g_uart0.hw));
                ++g_uart0_rbr_reads;
                if ((g_uart0.ier & 0x01u) && uart_is_readable(g_uart0.hw))
                    irq_inject::pend(lpc_irq::UART0);   // noch Daten -> weiter draining
                else
                    g_uart0_rx_signaled = false;        // FIFO leer -> neu scharf
                return b;
            }
            return 0;
        case UART0_IER:
            if (dlab) return static_cast<uint8_t>((g_uart0.divisor >> 8) & 0xFFu);
            return g_uart0.ier;
        case UART0_IIR: {
            // Dynamische Interrupt-Identifikation (UM10398 Tab. 196), damit auch
            // ISRs funktionieren, die per IIR dispatchen (NXP-Beispielcode).
            // Prioritaet: RDA (0x4) vor THRE (0x2); Bit0=1: nichts pending.
            const uint8_t fifo = (g_uart0.fcr & 0x01u) ? 0xC0u : 0x00u;
            const bool rx = cdc ? !ring_empty(g_uart0_rx)
                                : (g_uart0.hw && uart_is_readable(g_uart0.hw));
            if ((g_uart0.ier & 0x01u) && rx) return static_cast<uint8_t>(fifo | 0x04u);
            if ((g_uart0.ier & 0x02u) && g_uart0.thre_int) {
                g_uart0.thre_int = false;           // IIR-Read quittiert THRE
                return static_cast<uint8_t>(fifo | 0x02u);
            }
            return static_cast<uint8_t>(fifo | 0x01u);
        }
        case UART0_LCR: return g_uart0.lcr;
        case UART0_SCR: return g_uart0.scr;
        case UART0_FDR: return g_uart0.fdr;
        case UART0_MCR: return g_uart0.mcr;
        case UART0_LSR: {
            uint8_t s = 0x60;   // THRE|TEMT: Sender stets bereit
            if (cdc) {
                if (!ring_empty(g_uart0_rx)) s |= 0x01u;   // DR: RX-Daten vom PC
            } else if (g_uart0.hw && uart_is_readable(g_uart0.hw)) {
                s |= 0x01u;
            }
            return s;
        }
        default: return 0;
    }
}

void __not_in_flash_func(uart0_write_reg)(uint32_t addr, uint8_t val) {
    bool dlab = (g_uart0.lcr & 0x80u) != 0;
    switch (addr) {
        case UART0_THR:
            if (dlab) {
                g_uart0.divisor = static_cast<uint16_t>(
                    (g_uart0.divisor & 0xFF00u) | val);
                uart0_ensure_hw();
            } else if (config::uart0_cdc_enabled()) {
                // Virtuell: Byte in den TX-Ring -> Core0 schiebt es nach CDC#2.
                ring_push(g_uart0_tx, val);
                ++g_uart0_tx_writes;
            } else if (g_uart0.hw) {
                uart_putc_raw(g_uart0.hw, static_cast<char>(val));
                ++g_uart0_tx_writes;
            }
            // THR ist im Modell sofort wieder leer -> THRE-Quelle neu setzen.
            if (!dlab) {
                g_uart0.thre_int = true;
                if (g_uart0.ier & 0x02u) irq_inject::pend(lpc_irq::UART0);
            }
            break;
        case UART0_IER:
            if (dlab) {
                g_uart0.divisor = static_cast<uint16_t>(
                    (g_uart0.divisor & 0x00FFu) |
                    (static_cast<uint16_t>(val) << 8));
                uart0_ensure_hw();
            } else {
                // 16550: Aktivieren von IER.THRE bei leerem THR loest sofort den
                // THRE-Interrupt aus. Treiber, die erst den Puffer fuellen und
                // dann IER.THRE setzen, haengen sonst (kein erster TX-IRQ).
                const bool thre_on = !(g_uart0.ier & 0x02u) && (val & 0x02u);
                g_uart0.ier = val;
                if (thre_on) {
                    g_uart0.thre_int = true;
                    irq_inject::pend(lpc_irq::UART0);
                }
            }
            break;
        case UART0_FCR: {
            g_uart0.fcr = val;
            // FCR Bit1 = RX-FIFO-Reset (UM10398): verwirft gepufferte Empfangs-
            // daten -> LSR.DR wird 0. sblib serial.begin() schreibt FCR=0x07 vor
            // der Drain-Schleife. Wir leeren nur den SOFTWARE-Ring (CDC-Pfad).
            // KEIN uart_getc-Drain der echten HW-FIFO hier: eine `while
            // (uart_is_readable) uart_getc`-Schleife auf einem (noch) im Reset
            // liegenden oder dauerhaft "readable" meldenden Block haengt endlos
            // (bei FT12 GENAU hier beobachtet: Core1 stand im FCR-Write auf
            // 0x40008008). Die HW-FIFO wird vom regulaeren RBR-Read geleert.
            if (val & 0x02u) {
                uint8_t tmp;
                while (ring_pop(g_uart0_rx, tmp)) { /* Ring leeren */ }
            }
            break;
        }
        case UART0_LCR: g_uart0.lcr = val; uart0_ensure_hw(); break;
        case UART0_MCR: g_uart0.mcr = val; break;
        case UART0_SCR: g_uart0.scr = val; break;
        case UART0_FDR: g_uart0.fdr = val; uart0_ensure_hw(); break;
        default: break;
    }
}

// =========================================================================
// CT16Bx / CT32Bx — Match-Timer mit Soft-Tick aus fast_time_us().
// Modelliert generische LPC1115-Timer-Hardware: Match (MCR/MR/EMR), PWM
// (PWMC) und Capture (CCR/CR0). Die Capture-Eingaenge und Match-/PWM-Ausgaenge
// koennen optional an echte RP2350-GPIOs gebrueckt werden — nutzbar fuer jede
// Capture-/PWM-Anwendung (Frequenz-/Pulsbreitenmessung, Servo-/Trigger-PWM,
// Software-Bus-Treiber wie KNX-Selfbus: Capture = Empfang, Match = Senden).
// =========================================================================
// Ein an die Match-PIO gegebener Puls, absolute Zeiten in ns (time_us_64-Basis).
struct TxPulse { uint64_t base, start, end; };   // base = Periodenbeginn

// Ereignis-Trace des Bus-Timers (CLI 'ct trace'): was der Gast wann sieht/schreibt.
struct CtTrace { uint32_t t; uint8_t type; uint8_t tm; uint16_t _r; uint32_t a, b; };
constexpr uint32_t CT_TRACE_N = 16;
CtTrace  g_ct_trace[CT_TRACE_N];
volatile uint32_t g_ct_trace_n = 0;      // Anzahl Eintraege
volatile int      g_ct_trace_irq = -1;   // IRQ-Nummer des aufgezeichneten Timers (-1 = aus)
volatile bool     g_ct_trace_wait_tx = false;   // erst ab dem ersten Sendepuls aufzeichnen
volatile bool     g_ct_trace_ring = false;      // Ringpuffer, eingefroren bei fehlendem ACK
volatile bool     g_ct_trace_frozen = false;
volatile uint32_t g_ct_post = 0;              // Nachlauf nach dem Ausloesen (Eintraege), dann einfrieren
uint32_t          g_ct_snap_addr = 0;           // LPC-RAM-Adresse, beim Einfrieren gesichert
uint8_t           g_ct_snap[192];
// Kompaktes Ereignis-Log (Ringmodus, ohne IR-Lesen): laeuft durch und friert
// CT_FL_N/4 Eintraege nach einem fehlenden ACK ein (Wiederholung noch sichtbar).
struct CtFl { uint16_t t; uint8_t type; uint8_t _r; uint16_t a, b; };
// Speicher: der gemeinsame CLI-Diagnosepuffer (pio capture / ct prof nicht
// gleichzeitig mit 'ct trace <n> ack' nutzen) - eigener RAM ist zu knapp.
constexpr uint32_t CT_FL_N = (sizeof g_diag_buf) / (sizeof(CtFl));
CtFl* const       g_fl = reinterpret_cast<CtFl*>(g_diag_buf);
volatile uint32_t g_fl_n = 0;
inline void __not_in_flash_func(ct_tr)(uint8_t irq, uint8_t type, uint32_t a, uint32_t b) {
    if (static_cast<int>(irq) != g_ct_trace_irq) return;
    if (g_ct_trace_wait_tx) { if (type != 16) return; g_ct_trace_wait_tx = false; }
    const uint32_t n = g_ct_trace_n;
    if (g_ct_trace_ring) {
        if (g_ct_trace_frozen) return;
        if (type == 6) return;   // IR-Lesen: haeufig und ohne Aussage
        if (type == 9) { a = b & 0xFFFFu; b >>= 16; }
        g_ct_trace_n = n + 1;
        const uint32_t k = g_fl_n;
        // Ring: die letzten CT_FL_N Ereignisse vor dem Einfrieren (fehlendes ACK am Telegrammende)
        g_fl[k % CT_FL_N] = { static_cast<uint16_t>(cyccnt() >> 7), type, 0, static_cast<uint16_t>(a), static_cast<uint16_t>(b) }; g_fl_n = k + 1;
        if (const uint32_t p = g_ct_post) { g_ct_post = p - 1; if (p == 1) g_ct_trace_frozen = true; }
        return;
    }
    if (n >= CT_TRACE_N) return;
    g_ct_trace[n] = { cyccnt(), type, 0, 0, a, b };
    g_ct_trace_n = n + 1;
}

struct CtModel {
    bool     enabled;
    uint32_t pre;
    uint32_t pc;
    uint32_t tc;
    uint32_t mr[4];
    uint32_t mcr;
    uint32_t ir;
    uint32_t ccr;          // Capture Control (CAP0RE/FE/I in Bits 0..2)
    uint32_t cr0;          // Capture-Wert 0 (read-only für Gast)
    uint32_t emr;          // External Match Register (EM0..3 + EMC0..3)
    uint32_t pwmc;         // PWM-Control: Bit m = MATm im PWM-Modus
    bool     is32;
    uint8_t  irq_num;
    uint64_t last_us;
    int8_t   cap_pin;      // RP2350-GPIO für CAP0-Eingang, -1 = keiner
    bool     cap_last;     // letzter gesampelter Pegel (Flankenerkennung)
    int8_t   mat_pin[4];   // RP2350-GPIO für MAT0..3-Ausgänge, -1 = keiner
    // PIO-Capture (opt-in, flankengenau): Handle der State-Machine, Zählrate
    // und Zustand zur Differenz-/Richtungsrekonstruktion.
    int      pio_handle;   // < 0 = Software-Capture (Fallback)
    float    pio_rate;     // PIO-Zählrate [Counts/s]
    uint32_t pio_prev;     // letzter Zählerstand
    bool     pio_have_prev;
    bool     pio_dir_rising; // nächste erwartete Flanke steigend? (Idle high → erst fallend)
    // PIO-Match (opt-in): Hardware-Puls-Erzeugung je PWM-Match-Kanal. Ein
    // Handle pro Kanal (m=0..3), -1 = Software-PWM (generischer Fallback).
    int      tx_handle[4]; // < 0 = Software-PWM für diesen Kanal
    int      tx_spare[4];  // geparkte Match-PIO (Pin an SIO zurueckgegeben), < 0 = keine
    float    tx_rate;      // PIO-Zählrate [Counts/s] (für alle Kanäle gleich)
    uint32_t dbg_pends;    // Diagnose: wie oft dieser Timer einen Match-IRQ pendete
    // Diagnose Match-PIO: an die PIO uebergebene Pulse bzw. verworfene Aufrufe
    // (0 = kein Reset-Kanal, 1 = MR>=Periode, 2 = Match schon vorbei, 3 = FIFO voll/kein SM).
    uint32_t dbg_tx_emit, dbg_tx_skip[4];
    // Zeitplan des Match-PIO-Pulses (absolute Zeit in ns, time_us_64-Basis).
    // Verspaetung (TC-Ticks) beim ersten MR-Schreiben nach einem Periodenreset
    // mit Interrupt - zeigt, wie lange Match-IRQ + Handler im Emulator brauchen.
    uint32_t lat_n, lat_max, lat_last; uint64_t lat_sum; bool lat_armed;
    // Aufteilung der Latenz: Erkennen des Matches (Modell) -> Injektion (PendSV)
    // -> MR0-Write im Gast-Handler. Zeitstempel in us (fast_time_us).
    uint64_t lat_t_pend, lat_t_inj;
    uint32_t cap_n, cap_overrun;      // Capture-Ereignisse / davon CR0 ueberschrieben, bevor IR gelesen
    uint64_t hdl_t0; uint32_t hdl_n, hdl_max; uint64_t hdl_sum;
    uint32_t hdl_c0[4]; uint64_t hdl_cyc[4];   // Diagnose: Takte gesamt/Trap/Alarm/Shim je Handlerlauf   // Laufzeit des Gast-Handlers [us]
    uint32_t hdl_ep0; uint64_t hdl_traps; uint32_t hdl_traps_max;   // MMIO-Traps je Handlerlauf
    uint64_t lat_sum_det, lat_sum_inj, lat_sum_hdl;
    uint32_t lat_max_det, lat_max_inj, lat_max_hdl;
    uint64_t adv_now_us;   // time_us_64 des letzten ct_advance (Schnellpfad)
    uint64_t quiet_until_us;   // bis dahin kein Timer-Ereignis (0 = unbekannt)
    uint32_t ir_unseen;        // Match-Flags, gesetzt nach dem letzten IR-Lesen
    uint32_t mr_fresh;         // MRm seit dem letzten IR-Lesen neu geschrieben
    uint32_t ir_fresh;         // ... und danach getroffen (Ereignis der neuen Periode)
    uint32_t quiet_hz;         // Takt, fuer den quiet_until_us gilt
    uint32_t adv_epoch;    // Trap-Epoche des letzten Fortschreibens aus ct_read/ct_write
    TxPulse  txq[4][2];      // an die Match-PIO gegebene Pulse (laufend, wartend)
    // Capture-Queue (KNX-Empfang mit langsamem Gast-Handler): Flanken, die
    // eintreffen, solange der Handler dieses Timers laeuft oder das vorige
    // Capture noch nicht gesehen wurde, werden mit Zeitstempel zurueckgehalten
    // und einzeln nachgeliefert (CR0 = TC zum Flankenzeitpunkt). Match-
    // Interrupts, die zeitlich NACH einer zurueckgehaltenen Flanke liegen,
    // werden ebenfalls zurueckgehalten, damit der Gast die Ereignisse in der
    // echten Reihenfolge sieht (Bit-Flanke vor Byte-Timeout).
    // TC-Latenzausgleich: Zeitpunkt des letzten TC-Lesens im laufenden Handler.
    uint64_t tc_rd_us; bool tc_rd_valid; uint32_t tc_comp_n, tc_comp_last;
    static constexpr uint8_t CAPQ = 16;
    uint64_t capq[CAPQ];       // Flankenzeitpunkte [us], aeltester zuerst
    uint8_t  capq_n;
    uint8_t  capq_peak;        // Diagnose: groesste Tiefe
    uint32_t capq_queued, capq_drop, capq_flush, capq_tx;
    // Zeitpunkt (fast_time_us), zu dem zuletzt ein Capture nach CR0 zugestellt
    // wurde. Bis CAP_VIEW_US danach liest der Gast den CAP0-Pin per GPIODATA
    // als Pegel NACH dieser Flanke (s. ct_cap_pin_view).
    uint64_t cap_deliv_us;
    // Verlauf der Zaehler-Konfiguration (TC/TCR/PR/MCR/MR-Schreibzugriffe): CR0
    // einer verzoegert zugestellten Flanke wird mit der Konfiguration ZUM
    // Flankenzeitpunkt berechnet. Frueher galt die aktuelle - hatte der Handler
    // inzwischen TC zurueckgesetzt oder MR2/MCR geaendert, lag CR0 daneben und
    // die sblib setzte Bytes falsch zusammen (kein LL_ACK).
    // Diagnose "fehlendes ACK": fremdes langes Telegramm ohne eigenen Sendepuls danach.
    uint64_t ma_last;      // letzte fallende Flanke (us)
    uint16_t ma_falls;     // fallende Flanken im laufenden Telegramm
    bool     ma_tx_frame;  // waehrend des laufenden Telegramms Sendepuls geplant
    bool     ma_tx_after;  // seit Telegrammende Sendepuls geplant
    bool     ma_check;     // vorheriges Telegramm war lang + fremd -> ACK erwartet
    uint32_t ma_missing, ma_frames;
    uint32_t ir_deferred;      // zurueckgehaltene Match-Flags (Bit 0..3)
    uint32_t def_drop;         // verworfen, weil der Handler TC/MRm vorher neu setzte
    uint64_t def_t;            // Zeitpunkt des fruehesten zurueckgehaltenen Matches
    uint32_t def_n;            // Diagnose: Anzahl zurueckgehaltener Matches
    uint8_t  txn[4];
    TxPulse  echo_last[4];   // zuletzt beendeter Puls (Echo-Zuordnung)
    // Startbit-Entscheidung (s. ct_tx_startbit_assist): fremde Flanke vor dem
    // eigenen Telegrammbeginn. tx_hold: Startpuls zurueckgezogen, bis der Gast
    // CR0 gelesen und seinen Handler beendet hat. cr0_keep: CR0 der fremden
    // Flanke nicht vom eigenen Echo ueberschreiben lassen, bis der Gast es liest.
    uint8_t  tx_hold;
    bool     cr0_keep;
    uint64_t tx_hold_us, keep_us;
    uint32_t sb_hold_n, sb_pull_n, db_hold_n, retro_n;
};
CtModel g_ct[4];

// Diagnose des Bus-Timers (nur einer pro Board; alle CT-Modelle zaehlen hierhin).
struct CtDiag {
    uint32_t lat_hist[8];      // IRQ->MR0-Write: <50, <60, <70, <80, <90, <100, <120, >=120 Ticks
    uint32_t tx_late_n, tx_late_max_ns;   // Pulse, deren geplanter Beginn beim Planen schon vorbei war
    uint32_t noack_n;          // langes Telegramm, danach > 2,5 ms kein Zeichen (kein ACK auf dem Bus)
};
CtDiag g_ctd;

// Diagnose fuer den ct_advance-Hang: wie oft der Underflow-Schutz (last_us>now)
// gegriffen hat + groesster je berechneter Tick-Wert. Via 'uart status'/CLI
// sichtbar. underflow_guards>0 beweist eine time_us_64-Diskontinuitaet (z. B.
// nach Gast-PLL-Reconfig) als Ursache des fruatlichen Endlos-Loops.
uint32_t g_ct_underflow_guards = 0;
uint64_t g_ct_max_ticks        = 0;

// EMR-External-Match: EM0..3 = Bits 0..3, EMC0..3 = je 2 Bit ab Bit 4.
// EMC: 0=nichts, 1=Pin löschen(0), 2=Pin setzen(1), 3=Pin toggeln.
void __not_in_flash_func(ct_apply_external_match)(CtModel& c, int m) {
    uint32_t emc = (c.emr >> (4u + 2u * static_cast<uint32_t>(m))) & 0x3u;
    if (emc == 0) return;
    uint32_t bit = 1u << m;
    bool level;
    switch (emc) {
        case 1:  c.emr &= ~bit; level = false; break;   // clear
        case 2:  c.emr |=  bit; level = true;  break;   // set
        default: c.emr ^=  bit; level = (c.emr & bit) != 0; break; // toggle
    }
    if (c.mat_pin[m] >= 0)
        gpio_put(static_cast<uint>(c.mat_pin[m]), level);
}

// PWM-Ausgang: Ist MATm im PWM-Modus (PWMC-Bit m), folgt der MATm-Pin dem
// PWM-Pegel: low solange TC < MRm, high sobald TC >= MRm; bei MRm==0 dauerhaft
// high (LPC-Spezialfall). Der Pegel wird zugleich im EMR-EM-Bit gespiegelt,
// damit getMatchChannelLevel() korrekt liest. Generischer Software-Pfad —
// greift fuer alle Kanaele, die NICHT von einer Match-PIO getrieben werden.
void __not_in_flash_func(ct_update_pwm)(CtModel& c) {
    // Match-PIO zustaendig (tmatch_pio + Periodenmodell mit Reset-Kanal): auch
    // vor ihrer (lazy) Belegung den Pin nicht per Software treiben - sonst gab
    // es vor dem ersten Puls einen kurzen High-Glitch (TC >= MRm), den z. B. die
    // sblib als fremdes Startbit sah und ihr erstes Telegramm darauf synchronisierte.
    const bool pio_model = config::tmatch_pio() &&
        ((c.mcr & ((1u << 1) | (1u << 4) | (1u << 7) | (1u << 10))) != 0u);
    for (int m = 0; m < 4; ++m) {
        if (!(c.pwmc & (1u << m))) continue;
        // Match-PIO besitzt diesen Pin: kein Software-Bit-Bang (Doppeltreiben).
        if (c.tx_handle[m] >= 0 || (pio_model && c.mat_pin[m] >= 0)) continue;
        bool level = (c.mr[m] == 0u) ? true : (c.tc >= c.mr[m]);
        uint32_t bit = 1u << m;
        bool cur = (c.emr & bit) != 0;
        if (level != cur) {
            if (level) c.emr |= bit; else c.emr &= ~bit;
            if (c.mat_pin[m] >= 0)
                gpio_put(static_cast<uint>(c.mat_pin[m]), level);
        }
    }
}

// Match-PIO-Puls (opt-in, je PWM-Kanal): Beim Schreiben des PWM-Match-Registers
// berechnet die CPU die Counts bis zur steigenden Flanke (MRm - TC) und die
// Pulsbreite bis zum Timer-Reset (Reset-MR - MRm) und stellt den Puls in die
// PIO-FIFO; die Flanken erzeugt danach die PIO hardware-getaktet.
//
// Sicherer Fallback: Eine PIO-State-Machine wird nur belegt, wenn ein gueltiges
// PWM-Periodenmodell existiert (ein Match-Kanal mit RESET als Periode und
// MRm < Periode). Fehlt das Modell, wird der Pin an den generischen
// Software-PWM-Pfad zurueckgegeben — andere Programme funktionieren so
// unveraendert, auch ohne Selfbus-typisches Puls-Schema.
// Periode des Zaehlers in Ticks: kleinster MR mit Reset-Bit + 1, sonst voller Umlauf.
uint64_t __not_in_flash_func(ct_period)(const CtModel& c) {
    const uint64_t mask = c.is32 ? 0xFFFF'FFFFull : 0xFFFFull;
    uint64_t period = mask + 1u;
    for (int m = 0; m < 4; ++m)
        if (((c.mcr >> (m * 3)) & 0x2u) && (static_cast<uint64_t>(c.mr[m]) + 1u) < period)
            period = static_cast<uint64_t>(c.mr[m]) + 1u;
    return period;
}

// TC-Wert zum (vergangenen) Zeitpunkt t_us - Grundlage fuer CR0. Rechnet vom
// aktuellen Modellstand (c.tc gilt ab c.last_us) zurueck, inklusive Periodenresets.
uint32_t __not_in_flash_func(ct_tc_at)(const CtModel& c, uint64_t t_us) {
    if (t_us >= c.last_us) return c.tc;
    if (!c.enabled) return c.tc;
    const uint64_t hz    = g_current_hz ? static_cast<uint64_t>(g_current_hz) : 1u;
    const uint64_t back  = (c.last_us - t_us) * hz / (1'000'000ull * (static_cast<uint64_t>(c.pre) + 1u));
    const uint64_t period = ct_period(c);
    const uint64_t tc    = c.tc % period;
    return static_cast<uint32_t>((tc + period - (back % period)) % period);
}

// Match-/PWM-Puls per PIO planen (tmatch_pio). Der LPC-PWM-Ausgang ist high von
// TC == MRm bis zum Periodenende (Reset-Match): Breite = MRreset + 1 - MRm Ticks.
// Neu geplant wird bei jeder Aenderung von MR/MCR/TC/TCR/PR/PWMC und laufend aus
// ct_advance (reine Hardware-PWM wiederholt sich jede Periode).
//
// Je Kanal fuehrt txq[] die an die PIO gegebenen Pulse (hoechstens zwei: ein
// laufender und ein wartender). Ein Puls gehoert ueber `base` (Periodenbeginn)
// zu genau einer Timer-Periode. Aendert die Firmware MRm/MRreset derselben
// Periode nachtraeglich (sblib: erst MR0, dann MR2 - oder umgekehrt), wird der
// Plan ohne Pegelsprung neu aufgebaut: ein schon laufender Puls bleibt high und
// endet zum neuen Zeitpunkt, ein wartender wird ersetzt. Frueher wurde dabei der
// laufende Puls abgeschnitten bzw. endete mit dem alten Periodenende (Pulse von
// 400 us statt 35 us).
namespace {
// PIO-Taktkosten (match_pulse): Flanke nach X+6 Counts, Pulsbreite Y+2; ein
// Neuaufbau mit laufendem Puls haelt den Pegel und faellt nach Y+8 Counts.
// Zaehlrate 1 MHz (tx_setup) -> 1 Count = 1000 ns; 32 Bit reicht (< 4 s).
int64_t __not_in_flash_func(tx_counts)(const CtModel& c, uint64_t ns) {
    if (c.tx_rate > 999'999.0f && c.tx_rate < 1'000'001.0f && ns < 0xFFFF'FFFFull)
        return static_cast<int64_t>((static_cast<uint32_t>(ns) + 500u) / 1000u);
    return static_cast<int64_t>(static_cast<float>(ns) * (c.tx_rate / 1e9f) + 0.5f);
}

bool __not_in_flash_func(tx_emit_rel)(CtModel& c, int m, uint64_t ref, const TxPulse& p) {
    const uint64_t start = (p.start > ref) ? p.start : ref;   // verspaetet: sofort
    if (p.start < ref) {
        const uint64_t late = ref - p.start;
        ++g_ctd.tx_late_n;
        if (late > g_ctd.tx_late_max_ns) g_ctd.tx_late_max_ns = static_cast<uint32_t>(late < 0xFFFF'FFFFull ? late : 0xFFFF'FFFFull);
    }
    if (p.end <= start) { ++c.dbg_tx_skip[2]; return false; }
    const int64_t d = tx_counts(c, start - ref) - 6;
    const int64_t w = tx_counts(c, p.end - start) - 2;
    if (!pio_glue::tx_emit(c.tx_handle[m], static_cast<uint32_t>(d > 0 ? d : 0),
                           static_cast<uint32_t>(w > 0 ? w : 0))) { ++c.dbg_tx_skip[3]; return false; }
    ++c.dbg_tx_emit;
    c.ma_tx_frame = true; c.ma_tx_after = true;
    ct_tr(c.irq_num, 16, static_cast<uint32_t>(p.start / 1000u), static_cast<uint32_t>(p.end / 1000u));
    return true;
}

// Plan txq[m] vollstaendig neu an die PIO geben (Pegel bleibt erhalten).
void __not_in_flash_func(tx_rebuild)(CtModel& c, int m, uint64_t now_ns) {
    const int h = c.tx_handle[m];
    // Mit 8 us Reserve: die PIO kann die Flanke schon knapp vor dem geplanten
    // Zeitpunkt ausgegeben haben - ein Neuaufbau als "wartend" schnitte den Puls.
    bool running = c.txn[m] && c.txq[m][0].start <= now_ns + 8000u;
    // Endet der laufende Puls ohnehin gleich, sein Ende abwarten: ein Anhalten der
    // SM kurz vor der fallenden Flanke liesse ihn sonst bis zu 8 us zu lang stehen.
    if (running && c.txq[m][0].end <= now_ns + 9000u) {
        while (fast_time_us() * 1000u < c.txq[m][0].end) { }
        now_ns = fast_time_us() * 1000u;
        c.echo_last[m] = c.txq[m][0];
        c.txq[m][0] = c.txq[m][1]; --c.txn[m];
        running = false;
    }
    pio_glue::tx_rebuild_begin(h, running);
    uint64_t ref = now_ns;
    uint8_t n = 0;
    for (uint8_t i = 0; i < c.txn[m]; ++i) {
        const TxPulse& p = c.txq[m][i];
        bool ok;
        if (i == 0 && running) {
            const int64_t w = tx_counts(c, p.end > now_ns ? p.end - now_ns : 0) - 8;
            ok = pio_glue::tx_emit(h, 0u, static_cast<uint32_t>(w > 0 ? w : 0));
        } else {
            ok = tx_emit_rel(c, m, ref, p);
        }
        if (!ok) break;
        c.txq[m][n++] = p;
        ref = p.end;
    }
    c.txn[m] = n;
    pio_glue::tx_rebuild_end(h);
}
} // namespace

// Match-PIO parken: Pin (low) an SIO/Software-PWM zurueck, SM bleibt fuer die
// naechste Nutzung reserviert (tx_setup waere im Trap zu teuer).
void __not_in_flash_func(ct_tx_park)(CtModel& c, int m) {
    pio_glue::tx_park(c.tx_handle[m]);
    c.tx_spare[m]  = c.tx_handle[m];
    c.tx_handle[m] = -1;
    c.txn[m] = 0;
}

void __not_in_flash_func(ct_tx_schedule)(CtModel& c, int m) {
    if (m < 0 || m > 3 || c.mat_pin[m] < 0) return;
    if (c.tx_hold & (1u << m)) {   // Startpuls zurueckgezogen: Gast entscheidet noch
        if (fast_time_us() - c.tx_hold_us < 2000u) return;
        c.tx_hold &= static_cast<uint8_t>(~(1u << m));
    }
    const bool pwm = config::tmatch_pio() && (c.pwmc & (1u << static_cast<uint32_t>(m)));

    uint32_t reset_ch = 4;
    for (int r = 0; r < 4; ++r)
        if ((c.mcr >> (r * 3)) & 0x2u) { reset_ch = static_cast<uint32_t>(r); break; }

    // Ohne Reset-Kanal kein Periodenmodell -> Pin an die Software-PWM zurueck.
    // sblib schreibt MCR in zwei Schritten (erst 0, dann Reset|Int): ein kurz
    // fehlender Reset-Kanal ist nur ein Zwischenzustand. Laufende/geplante Pulse
    // dann unveraendert lassen - Parken zoege den Pin mitten im Puls auf low.
    if (pwm && reset_ch > 3) {
        ++c.dbg_tx_skip[0];
        if (c.txn[m]) return;
        if (c.tx_handle[m] >= 0) ct_tx_park(c, m);
        return;
    }
    if (!pwm && c.tx_handle[m] < 0) return;
    // Schnell raus: nichts geplant und MRm liegt ausserhalb der Periode.
    if (pwm && !c.txn[m] && reset_ch <= 3) {
        const uint32_t mask32 = c.is32 ? 0xFFFF'FFFFu : 0xFFFFu;
        if ((c.mr[m] & mask32) > (c.mr[reset_ch] & mask32)) { ++c.dbg_tx_skip[1]; return; }
    }

    const uint64_t now_ns = fast_time_us() * 1000u;
    while (c.txn[m] && c.txq[m][0].end <= now_ns) {            // vorbei
        c.echo_last[m] = c.txq[m][0];
        c.txq[m][0] = c.txq[m][1]; --c.txn[m];
    }

    // Gewuenschter Puls dieser (oder, falls vorbei, der naechsten) Periode.
    // ns je Tick einmal berechnen, danach nur Multiplikationen (64-Bit-Division
    // und double laufen auf dem M33 in Software).
    bool want = false;
    TxPulse p{};
    if (pwm && c.enabled) {
        const uint32_t mask   = c.is32 ? 0xFFFF'FFFFu : 0xFFFFu;
        const uint64_t period = static_cast<uint64_t>(c.mr[reset_ch] & mask) + 1u;
        const uint64_t mr_pwm = c.mr[m] & mask;
        if (mr_pwm < period) {
            const uint32_t hz   = g_current_hz ? g_current_hz : 1u;
            const uint64_t nspt = (1'000'000'000ull * (static_cast<uint64_t>(c.pre) + 1u)) / hz;
            const uint32_t tcp  = (period <= 0xFFFF'FFFFull) ? (c.tc % static_cast<uint32_t>(period)) : c.tc;
            // Latenzausgleich: Puls fest um tmatch_delay verzoegert ausgeben
            // (Reserve fuer den im Emulator verspaeteten Gast-Handler).
            const uint64_t dly = static_cast<uint64_t>(config::tmatch_delay_us()) * 1000u;
            p.base  = c.last_us * 1000u - tcp * nspt + dly;
            p.start = p.base + mr_pwm * nspt;
            p.end   = p.base + period * nspt;
            if (p.end <= now_ns) { p.base += period * nspt; p.start += period * nspt; p.end += period * nspt; }
            want = true;
        } else {
            ++c.dbg_tx_skip[1];
        }
    }

    auto near = [](uint64_t a, uint64_t b) { return (a > b ? a - b : b - a) < 1000u; };
    int same = -1;                                               // Puls derselben Periode
    if (want)
        for (int i = 0; i < c.txn[m]; ++i)
            if (near(c.txq[m][i].base, p.base)) { same = i; break; }

    if (same >= 0) {
        const TxPulse& q = c.txq[m][same];
        if (near(q.start, p.start) && near(q.end, p.end)) return;   // unveraendert
        if (q.start <= now_ns) p.start = q.start;                    // laeuft schon: nur Ende anpassen
        c.txq[m][same] = p;
        c.txn[m] = static_cast<uint8_t>(same + 1);                   // spaetere Perioden verwerfen
        tx_rebuild(c, m, now_ns);
        return;
    }
    if (!want) {
        // Kein Puls mehr gewuenscht: wartende (noch nicht begonnene) Pulse verwerfen.
        uint8_t keep = 0;
        while (keep < c.txn[m] && c.txq[m][keep].start <= now_ns) ++keep;
        if (keep != c.txn[m]) { c.txn[m] = keep; tx_rebuild(c, m, now_ns); }
        return;
    }

    // Lazy-Allokation der State-Machine.
    if (c.tx_handle[m] < 0 && c.tx_spare[m] >= 0) {          // geparkte SM wieder uebernehmen
        pio_glue::tx_unpark(c.tx_spare[m]);
        c.tx_handle[m] = c.tx_spare[m];
        c.tx_spare[m]  = -1;
        c.txn[m] = 0;
    }
    if (c.tx_handle[m] < 0) {
        float rate = 0.0f;
        int h = pio_glue::tx_setup(static_cast<uint8_t>(c.mat_pin[m]), rate);
        if (h < 0 || rate <= 0.0f) { ++c.dbg_tx_skip[3]; return; }
        c.tx_handle[m] = h; c.tx_rate = rate;
        c.txn[m] = 0;
    }

    // Neue Periode: hinter den letzten Puls haengen (bzw. ab jetzt).
    if (c.txn[m] >= 2) { ++c.dbg_tx_skip[3]; return; }
    const uint64_t ref = c.txn[m] ? c.txq[m][c.txn[m] - 1].end : now_ns;
    if (p.end <= ref) { ++c.dbg_tx_skip[2]; return; }
    if (p.start < ref) {   // verspaetet: Puls beginnt sofort
        const uint64_t late = ref - p.start;
        ++g_ctd.tx_late_n;
        if (late > g_ctd.tx_late_max_ns) g_ctd.tx_late_max_ns = static_cast<uint32_t>(late < 0xFFFF'FFFFull ? late : 0xFFFF'FFFFull);
        p.start = ref;
    }
    if (tx_emit_rel(c, m, ref, p)) c.txq[m][c.txn[m]++] = p;
}

void __not_in_flash_func(ct_tx_schedule_all)(CtModel& c) {
    for (int m = 0; m < 4; ++m)
        if ((c.pwmc & (1u << static_cast<uint32_t>(m))) || c.tx_handle[m] >= 0) {
            ct_tx_schedule(c, m);
        }
}

// Fremde fallende Flanke kurz vor dem eigenen Telegrammbeginn (Arbitrierung:
// zwei Geraete antworten gleichzeitig). Die sblib vergleicht im Startbit-
// Interrupt CR0 mit ihrem PWM-Match: liegt die fremde Flanke mehr als
// STARTBIT_OFFSET_MIN (30 us) davor, zieht sie zurueck und empfaengt; sonst
// synchronisiert sie sich (Puls sofort, Ende = Flanke + 35 us). Am LPC laeuft
// das ~5 us nach der Flanke - im Emulator erst nach ~60 us, und der in der PIO
// geplante Startpuls (dazu um tmatch_delay verschoben) ging vorher hinaus:
// 40-70 us versetzt zum anderen Sender, die Arbitrierung scheiterte, und das
// eigene Echo ueberschrieb CR0, sodass der Gast das ganze Telegramm sendete.
// Hier wird die Entscheidung des Gasts zeitgerecht vorweggenommen:
//   - Abstand > 30 us: Startpuls zurueckziehen, bis der Gast entschieden hat
//     (er setzt MR auf 0xFFFF; sonst wird der Puls danach verspaetet geplant).
//   - Abstand <= 30 us: Puls sofort beginnen; der Gast setzt danach nur das Ende.
// In beiden Faellen behaelt CR0 die fremde Flanke, bis der Gast sie liest.
namespace {
constexpr uint64_t SB_OFFSET_NS = 30'500u;     // sblib STARTBIT_OFFSET_MIN + 1/2 Tick
constexpr uint64_t SB_FRAME_GAP_NS = 2'000'000u;   // kein eigener Puls davor: Telegrammbeginn
}

void __not_in_flash_func(ct_tx_startbit_assist)(CtModel& c, uint64_t t_e) {
    if (!config::tmatch_pio() || !config::sblib_bus()) return;
    const uint64_t now_us = fast_time_us();
    const uint64_t now_ns = now_us * 1000u;
    const uint64_t te_ns  = t_e * 1000u;
    const uint64_t dly_ns = static_cast<uint64_t>(config::tmatch_delay_us()) * 1000u;
    // Kurzer Stoerpuls (schon wieder high): den filtert die sblib selbst aus.
    const bool spike = c.cap_pin >= 0 && gpio_get(static_cast<uint>(c.cap_pin)) && now_us < t_e + 30u;
    for (int m = 0; m < 4; ++m) {
        if (c.tx_handle[m] < 0) continue;
        while (c.txn[m] && c.txq[m][0].end <= now_ns) {          // vorbei
            c.echo_last[m] = c.txq[m][0];
            c.txq[m][0] = c.txq[m][1]; --c.txn[m];
        }
        const uint64_t rise = c.echo_last[m].end;                 // letzte eigene steigende Flanke
        const TxPulse* p = c.txn[m] ? &c.txq[m][0] : nullptr;
        if (p && p->start <= now_ns + 3000u) continue;            // beginnt schon
        uint32_t kind;                                            // 1 Startbit zurueck, 2 Startbit sync, 3 Datenbit
        uint64_t off = 0;
        if (rise && (p ? rise + SB_FRAME_GAP_NS > p->start : now_ns < rise + 1'000'000u)) {
            // Im Telegramm: fremde Flanke in der High-Phase, mehr als 3 us nach der
            // eigenen steigenden Flanke (REFLECTION_IGNORE_DELAY) und mehr als 7 us vor
            // dem naechsten eigenen Puls (BIT_OFFSET_MIN) bzw., ist noch keiner geplant
            // (der Gast plant ihn erst ~60 us nach dem Match), innerhalb von 62 us
            // (BIT_WAIT_TIME - BIT_OFFSET_MIN). Die sblib bricht dann ab bzw. empfaengt -
            // am LPC ~5 us nach der Flanke, im Emulator erst nach ~60 us, wenn der
            // naechste Puls schon am Pin ist (Pulse von 400-600 us). Planung sperren,
            // bis der Gast die Flanke gelesen hat; sendet er weiter, folgt der Puls danach.
            if (te_ns <= rise + 3000u) continue;
            if (p ? te_ns + 7000u >= p->start : te_ns >= rise + 62'000u) continue;
            kind = 3;
        } else {
            if (!p || te_ns + dly_ns >= p->start) continue;      // Flanke nach unserem Startbit (Gast-Zeit)
            off = p->start - dly_ns - te_ns;                      // Abstand in Gast-Zeit
            kind = off > SB_OFFSET_NS ? 1u : 2u;
        }
        if (spike) continue;
        c.cr0_keep = true; c.keep_us = now_us;
        if (kind == 2) {
            // sblib synchronisiert: Puls sofort, Ende = fremde Flanke + 35 us
            // (MR = CR0 + BIT_PULSE_TIME - 1). Ihre spaeten MR-Writes den Plan nicht
            // mehr aendern lassen (tx_hold bis CR0 gelesen und Handler zurueck).
            TxPulse q = *p;
            q.start = now_ns;
            q.end = te_ns + 35'000u > now_ns + 2000u ? te_ns + 35'000u : now_ns + 2000u;
            c.tx_hold |= static_cast<uint8_t>(1u << m); c.tx_hold_us = now_us;
            pio_glue::tx_rebuild_begin(c.tx_handle[m], false);
            const bool ok = tx_emit_rel(c, m, now_ns, q);
            pio_glue::tx_rebuild_end(c.tx_handle[m]);
            c.txq[m][0] = q;
            c.txn[m] = ok ? 1 : 0;
            ++c.sb_pull_n;
        } else {
            if (p) {
                c.txn[m] = 0;
                pio_glue::tx_rebuild_begin(c.tx_handle[m], false);
                pio_glue::tx_rebuild_end(c.tx_handle[m]);
            }
            c.tx_hold |= static_cast<uint8_t>(1u << m); c.tx_hold_us = now_us;
            if (kind == 1) ++c.sb_hold_n; else ++c.db_hold_n;
        }
        ct_tr(c.irq_num, 20, static_cast<uint32_t>(off / 1000u), kind);
    }
}

uint32_t __not_in_flash_func(ct_idx_for)(uint32_t addr) {
    if (addr >= CT16B0_BASE && addr < CT16B0_BASE + CT_BLOCK_SIZE) return 0;
    if (addr >= CT16B1_BASE && addr < CT16B1_BASE + CT_BLOCK_SIZE) return 1;
    if (addr >= CT32B0_BASE && addr < CT32B0_BASE + CT_BLOCK_SIZE) return 2;
    if (addr >= CT32B1_BASE && addr < CT32B1_BASE + CT_BLOCK_SIZE) return 3;
    return 0xFFFFFFFFu;
}
uint32_t __not_in_flash_func(ct_base_for)(uint32_t i) {
    // switch statt const-Tabelle: die laege im XIP-Flash (Cache-Miss im Trap).
    switch (i) { case 0: return CT16B0_BASE; case 1: return CT16B1_BASE; case 2: return CT32B0_BASE; default: return CT32B1_BASE; }
}

// Treibt den CT-Timer um die seit dem letzten Aufruf verstrichene Zeit weiter.
//
// ANALYTISCH (O(4 Kanaele), KEINE Schleife ueber die Tick-Zahl). Grund: die
// fruehere tick-fuer-tick-Schleife war INSTABIL, sobald die Schleifen-Rechenzeit
// die simulierte Zeit erreichte: jeder Aufruf verrichtete mehr Arbeit -> der
// naechste Aufruf sah mehr verstrichene Zeit -> noch mehr Arbeit ... bis der
// SysTick-Shim praktisch nur noch in ct_advance stand (FT12-KNX-Timer CT16B1
// mit Prescaler 0 = 48000 Iterationen/ms -> Runaway, Gast verhungert). Die
// analytische Form berechnet Treffer/Endstand direkt und ist unabhaengig von dt
// immer billig.
void __not_in_flash_func(ct_advance)(CtModel& c) {
    if (!c.enabled) { c.last_us = fast_time_us(); ct_update_pwm(c); return; }
    uint64_t now = fast_time_us();
    // Schneller Pfad: seit dem letzten Aufruf keine volle us vergangen (z. B. die
    // 4 Byte-Zugriffe eines 32-Bit-Registers) -> nichts zu tun.
    if (now == c.adv_now_us) return;
    c.adv_now_us = now;
    // Ereignisfreies Intervall (1 Tick = 1 us, s. u.): bis zum naechsten Match,
    // Reset oder Ueberlauf aendert sich nur TC - der volle Durchlauf kostete je
    // Trap ~450 Takte (sblib-Sendehandler: 5 Timer-Traps je Bit).
    if (now < c.quiet_until_us && c.quiet_hz == g_current_hz) {
        c.tc += static_cast<uint32_t>(now - c.last_us);
        c.last_us = now;
        return;
    }
    // Underflow-Schutz: last_us>now (Zeit-Diskontinuitaet) -> als Glitch resyncen.
    if (c.last_us > now) { c.last_us = now; ++g_ct_underflow_guards; ct_update_pwm(c); return; }
    uint64_t dt    = now - c.last_us;
    uint64_t hz    = g_current_hz ? static_cast<uint64_t>(g_current_hz) : 1u;
    uint64_t denom = 1'000'000ull * static_cast<uint64_t>(c.pre + 1u);
    // Haeufigster Fall (KNX: 48 MHz, PR=47): 1 Tick = 1 us -> ohne 64-Bit-Division.
    uint64_t ticks = (hz == denom) ? dt : (dt * hz) / denom;
    // last_us NUR um die konsumierte (ganzzahlige) Tick-Zeit vorstellen, damit
    // die Sub-Tick-Restzeit erhalten bleibt (sonst bei schnellem Pollen mit
    // grossem Prescaler kein Fortschritt). Bei ticks==0 last_us unveraendert.
    if (!ticks) { ct_update_pwm(c); return; }
    const uint64_t t_base = c.last_us;   // Zeitpunkt von tc0 (fuer Match-Zeitpunkte)
    c.last_us += (hz == denom) ? ticks : (ticks * denom) / hz;
    if (ticks > g_ct_max_ticks) g_ct_max_ticks = ticks;   // Diagnose

    const uint64_t mask = c.is32 ? 0xFFFF'FFFFull : 0xFFFFull;
    const uint32_t tc0  = c.tc & static_cast<uint32_t>(mask);

    // Effektive Zaehlperiode: kleinster MR mit MCR-Reset-Bit (Bit1) bestimmt den
    // Umlauf (Zaehler laeuft 0..MR, dann Reset). Ohne Reset = voller Umlauf.
    uint64_t period = mask + 1u;
    for (int m = 0; m < 4; ++m) {
        if (((c.mcr >> (m * 3)) & 0x2u) &&
            (static_cast<uint64_t>(c.mr[m]) + 1u) < period)
            period = static_cast<uint64_t>(c.mr[m]) + 1u;
    }

    // Rechenweg: 32 Bit, wenn Periode und Tick-Zahl hineinpassen (16-Bit-Timer
    // immer) - 64-Bit-Division/Modulo laeuft auf dem M33 in Software und war der
    // groesste Kostenpunkt je Trap. Sonst (32-Bit-Timer ohne Reset) 64 Bit.
    const bool fast = (period <= 0xFFFF'FFFFull) && (ticks <= 0xFFFF'FFFFull);
    auto hits = [&](uint32_t m, uint64_t& k0_out, uint64_t& fires_out) -> bool {
        if (c.mr[m] >= period) return false;          // TC erreicht MRm nie (wie am LPC)
        if (fast) {
            const uint32_t p32 = static_cast<uint32_t>(period), t32 = static_cast<uint32_t>(ticks);
            const uint32_t mr  = c.mr[m];
            const uint32_t tcm = tc0 % p32;
            uint32_t k0 = (mr >= tcm) ? (mr - tcm) : (mr + (p32 - tcm));
            if (k0 == 0) k0 = p32;                     // Treffer erst nach vollem Umlauf
            if (k0 > t32) return false;
            k0_out = k0; fires_out = 1u + (t32 - k0) / p32;
            return true;
        }
        const uint64_t mr = c.mr[m];
        uint64_t k0 = (mr + period - tc0 % period) % period;
        if (k0 == 0) k0 = period;
        if (k0 > ticks) return false;
        k0_out = k0; fires_out = 1u + (ticks - k0) / period;
        return true;
    };

    // Stop-on-Match (MCR Bit2): der erste erreichte Stop-Match haelt den Zaehler
    // an. Fruehesten Stop-Zeitpunkt suchen und die betrachtete Tick-Zahl kappen.
    bool stopped = false;
    for (uint32_t m = 0; m < 4; ++m) {
        if (!((c.mcr >> (m * 3)) & 0x4u)) continue;
        uint64_t k0, fires;
        if (hits(m, k0, fires)) { ticks = k0; stopped = true; }
    }

    // Jeden Match-Kanal analytisch abarbeiten: Anzahl Treffer in 'ticks' Schritten.
    for (uint32_t m = 0; m < 4; ++m) {
        const uint32_t mcr = (c.mcr >> (m * 3)) & 0x7u;
        const uint32_t emc = (c.emr >> (4u + 2u * m)) & 0x3u;
        if (!(mcr & 0x1u) && !emc) continue;      // weder IRQ noch Pin -> nichts zu tun
        uint64_t k0, fires;
        if (!hits(m, k0, fires)) continue;        // in diesem Intervall kein Treffer
        if (mcr & 0x1u) {
            // LEVEL-getriggert (wie echter NVIC): eine IRQ-Anforderung nur fuer ein
            // NEUES Ereignis - Flag geht 0->1 oder die Firmware hat IR seit dem
            // letzten Ereignis gelesen (sonst IRQ-Sturm bei kurzer Periode, z. B.
            // KNX-Bus-Timer CT16B1, wenn der Gast IR nie liest). Der zweite Fall
            // tritt ein, wenn der Handler laenger laeuft als eine Periode und sein
            // eigenes Flag noch nicht geloescht hat (s. IR-Schreibzugriff).
            const uint32_t bit = 1u << m;
            const uint64_t t_match = t_base + ((hz == denom) ? k0 : (k0 * denom) / hz);
            if ((c.capq_n && c.capq[0] < t_match) || c.ir_deferred) {
                // Eine aeltere Flanke wartet noch auf Zustellung: Match danach melden.
                ct_tr(c.irq_num, 3, bit, static_cast<uint32_t>(t_match));
                if (!c.ir_deferred || t_match < c.def_t) c.def_t = t_match;
                c.ir_deferred |= bit; ++c.def_n;
                if (mcr & 0x2u) { c.lat_armed = true; c.lat_t_pend = fast_time_us(); c.lat_t_inj = 0; }
            } else if (!(c.ir & bit) || !(c.ir_unseen & bit)) {
                c.ir |= bit;
                c.ir_unseen |= bit;
                if (c.mr_fresh & bit) c.ir_fresh |= bit;
                ct_tr(c.irq_num, 5, bit, static_cast<uint32_t>(t_match));
                irq_inject::pend(c.irq_num);
                ++c.dbg_pends;
                if (mcr & 0x2u) {                     // Reset+IRQ: Latenz des naechsten MR0-Writes messen
                    c.lat_armed = true; c.lat_t_pend = fast_time_us(); c.lat_t_inj = 0;
                }
            }
        }
        // EMR-Pin: Toggle haengt von der Trefferparitaet ab, Set/Clear ist idempotent.
        if (emc == 3u) { if (fires & 1u) ct_apply_external_match(c, static_cast<int>(m)); }
        else if (emc)  { ct_apply_external_match(c, static_cast<int>(m)); }
    }

    // Endstand des Zaehlers (alle Resets via Modulo beruecksichtigt).
    c.tc = (fast ? (tc0 + static_cast<uint32_t>(ticks)) % static_cast<uint32_t>(period)
                 : static_cast<uint32_t>((static_cast<uint64_t>(tc0) + ticks) % period))
           & static_cast<uint32_t>(mask);
    if (stopped) c.enabled = false;
    // Naechstes Ereignis bestimmen (nur 1 Tick = 1 us, der KNX-/sblib-Fall):
    // Match mit IRQ/Reset/Stop/externem Match, Software-PWM-Flanke oder Umlauf.
    c.quiet_until_us = 0;
    if (hz == denom && c.enabled && period <= 0xFFFF'FFFFull) {
        const uint32_t p32 = static_cast<uint32_t>(period);
        const uint32_t tcn = c.tc;
        uint32_t kmin = p32 - tcn;                                   // Reset bzw. Ueberlauf
        for (uint32_t m = 0; m < 4; ++m) {
            const bool act = ((c.mcr >> (m * 3)) & 0x7u) || ((c.emr >> (4u + 2u * m)) & 0x3u) ||
                             ((c.pwmc >> m) & 1u);
            if (!act || c.mr[m] >= p32) continue;
            uint32_t k = (c.mr[m] > tcn) ? c.mr[m] - tcn : c.mr[m] + (p32 - tcn);
            if (k == 0) k = p32;
            if (k < kmin) kmin = k;
        }
        c.quiet_until_us = c.last_us + kmin;
        c.quiet_hz = g_current_hz;
    }
    ct_update_pwm(c);
    // Reine Hardware-PWM (Reset-Kanal OHNE Interrupt): Folgepuls selbst
    // einplanen. Loest der Reset-Kanal einen Interrupt aus, bestimmt die Firmware
    // jede Periode selbst (sblib-KNX-Sender schreibt MR0/MR2 im Handler) -> nur
    // bei ihren Registerzugriffen planen. Sonst wuerde hier der Puls der neuen
    // Periode schon mit dem ALTEN MR0 ausgegeben, bevor der (im Emulator
    // spaeter als am LPC zugestellte) Handler ihn aendern kann.
    if (c.pwmc && config::tmatch_pio()) {
        bool reset_irq = false, have_reset = false;
        for (int r = 0; r < 4 && !have_reset; ++r) {
            const uint32_t mcr_r = (c.mcr >> (r * 3)) & 0x7u;
            if (mcr_r & 0x2u) { have_reset = true; reset_irq = (mcr_r & 0x1u) != 0; }
        }
        if (have_reset && !reset_irq) ct_tx_schedule_all(c);
    }
}

// Laeuft gerade der injizierte Gast-Handler eines Timers mit Capture-Eingang
// (sblib-Bus-Handler)? Dann werden Flanken ohnehin erst nach seinem Ruecksprung
// zugestellt (ct_cap_deliver) - das allgemeine Abtasten je Trap (alle Timer,
// GPIO-Interrupts), der Capture-Alarm und die Host-SysTick-Neuplanung koennen
// warten. Der Handler kostete im Emulator ~90 us je Flanke, 80 % davon in Traps.
CtModel* __not_in_flash_func(ct_active_capture_handler)() {
    const int irq = irq_inject::active_irq();
    if (irq < 0) return nullptr;
    for (auto& c : g_ct)
        if (static_cast<int>(c.irq_num) == irq && c.cap_pin >= 0 && c.enabled) return &c;
    return nullptr;
}

// --- Capture-Alarm ----------------------------------------------------------
// PIO-Capture-Flanken loesen auf Core1 keinen Interrupt aus (die RP-IRQ-Nummern
// der PIO zeigen in Core1s Gast-Vektortabelle auf LPC-IRQs). Abgeholt wurden sie
// bisher nur bei MMIO-Traps und im SysTick-Shim (<= 1 ms). Rechnet der Gast eine
// Weile nur im RAM (z. B. in16: userEeprom-Accessoren in der Hauptschleife, oder
// natives WFI), sah die sblib das Startbit erst bis zu ~0,5 ms spaeter, dekodierte
// Muell und quittierte nichts mehr - sobald die Applikation lief (Download brach
// bei "Applikation: Laden abschliessen" ab, danach keine Verbindung mehr).
// Abhilfe: ein freier TIMER0-Alarm, dessen RP-IRQ (TIMER0_IRQ_0..3) in den
// LPC-Slot PIO0_0..PIO0_3 (Start-Logik/Deep-Sleep-Wakeup, von der sblib nicht
// genutzt) faellt. Der Handler prueft nur die Capture-FIFOs (~1 us) und taktet
// sich bei scharfer Capture alle CAPTURE_ALARM_US neu, sonst jede 1 ms.
// Prioritaet wie SysTick-Shim/Traps (0): unterbricht Gast-Code und injizierte
// Gast-Handler, aber keine Traps und nicht den Shim.
constexpr uint32_t CAPTURE_ALARM_US = 20;
int s_cap_alarm = -1;   // TIMER0-Alarmnummer, -1 = keiner
void ct_sample_capture(CtModel& c);   // unten

void __not_in_flash_func(isr_capture_alarm)() {
    CycAcc cyc_acc(g_cyc_alarm);
    timer_hw->intr = 1u << s_cap_alarm;
    bool armed = false;
    if (ct_active_capture_handler()) {   // Handler laeuft: seine Traps tasten selbst ab
        timer_hw->alarm[s_cap_alarm] = timer_hw->timerawl + CAPTURE_ALARM_US;
        return;
    }
    for (auto& c : g_ct) {
        if (c.cap_pin >= 0 && c.pio_handle >= 0 && (c.ccr & 0x4u) && (c.ccr & 0x3u)) {
            armed = true;
            ct_sample_capture(c);
        }
    }
    timer_hw->alarm[s_cap_alarm] = timer_hw->timerawl + (armed ? CAPTURE_ALARM_US : 1000u);
}

// Ermittelt die absolute Zeit (time_us_64-Domain) des naechsten faelligen
// Match-INTERRUPTS ueber alle aktiven CT-Timer, ~0 wenn keiner ansteht. Nur
// Matches mit gesetztem MCR-Interrupt-Bit zaehlen (die einen Wakeup aus __WFI()
// erfordern). Grundlage der adaptiven SysTick-Reload-Berechnung (Sub-ms-Matches).
uint64_t __not_in_flash_func(next_ct_irq_deadline_us)() {
    uint64_t best = ~uint64_t(0);
    uint32_t hz = g_current_hz ? g_current_hz : 12'000'000u;
    for (auto& c : g_ct) {
        if (!c.enabled) continue;
        uint64_t mask   = c.is32 ? 0xFFFF'FFFFull : 0xFFFFull;
        uint64_t period = mask + 1u;
        // Ganzzahlig (kein Soft-Float-double im Shim): us = delta*(pre+1)*1e6/hz.
        // Naechsten Interrupt-Match je Timer in Ticks bestimmen, dann EINMAL
        // umrechnen; bei ganzzahligen Ticks/us (Normalfall) nur 32-Bit-Division.
        uint64_t dmin = ~uint64_t(0);
        for (int m = 0; m < 4; ++m) {
            uint32_t mcr_m = (c.mcr >> (m * 3)) & 0x7u;
            if (!(mcr_m & 0x1u)) continue;                 // nur Interrupt-Matches
            uint64_t delta = (static_cast<uint64_t>(c.mr[m]) - c.tc) & mask;
            if (delta == 0u) delta = period;               // gerade getroffen -> ganzer Zyklus
            if (delta < dmin) dmin = delta;
        }
        if (dmin == ~uint64_t(0)) continue;
        const uint32_t pre1    = c.pre + 1u;
        const uint32_t tick_hz = pre1 ? hz / pre1 : 0u;
        uint64_t d_us;
        if (tick_hz && hz % pre1 == 0u && tick_hz % 1'000'000u == 0u && dmin <= 0xFFFF'FFFFull) {
            const uint32_t k = tick_hz / 1'000'000u;       // Ticks je us
            d_us = (static_cast<uint32_t>(dmin) + k / 2u) / k;
        } else {
            const uint64_t ticks = dmin * pre1;
            d_us = (ticks < ~uint64_t(0) / 1'000'000u)
                       ? (ticks * 1'000'000u + hz / 2u) / hz
                       : (ticks / hz) * 1'000'000u;       // Ueberlaufschutz
        }
        // Bezug ist der Modellstand (c.tc gilt ab c.last_us), nicht 'now' -
        // sonst feuerte der Host-SysTick um (now - last_us) zu spaet.
        const uint64_t deadline = c.last_us + d_us;
        if (deadline < best) best = deadline;
    }
    return best;
}

// Flankenerkennung am Capture-Eingang: liest den echten RP2350-Pin, erkennt
// die per CCR scharfgeschalteten Flanken, schreibt den aktuellen TC nach CR0,
// setzt IR-Bit 4 und pendet den Timer-IRQ (falls CAP0I gesetzt). Wird mit der
// gleichen Kadenz wie sample_pin_interrupts() aufgerufen (jeder MMIO-Trap und
// die WFI-Warteschleife). Zeitliche Auflösung der Flanken = Sampling-Kadenz.
void __not_in_flash_func(ct_sample_capture_sw)(CtModel& c) {
    bool rise_arm = (c.ccr & 0x1u) != 0;
    bool fall_arm = (c.ccr & 0x2u) != 0;
    bool level = gpio_get(static_cast<uint>(c.cap_pin));
    if (level == c.cap_last) return;
    bool rising  = level && !c.cap_last;
    bool falling = !level && c.cap_last;
    c.cap_last = level;
    if ((rising && rise_arm) || (falling && fall_arm)) {
        ct_advance(c);                 // TC auf "jetzt" bringen
        c.cr0 = c.tc; c.cap_deliv_us = fast_time_us();
        c.ir |= (1u << 4);             // CR0-Capture-Interrupt-Flag
        if (c.ccr & 0x4u) irq_inject::pend(c.irq_num);  // CAP0I
    }
}

// PIO-Capture (opt-in): drainiert die FIFO der Timestamp-State-Machine. Jeder
// Eintrag = eine flankengenaue (Hardware-)Zeitmarke. Die Flankenrichtung wird
// per strikter Alternation bestimmt (Bus-Idle = high → erste Flanke fallend).
// Die Zählerdifferenz wird in TC-Ticks umgerechnet und auf CR0 akkumuliert,
// sodass die vom Gast ausgewerteten CR0-Differenzen exakt stimmen — unabhängig
// davon, wann die CPU die FIFO ausliest (kein Jitter, keine verlorenen Flanken).
// Eigenes Echo: Flanken innerhalb eines selbst per Match-PIO erzeugten Pulses
// (Bus-Echo des Senders). Mit Latenzausgleich (tmatch_delay > 0) liegen sie um
// diese Zeit spaeter am Pin als im Timer-Modell geplant -> fuer CR0 auf den
// Modellzeitpunkt zurueckrechnen, damit die Firmware ihr Echo exakt an MRm sieht
// (sblib vergleicht CR0 mit MR0). Fremde Flanken bleiben unveraendert.
bool __not_in_flash_func(ct_is_own_echo)(const CtModel& c, uint64_t t_us) {
    const uint64_t t_ns = t_us * 1000u;
    auto in = [&](const TxPulse& p) { return p.end && t_ns + 2000u >= p.start && t_ns <= p.end + 3000u; };
    for (int m = 0; m < 4; ++m) {
        if (c.tx_handle[m] < 0) continue;
        if (in(c.echo_last[m])) return true;
        for (int i = 0; i < c.txn[m]; ++i)
            if (in(c.txq[m][i])) return true;
    }
    return false;
}

// Sendet der Gast gerade (Match-PIO-Puls geplant/laufend, PWM-Match innerhalb
// der Periode oder letzter Puls < 500 us her)? Dann keine Capture-Queue: die
// Flanken sind Echo/Kollisionserkennung, und zurueckgehaltene Perioden-Matches
// zerstoerten den Sendetakt.
bool __not_in_flash_func(ct_tx_busy)(const CtModel& c, uint64_t t_us) {
    const uint64_t t_ns = t_us * 1000u;
    uint32_t reset_ch = 4;
    for (uint32_t r = 0; r < 4; ++r)
        if ((c.mcr >> (r * 3)) & 0x2u) { reset_ch = r; break; }
    const uint32_t mask = c.is32 ? 0xFFFF'FFFFu : 0xFFFFu;
    for (int m = 0; m < 4; ++m) {
        if (c.tx_handle[m] < 0 && !((c.pwmc >> m) & 1u)) continue;
        if (c.txn[m]) return true;
        if (c.echo_last[m].end && t_ns < c.echo_last[m].end + 500'000u) return true;
        if (((c.pwmc >> m) & 1u) && reset_ch < 4 && (c.mr[m] & mask) < (c.mr[reset_ch] & mask)) return true;
    }
    return false;
}

// Naechstes zurueckgehaltenes Ereignis zustellen, sobald der Gast das vorige
// verarbeitet hat: Handler dieses Timers laeuft nicht und das Capture-Flag ist
// gelesen (bzw. geloescht). Reihenfolge nach Zeitstempel: Flanke oder
// zurueckgehaltener Match. Sicherheitsnetz: bleibt die Queue > 5 ms stehen
// (Gast liest IR nicht, Interrupt gesperrt), alles wie frueher zustellen.
void __not_in_flash_func(ct_cap_deliver)(CtModel& c) {
    if (!c.capq_n && !c.ir_deferred) return;
    const uint64_t oldest = c.capq_n ? c.capq[0] : c.def_t;
    const bool stale = fast_time_us() - oldest > 5000u;
    if (!stale) {
        if (irq_inject::in_service(static_cast<int>(c.irq_num))) return;   // auch wenn unterbrochen
        if (c.ir & c.ir_unseen & (1u << 4)) return;      // voriges Capture noch ungelesen
        if (c.ir & c.ir_unseen & 0xFu) return;           // Match-Flag noch ungelesen (resetFlags loeschte sonst das Capture)
    }
    if (stale) {
        ++c.capq_flush; ct_tr(c.irq_num, 15, c.capq_n, c.ir_deferred);
        if (c.capq_n) { c.cr0 = ct_tc_at(c, c.capq[c.capq_n - 1]); c.cap_deliv_us = fast_time_us(); c.ir |= (1u << 4); c.ir_unseen |= (1u << 4); }
        c.capq_n = 0;
        c.ir |= c.ir_deferred; c.ir_unseen |= c.ir_deferred; c.ir_fresh |= c.ir_deferred & c.mr_fresh;
        c.ir_deferred = 0;
        irq_inject::pend(c.irq_num);
        return;
    }
    if (c.capq_n && (!c.ir_deferred || c.capq[0] <= c.def_t)) {
        const uint64_t t = c.capq[0];
        for (uint8_t i = 1; i < c.capq_n; ++i) c.capq[i - 1] = c.capq[i];
        --c.capq_n;
        c.cr0 = ct_tc_at(c, t); c.cap_deliv_us = fast_time_us();
        c.ir |= (1u << 4); c.ir_unseen |= (1u << 4);
        ct_tr(c.irq_num, 2, c.cr0, g_ct_trace_ring ? static_cast<uint32_t>(t) : c.tc);
        if (c.ccr & 0x4u) irq_inject::pend(c.irq_num);
        return;
    }
    // Zurueckgehaltene Matches: jetzt (nach der letzten aelteren Flanke) melden.
    const uint32_t bits = c.ir_deferred;
    c.ir_deferred = 0;
    ct_tr(c.irq_num, 4, bits, c.tc);
    c.ir |= bits; c.ir_unseen |= bits; c.ir_fresh |= bits & c.mr_fresh;
    irq_inject::pend(c.irq_num);
}

void __not_in_flash_func(ct_sample_capture_pio)(CtModel& c) {
    // Jede Flanke kommt mit absolutem Zeitstempel und Pegel aus der PIO. CR0 ist
    // der TC-Wert ZUM FLANKENZEITPUNKT (nicht zum Verarbeitungszeitpunkt), damit
    // die sblib ihr eigenes Echo korrekt gegen MR0 pruefen kann. Frueher wurde
    // CR0 nur aus Flankenabstaenden aufaddiert (Timer-Resets ignoriert, Anker =
    // Verarbeitungszeit) -> jede Sendung endete als "Kollision".
    //
    // Fremde Flanken mit freigegebenem Capture-Interrupt laufen ueber die
    // Capture-Queue (s. CtModel::capq): erst einreihen, DANN fortschreiben -
    // so sieht ct_advance die Flanken und haelt spaetere Matches zurueck.
    const bool rise_arm = (c.ccr & 0x1u) != 0;
    const bool fall_arm = (c.ccr & 0x2u) != 0;
    uint64_t t_edge; bool level;
    bool advanced = false;
    while (pio_glue::ts_read_edge(c.pio_handle, t_edge, level)) {
        if (!level) {
            // Telegrammgrenze: > 1 ms Ruhe. Erwartet war ein ACK (langes fremdes
            // Telegramm), aber seit dessen Ende kein eigener Sendepuls -> zaehlen.
            if (t_edge - c.ma_last > 1000u) {
                // Das ACK beginnt 15 Bitzeiten (1,56 ms) nach dem Telegrammende. Kommt
                // nach einem langen fremden Telegramm laenger als 2,5 ms nichts, hat
                // niemand quittiert (unabhaengig davon, ob der Gast Pulse plante).
                if (c.ma_falls >= 30 && t_edge - c.ma_last > 2500u) {
                    ++g_ctd.noack_n;
                    if (g_ct_trace_ring && !g_ct_trace_frozen && !g_ct_post && static_cast<int>(c.irq_num) == g_ct_trace_irq) {
                        ct_tr(c.irq_num, 18, static_cast<uint32_t>(t_edge - c.ma_last), c.ma_falls);
                        g_ct_post = CT_FL_N / 4;   // Wiederholungen noch mitschneiden
                        if (g_ct_snap_addr >= 0x1000'0000u && g_ct_snap_addr + sizeof g_ct_snap <= 0x1000'0000u + emulator::LPC_GUEST_RAM_SIZE)
                            std::memcpy(g_ct_snap, reinterpret_cast<const uint8_t*>(emulator::guest_ram_base() + (g_ct_snap_addr - 0x1000'0000u)), sizeof g_ct_snap);
                    }
                }
                if (c.ma_check && !c.ma_tx_after) {
                    ++c.ma_missing;
                    if (g_ct_trace_ring && !g_ct_trace_frozen && !g_ct_post && static_cast<int>(c.irq_num) == g_ct_trace_irq) {
                        ct_tr(c.irq_num, 18, static_cast<uint32_t>(t_edge - c.ma_last), c.ma_falls);
                        g_ct_post = CT_FL_N / 4;   // Wiederholungen noch mitschneiden
                        if (g_ct_snap_addr >= 0x1000'0000u && g_ct_snap_addr + sizeof g_ct_snap <= 0x1000'0000u + emulator::LPC_GUEST_RAM_SIZE)
                            std::memcpy(g_ct_snap, reinterpret_cast<const uint8_t*>(emulator::guest_ram_base() + (g_ct_snap_addr - 0x1000'0000u)), sizeof g_ct_snap);
                        else if (g_ct_snap_addr >= 0x2000'0000u && g_ct_snap_addr + sizeof g_ct_snap <= 0x2008'2000u)
                            std::memcpy(g_ct_snap, reinterpret_cast<const uint8_t*>(g_ct_snap_addr), sizeof g_ct_snap);   // Gast-Heap im RP-SRAM
                    }
                }
                c.ma_check = c.ma_falls >= 30 && !c.ma_tx_frame;
                if (c.ma_check) ++c.ma_frames;
                c.ma_falls = 0; c.ma_tx_frame = false; c.ma_tx_after = false;
            }
            c.ma_last = t_edge; ++c.ma_falls;
        }
        if (!((level && rise_arm) || (!level && fall_arm))) continue;
        const uint32_t dly = config::tmatch_delay_us();
        const bool own = dly && ct_is_own_echo(c, t_edge);
        if (!own && !level && (c.ccr & 0x4u)) ct_tx_startbit_assist(c, t_edge);
        ++c.cap_n;
        // Fremde Flanke waehrend des Sendens: direkt nach CR0, ausser der Gast hat
        // einen frueheren Match noch nicht verarbeitet. Am LPC sind das zwei
        // Interrupts (z. B. Startbit-Ende, 8 us spaeter fremdes Startbit -> sblib
        // erkennt die Kollision); in einem gemeinsamen Handlerlauf nimmt die sblib
        // den Timeout-Zweig und uebersieht die Kollision. Dann ueber die Queue.
        bool tx_split = false;
        if (!own && (c.ccr & 0x4u) && !c.capq_n && ct_tx_busy(c, t_edge)) {
            if (!advanced) { ct_advance(c); advanced = true; }
            tx_split = (c.ir & c.ir_unseen & 0xFu) || c.ir_deferred
                    || irq_inject::in_service(static_cast<int>(c.irq_num));
            if (tx_split) ++c.capq_tx;
        }
        // Waehrend des Sendens liegen die eigenen Pulse um dly spaeter am Pin als im
        // Timer-Modell. Fremde Flanken dann ebenso auf die Modellzeit zurueckrechnen,
        // sonst sieht die sblib sie um dly zu spaet (z. B. eine fremde Startflanke
        // direkt an der eigenen steigenden Flanke nicht im Reflexionsfenster < 3 us,
        // sondern als Kollision 20 us danach).
        const bool tx_now = !own && dly && ct_tx_busy(c, t_edge);
        const uint64_t t_f = tx_now ? t_edge - dly : t_edge;
        if (!own && (c.ccr & 0x4u) && (c.capq_n || tx_split || !ct_tx_busy(c, t_edge))) {
            ct_tr(c.irq_num, 1, static_cast<uint32_t>(t_f), c.capq_n);
            if (c.capq_n < CtModel::CAPQ) c.capq[c.capq_n++] = t_f;
            else { c.capq[CtModel::CAPQ - 1] = t_f; ++c.capq_drop; }
            ++c.capq_queued;
            if (c.capq_n > c.capq_peak) c.capq_peak = c.capq_n;
            continue;
        }
        // Eigenes Echo bzw. Capture ohne Interrupt: direkt (wie bisher).
        if (!advanced) { ct_advance(c); advanced = true; }
        if ((c.ir & c.ir_unseen & (1u << 4)) && !own) ++c.cap_overrun;
        // Fremde Startbit-Flanke noch ungelesen: das eigene Echo laesst CR0 stehen.
        if (own && c.cr0_keep && fast_time_us() - c.keep_us < 2000u) { c.ir |= (1u << 4); continue; }
        c.cr0 = ct_tc_at(c, own ? t_edge - dly : t_f);
        if (!own) c.cap_deliv_us = fast_time_us();
        c.ir |= (1u << 4);
        c.ir_unseen |= (1u << 4);
        // Latenzausgleich: das eigene Echo loest keinen eigenen Interrupt
        // aus - das Flag liest der ohnehin folgende Perioden-Interrupt mit.
        // Am LPC ist der Echo-Handler in ~1 us durch; im Emulator kostet
        // jeder Handlerlauf ~50 us und verschob den MR0-Schreibzugriff der
        // naechsten Periode ueber die Pulsflanke hinaus.
        if ((c.ccr & 0x4u) && !own) irq_inject::pend(c.irq_num);  // CAP0I
    }
    if (c.capq_n || c.ir_deferred) {
        if (!advanced) ct_advance(c);
        ct_cap_deliver(c);
    }
}
void __not_in_flash_func(ct_sample_capture)(CtModel& c) {
    if (c.cap_pin < 0) return;
    if (c.pio_handle >= 0) ct_sample_capture_pio(c);
    else                   ct_sample_capture_sw(c);
}

uint32_t __not_in_flash_func(ct_read_reg)(uint32_t idx, uint32_t reg) {
    CtModel& c = g_ct[idx];
    // Einmal pro Trap fortschreiben (Byte-/Halbwortzugriffe eines Traps teilen
    // sich den Stand). Capture wurde in begin_access() fuer diesen Trap schon
    // abgetastet - ausser im Bus-Handler (s. begin_access): dann hier.
    if (c.adv_epoch != g_trap_epoch) {
        if (ct_active_capture_handler() == &c) ct_sample_capture(c);
        ct_advance(c); c.adv_epoch = g_trap_epoch;
    }
    switch (reg) {
        case 0x00: ct_tr(c.irq_num, 6, c.ir, c.tc); c.ir_unseen = 0; c.mr_fresh = 0; c.ir_fresh = 0; return c.ir;
        case 0x04: return c.enabled ? 1u : 0u;
        case 0x08:
            // Merken fuer den TC-Latenzausgleich (s. ct_write_reg 0x08).
            c.tc_rd_us = fast_time_us();
            c.tc_rd_valid = (irq_inject::active_irq() == static_cast<int>(c.irq_num));
            return c.tc;
        case 0x0C: return c.pre;
        case 0x10: return c.pc;
        case 0x14: return c.mcr;
        case 0x18: return c.mr[0];
        case 0x1C: return c.mr[1];
        case 0x20: return c.mr[2];
        case 0x24: return c.mr[3];
        case 0x28: return c.ccr;
        case 0x2C: c.cr0_keep = false; return c.cr0;
        case 0x3C: return c.emr;
        case 0x74: return c.pwmc;
        default:   return 0;
    }
}

uint8_t __not_in_flash_func(ct_read_byte)(uint32_t idx, uint32_t off) {
    return static_cast<uint8_t>(ct_read_reg(idx, off & ~3u) >> ((off & 3u) * 8u));
}

void __not_in_flash_func(ct_note_latency)(CtModel& c) {
    if (!c.lat_armed) return;
    c.lat_armed = false;
    c.lat_last = c.tc;                        // Ticks seit dem Periodenreset
    c.lat_sum += c.tc; ++c.lat_n;
    if (c.tc > c.lat_max) c.lat_max = c.tc;
    {
        const uint32_t t = c.tc;
        const uint32_t b = t < 50u ? 0u : t < 100u ? (t - 40u) / 10u : t < 120u ? 6u : 7u;
        ++g_ctd.lat_hist[b];
    }
    const uint64_t now = fast_time_us();
    const uint32_t since_pend = static_cast<uint32_t>(now - c.lat_t_pend);
    const uint32_t det = (c.tc > since_pend) ? c.tc - since_pend : 0u;   // Reset -> Erkennung
    const uint32_t inj = c.lat_t_inj ? static_cast<uint32_t>(c.lat_t_inj - c.lat_t_pend) : since_pend;
    const uint32_t hdl = c.lat_t_inj ? static_cast<uint32_t>(now - c.lat_t_inj) : 0u;
    c.lat_sum_det += det; c.lat_sum_inj += inj; c.lat_sum_hdl += hdl;
    if (det > c.lat_max_det) c.lat_max_det = det;
    if (inj > c.lat_max_inj) c.lat_max_inj = inj;
    if (hdl > c.lat_max_hdl) c.lat_max_hdl = hdl;
}

// Von ct_write_byte markiert, in on_post_write_hook() einmal je Trap abgearbeitet.
uint32_t g_ct_dirty = 0;   // Bit idx: timing-relevantes Register geschrieben -> PWM, Puls nachziehen
bool     g_ct_dl_dirty = false;   // Interrupt-Termin kann sich geaendert haben -> Host-SysTick

// Registerschreibzugriff; mask waehlt die geschriebenen Bytes (Wort: alle,
// STRB/STRH: nur deren Lanes). Ein Wortzugriff laeuft so EINMAL durch das
// Modell statt viermal byteweise (Trap-Kosten, sblib-Sendetakt).
// Zurueckgehaltener Match (s. ct_advance) wartete nur auf die Zustellung einer
// AELTEREN Flanke. Setzt deren Handler TC, den Timer oder MRm neu, haette der
// Match am LPC nie stattgefunden: dort laeuft der Handler zum Flankenzeitpunkt,
// also vor dem Matchzeitpunkt. Ohne Verwerfen meldete die sblib nach dem
// Startbit einen Byte-Timeout (MR2 alt) -> Byte verloren, Telegramm ohne ACK.
static void __noinline __not_in_flash_func(ct_drop_deferred)(CtModel& c, uint32_t bits) {
    if (!(c.ir_deferred & bits)) return;
    if (irq_inject::active_irq() != static_cast<int>(c.irq_num)) return;
    c.ir_deferred &= ~bits; ++c.def_drop;
    ct_tr(c.irq_num, 19, bits, c.ir_deferred);
}

// MRm-Schreibzugriff. Traf der Timer den ALTEN Wert nach dem letzten IR-Lesen
// und schreibt der Handler denselben Wert neu (sblib: MR2 = Bitperiode, je Bit
// erneut gesetzt), waere der Treffer am LPC genauso erfolgt - nur kam der
// Schreibzugriff im Emulator spaeter. Er zaehlt dann als Ereignis der neuen
// Periode (ir_fresh), damit resetFlags() am Handlerende ihn nicht loescht.
// Sonst ging der Periodeninterrupt verloren, MR0 blieb stehen und die PWM gab
// einen zusaetzlichen Puls aus: der Rest des Zeichens lag ein Bit zu spaet.
// Verspaeteter Perioden-Match: der Handler dieses Timers setzt den Reset-Match
// auf einen Wert, den TC schon (um <= 300 Ticks) ueberschritten hat. Am LPC kaeme
// der Schreibzugriff rechtzeitig (sblib-Startbit-Sync: MR = CR0 + 34, ~5 us nach
// der Flanke); im Emulator laeuft der Handler ~60 us spaeter. Den Reset dann so
// nachholen, als waere er zum programmierten Zeitpunkt erfolgt - sonst rechnete das
// Modell TC modulo der neuen Periode, und das Bit-Timing des Telegramms verschob
// sich um 40-60 us.
static inline void __not_in_flash_func(ct_mr_retro)(CtModel& c, uint32_t k) {
    if (!((c.mcr >> (k * 3u)) & 0x2u) || !c.enabled || !config::sblib_bus()) return;
    if (irq_inject::active_irq() != static_cast<int>(c.irq_num)) return;
    const uint32_t mr = c.mr[k] & (c.is32 ? 0xFFFF'FFFFu : 0xFFFFu);
    if (c.tc <= mr || c.tc - mr - 1u > 300u) return;
    if (ct_period(c) != static_cast<uint64_t>(mr) + 1u) return;
    c.tc = c.tc - mr - 1u;
    if ((c.mcr >> (k * 3u)) & 0x1u) {
        const uint32_t bit = 1u << k;
        c.ir |= bit; c.ir_unseen |= bit; c.ir_fresh |= bit;
        irq_inject::pend(c.irq_num);
    }
    ++c.retro_n;
    ct_tr(c.irq_num, 21, mr, c.tc);
}

template <class P>
static inline void __not_in_flash_func(ct_mr_write)(CtModel& c, uint32_t k, P& patch, bool word) {
    const uint32_t bit = 1u << k;
    const uint32_t old = c.mr[k];
    patch(c.mr[k]);
    if (word && c.mr[k] == old && (c.ir & c.ir_unseen & bit)) c.ir_fresh |= bit;   // nur ganze Woerter (STR)
    ct_drop_deferred(c, bit);
    c.mr_fresh |= bit;
    if (word && c.mr[k] != old) ct_mr_retro(c, k);
}

void __not_in_flash_func(ct_write_reg)(uint32_t idx, uint32_t reg, uint32_t val, uint32_t mask) {
    CtModel& c = g_ct[idx];
    if (c.adv_epoch != g_trap_epoch) {
        if (ct_active_capture_handler() == &c) ct_sample_capture(c);
        ct_advance(c); c.adv_epoch = g_trap_epoch;
    }
    auto patch = [&](uint32_t& v) { v = (v & ~mask) | (val & mask); };
    const uint32_t off = reg;
    c.quiet_until_us = 0;          // Registeraenderung: naechstes Ereignis neu bestimmen
    switch (off & ~3u) {
        case 0x00: {                                                 // Write-1-to-clear
            uint32_t m = 0; patch(m);
            // Latenzausgleich: Loescht der eigene Handler ein Match-Flag, das erst
            // NACH seinem letzten IR-Lesen gesetzt wurde, hat er dieses Ereignis
            // nie gesehen - es fiel nur wegen der im Emulator laengeren Handler-
            // laufzeit (Traps) noch in den Handler. Am LPC waere der Handler
            // laengst fertig und der Match loeste einen neuen Interrupt aus.
            // Flag stehen lassen; der noch pendende IRQ wird nach dem Ruecksprung
            // zugestellt (sblib: resetFlags() am Handlerende verlor sonst den
            // naechsten Periodenreset -> ein Bit fehlte im Telegramm).
            // Nur Treffer mit dem im Handler NEU gesetzten MRm zaehlen: ein Treffer
            // des alten Werts (Handler schrieb MRm zu spaet) ist ein Artefakt und
            // wird wie am LPC geloescht.
            if (irq_inject::active_irq() == static_cast<int>(c.irq_num))
                m &= ~(c.ir_unseen & c.ir_fresh & 0xFu);
            c.ir &= ~m;
            ct_tr(c.irq_num, 7, m, c.ir);
            // Pegel-Interrupt: steht kein freigegebenes Flag mehr an, auch die noch
            // pendende Anforderung zuruecknehmen (sonst liefe der Handler ohne
            // Ereignis erneut und werte z. B. ein altes CR0 aus).
            {
                uint32_t act = 0;
                for (uint32_t k = 0; k < 4; ++k)
                    if ((c.ir & (1u << k)) && ((c.mcr >> (k * 3u)) & 1u)) act = 1;
                if ((c.ir & (1u << 4)) && (c.ccr & 0x4u)) act = 1;
                if (!act) vnvic::clear_pending(static_cast<uint8_t>(c.irq_num));
            }
            break;
        }
        case 0x04: {
            uint32_t v = c.enabled ? 1u : 0u;
            patch(v);
            bool was = c.enabled;
            c.enabled = (v & 0x1u) != 0;
            if (v & 0x2u) { c.tc = 0; c.pc = 0; ct_drop_deferred(c, 0xFu); }
            ct_tr(c.irq_num, 14, v, c.tc);
            if (!was && c.enabled) c.last_us = fast_time_us();
           
            break;
        }
        case 0x08: {
            patch(c.tc);
            // Latenzausgleich: sblib rechnet im Handler "TC lesen -> Timer neu
            // starten -> TC = verstrichene Zeit + 2" (2 us = Laufzeit am LPC).
            // Im Emulator liegen zwischen Lesen und Schreiben ~40 us Traps; ohne
            // Ausgleich laeuft die Zeitbasis des Bytes um diese Zeit nach und
            // jede Datenflanke erscheint zu frueh (sblib-Fenster: -35 us) ->
            // verworfene Bits. Daher die real verstrichene Zeit seit dem TC-
            // Lesen desselben Handlers (abzueglich der 2 us, die die Firmware
            // schon einrechnet) aufschlagen.
            if (c.tc_rd_valid && irq_inject::active_irq() == static_cast<int>(c.irq_num)) {
                const uint64_t now = fast_time_us();
                const uint64_t el_us = now - c.tc_rd_us;
                if (el_us < 2000u) {
                    const uint64_t hz = g_current_hz ? static_cast<uint64_t>(g_current_hz) : 1u;
                    const uint64_t el = el_us * hz / (1'000'000ull * (static_cast<uint64_t>(c.pre) + 1u));
                    if (el > 2u) {
                        const uint32_t add = static_cast<uint32_t>(el - 2u);
                        c.tc += add; c.tc_comp_last = add; ++c.tc_comp_n;
                        if (!c.is32) c.tc &= 0xFFFFu;
                    }
                }
            }
            c.tc_rd_valid = false;
            ct_drop_deferred(c, 0xFu);
            ct_tr(c.irq_num, 8, c.tc, c.tc_comp_last);
           
            break;
        }
        case 0x0C: patch(c.pre); break;
        case 0x10: patch(c.pc);    break;
        case 0x14: patch(c.mcr); ct_tr(c.irq_num, 10, c.mcr, c.tc); break;
        case 0x18: ct_mr_write(c, 0, patch, mask == 0xFFFF'FFFFu); if (mask & 0xFF00'0000u) ct_note_latency(c); ct_tr(c.irq_num, 17, c.mr[0], c.tc); break;
        case 0x1C: ct_mr_write(c, 1, patch, mask == 0xFFFF'FFFFu); break;
        case 0x20: ct_mr_write(c, 2, patch, mask == 0xFFFF'FFFFu); ct_tr(c.irq_num, 9, 2, c.mr[2] | (c.tc << 16)); break;
        case 0x24: ct_mr_write(c, 3, patch, mask == 0xFFFF'FFFFu); break;
        case 0x28: patch(c.ccr); ct_tr(c.irq_num, 13, c.ccr, c.tc); break;
        case 0x2C: /* CR0 read-only */ break;
        case 0x3C: {
            // EMR-Schreibzugriff: EMC-Steuerbits übernehmen; manuelle EM0..3-
            // Setzen treibt die MATm-Pins direkt (z. B. Initialpegel beim Senden).
            uint32_t old = c.emr;
            patch(c.emr);
            for (int m = 0; m < 4; ++m) {
                // Match-PIO besitzt seinen Pin; manuelles EM-Setzen nicht durchreichen.
                if (c.tx_handle[m] >= 0) continue;
                if (c.mat_pin[m] >= 0 && (((old ^ c.emr) >> m) & 1u))
                    gpio_put(static_cast<uint>(c.mat_pin[m]), ((c.emr >> m) & 1u) != 0);
            }
            break;
        }
        case 0x74: {
            patch(c.pwmc);
            // Kanal aus dem PWM-Modus genommen -> evtl. belegte Match-PIO
            // freigeben und Pin an Software-PWM/GPIO zurueckgeben.
            for (int m = 0; m < 4; ++m) {
                if (!(c.pwmc & (1u << static_cast<uint32_t>(m))) && c.tx_handle[m] >= 0)
                    ct_tx_park(c, m);
            }
            break;
        }
        default: break;
    }
    // Folgearbeit (PWM-Pegel, Pulsplanung, Host-SysTick) erst nach dem ganzen
    // Zugriff in on_post_write_hook() (STRB/STRH kommen byteweise an, und
    // systick_program_hw() allein kostet mehrere hundert Takte).
    // Nur timing-relevante Register (TCR/TC/PR/MCR/MR0-3/PWMC); IR-, EMR- und
    // CCR-Schreibzugriffe aendern weder PWM-Pegel noch Deadlines.
    if (reg == 0x04 || reg == 0x08 || reg == 0x0C || reg == 0x14 ||
        (reg >= 0x18 && reg <= 0x24) || reg == 0x74)
        g_ct_dirty |= 1u << idx;
    // Host-SysTick nur neu setzen, wenn sich ein Interrupt-Termin aendern kann:
    // TCR/TC/PR/MCR oder ein MRm mit Match-Interrupt (sblib-PWM-MR0 hat keinen).
    if (reg == 0x04 || reg == 0x08 || reg == 0x0C || reg == 0x14 ||
        (reg >= 0x18 && reg <= 0x24 && ((c.mcr >> (((reg - 0x18u) >> 2) * 3u)) & 0x1u)))
        g_ct_dl_dirty = true;
}

void __not_in_flash_func(ct_write_byte)(uint32_t idx, uint32_t off, uint8_t val) {
    const uint32_t lane = (off & 3u) * 8u;
    ct_write_reg(idx, off & ~3u, static_cast<uint32_t>(val) << lane, 0xFFu << lane);
}

// =========================================================================
// WDT (WWDT) — eigenes Watchdog. Bei Ablauf wird **nur der Guest** neu
// gestartet (emulator::request_guest_reset()), nicht der RP2350.
// =========================================================================
struct WdtModel {
    uint32_t mod;       // [0]=WDEN [1]=WDRESET [2]=WDTOF [3]=WDINT
    uint32_t tc;        // reload value (24-bit)
    uint32_t tv;        // current value
    uint8_t  feed_state; // 0 = idle, 1 = saw 0xAA
    uint64_t last_us;
    uint32_t wdt_clk_hz;// WDT-Clock; LPC default = WDOSC ~ 0.5 MHz, /4 vorscale
};
WdtModel g_wdt{};

void __not_in_flash_func(wdt_advance)() {
    if ((g_wdt.mod & 0x1u) == 0) { g_wdt.last_us = fast_time_us(); return; }
    uint64_t now = fast_time_us();
    uint64_t dt  = now - g_wdt.last_us;
    uint32_t hz = g_wdt.wdt_clk_hz ? g_wdt.wdt_clk_hz : 500'000u;
    uint64_t ticks = (dt * static_cast<uint64_t>(hz)) / 1'000'000ull;
    // last_us nur um konsumierte Zeit vorstellen (Rest erhalten), sonst wuerde
    // bei haeufigem Aufruf (< 1 WDT-Tick pro Aufruf) die Restzeit verworfen und
    // der Watchdog zaehlte nie herunter. Gleiche Fehlerklasse wie ct_advance.
    if (!ticks) return;
    g_wdt.last_us += (ticks * 1'000'000ull) / static_cast<uint64_t>(hz);
    if (ticks >= g_wdt.tv) {
        g_wdt.tv = 0;
        g_wdt.mod |= 0x4u;       // WDTOF (timeout)
        if (g_wdt.mod & 0x2u) {  // WDRESET → Guest neustarten
            ::peripherals_wdt_reset_guest();
        } else {
            g_wdt.mod |= 0x8u;   // WDINT, IRQ
            irq_inject::pend(lpc_irq::WWDT);
        }
    } else {
        g_wdt.tv -= static_cast<uint32_t>(ticks);
    }
}

uint8_t __not_in_flash_func(wdt_read_byte)(uint32_t addr) {
    wdt_advance();
    uint32_t lane = (addr & 3u) * 8u;
    switch (addr & ~3u) {
        case WDT_MOD: return static_cast<uint8_t>((g_wdt.mod >> lane) & 0xFFu);
        case WDT_TC:  return static_cast<uint8_t>((g_wdt.tc  >> lane) & 0xFFu);
        case WDT_TV:  return static_cast<uint8_t>((g_wdt.tv  >> lane) & 0xFFu);
        default:      return 0;
    }
}

void __not_in_flash_func(wdt_write_byte)(uint32_t addr, uint8_t val) {
    wdt_advance();
    uint32_t lane  = (addr & 3u) * 8u;
    uint32_t base  = addr & ~3u;
    auto patch = [&](uint32_t& v, uint32_t mask) {
        v = (v & ~(0xFFu << lane)) |
            ((static_cast<uint32_t>(val) << lane) & mask);
    };
    switch (base) {
        case WDT_MOD: {
            uint32_t old = g_wdt.mod;
            patch(g_wdt.mod, 0xFFu);
            // WDTOF/WDINT sind w1c
            if ((val & 0x4u) == 0 && (lane == 0)) g_wdt.mod = (g_wdt.mod & ~0x4u) | (old & 0x4u);
            if ((val & 0x8u) == 0 && (lane == 0)) g_wdt.mod = (g_wdt.mod & ~0x8u) | (old & 0x8u);
            // Schreiben einer 1 auf TOF/INT clearen (LPC: w1c).
            if ((val & 0x4u) && (lane == 0)) g_wdt.mod &= ~0x4u;
            if ((val & 0x8u) && (lane == 0)) g_wdt.mod &= ~0x8u;
            if ((g_wdt.mod & 0x1u) && !(old & 0x1u)) {
                g_wdt.tv = g_wdt.tc ? g_wdt.tc : 0xFFu;
                g_wdt.last_us = fast_time_us();
            }
            break;
        }
        case WDT_TC:  patch(g_wdt.tc, 0xFFFFFFu); break;
        case WDT_FEED: {
            // Magic-Sequenz 0xAA, 0x55 → reload TC nach TV.
            if (lane != 0) break;
            if (g_wdt.feed_state == 0 && val == 0xAAu) g_wdt.feed_state = 1;
            else if (g_wdt.feed_state == 1 && val == 0x55u) {
                g_wdt.tv = g_wdt.tc ? g_wdt.tc : 0xFFu;
                g_wdt.feed_state = 0;
                g_wdt.last_us = fast_time_us();
            } else g_wdt.feed_state = 0;
            break;
        }
        default: break;
    }
}

// =========================================================================
// ADC — Bridge auf den echten RP2350-ADC (opt-in via config::adc_bridge_en).
// Mapping ist durch die RP2350-Hardware fix vorgegeben: LPC-Kanal 0..3 →
// RP2350-ADC-Eingang 0..3 (GPIO26..29). Kanäle 4..7 haben keinen RP2350-ADC-
// Pin und liefern weiterhin den Mittenwert. Ist die Bridge aus, ist das
// Ergebnis deterministisch (halber Skalenwert), damit Apps booten.
// =========================================================================
struct AdcModel {
    uint32_t cr;
    uint32_t inten;
    uint32_t dr[8];   // ADC-Channel-Result-Register
    uint32_t gdr;
    uint32_t stat;
};
AdcModel g_adc{};

bool     g_adc_ready        = false;   // Bridge initialisiert?
uint32_t g_adc_gpio_inited  = 0;       // Bitmaske: GPIO je Kanal schon init'd

// ADC wird von Core1 (Gast-Bridge, Trap-Kontext) und Core0 (Temperatur-
// Ueberwachung) benutzt -> kurzer Hardware-Spinlock um Select+Read (~2 us).
spin_lock_t* g_adc_lock = nullptr;
bool         g_adc_hw_up = false;

void adc_hw_up() {
    if (g_adc_hw_up) return;
    g_adc_lock = spin_lock_init(static_cast<uint>(spin_lock_claim_unused(true)));
    adc_init();
    adc_set_temp_sensor_enabled(true);
    g_adc_hw_up = true;
}

void adc_bridge_init() {
    g_adc_ready       = false;
    g_adc_gpio_inited = 0;
    adc_hw_up();
    if (!config::adc_bridge_enabled()) return;
    g_adc_ready = true;
}

// Liefert einen 10-Bit-Sample (0..0x3FF) für LPC-ADC-Kanal `ch`.
uint16_t adc_sample_channel(int ch) {
    // LPC-Kanal -> RP2350-ADC-GPIO laut config (adc.<ch>=<gpio>, 26..29).
    const int gpio = config::adc_gpio(ch);
    if (g_adc_ready && gpio >= 26 && gpio <= 29) {
        const unsigned in = static_cast<unsigned>(gpio - 26);  // RP-ADC-Eingang 0..3
        if (!(g_adc_gpio_inited & (1u << in))) {
            adc_gpio_init(static_cast<uint>(gpio));
            g_adc_gpio_inited |= (1u << in);
        }
        const uint32_t sv = spin_lock_blocking(g_adc_lock);
        adc_select_input(in);
        const uint16_t raw = adc_read();
        spin_unlock(g_adc_lock, sv);
        return static_cast<uint16_t>(raw >> 2);            // 12-Bit → 10-Bit
    }
    return 0x200;                                          // Mittenwert-Fallback
}

// Chiptemperatur (interner Sensor, ADC-Eingang NUM_ADC_CHANNELS-1). Core0
// misst ca. 1x/s; 8 Samples gemittelt. Werte in 1/10 °C.
int32_t  g_temp_cur = INT32_MIN, g_temp_min = INT32_MAX, g_temp_max = INT32_MIN;
uint32_t g_temp_next_us = 0;

void temp_poll_impl() {
    if (!g_adc_hw_up) return;
    const uint32_t now = time_us_32();
    if (static_cast<int32_t>(now - g_temp_next_us) < 0) return;
    g_temp_next_us = now + 1'000'000u;
    uint32_t sum = 0;
    for (int k = 0; k < 8; ++k) {
        const uint32_t sv = spin_lock_blocking(g_adc_lock);
        adc_select_input(ADC_TEMPERATURE_CHANNEL_NUM);
        sum += adc_read();
        spin_unlock(g_adc_lock, sv);
    }
    // T = 27 - (V - 0.706) / 0.001721, V = raw * 3.3 / 4096 (Datenblatt)
    const float v = static_cast<float>(sum) * (3.3f / 4096.0f / 8.0f);
    const int32_t t10 = static_cast<int32_t>((27.0f - (v - 0.706f) / 0.001721f) * 10.0f);
    g_temp_cur = t10;
    if (t10 < g_temp_min) g_temp_min = t10;
    if (t10 > g_temp_max) g_temp_max = t10;
}

// =========================================================================
// Timer-Capture-/Match-Pin-Bridge (CT16/CT32 → echte RP2350-GPIOs).
// Bindet die in CONFIG.INI konfigurierten Capture-Eingänge und Match-/PWM-
// Ausgänge an reale Pins. Capture-Pins werden als Eingang mit Pull-up
// (z. B. Bus-Idle = high) initialisiert, Match-Pins als Ausgang. Generisch
// fuer Capture-/PWM-Anwendungen (Beispiel: KNX-Selfbus Empfang/Senden).
// =========================================================================
void ct_bridge_init() {
    bool use_pio = config::tcap_pio();
    for (int t = 0; t < 4; ++t) {
        // Evtl. zuvor belegte PIO-State-Machine wieder freigeben (Reinit).
        if (g_ct[t].pio_handle >= 0) {
            pio_glue::ts_teardown(g_ct[t].pio_handle);
            g_ct[t].pio_handle = -1;
        }
        for (int m = 0; m < 4; ++m) {
            if (g_ct[t].tx_handle[m] >= 0) {
                pio_glue::tx_teardown(g_ct[t].tx_handle[m]);
                g_ct[t].tx_handle[m] = -1;
            }
            if (g_ct[t].tx_spare[m] >= 0) {
                pio_glue::tx_teardown(g_ct[t].tx_spare[m]);
                g_ct[t].tx_spare[m] = -1;
            }
        }
        g_ct[t].pio_have_prev  = false;
        g_ct[t].pio_dir_rising = false;

        int cap = config::ct_capture_pin(t);
        g_ct[t].cap_pin = static_cast<int8_t>(cap);
        if (cap >= 0) {
            gpio_init(static_cast<uint>(cap));
            gpio_set_dir(static_cast<uint>(cap), false);    // Eingang
            gpio_pull_up(static_cast<uint>(cap));           // Idle-Pegel high
            g_ct[t].cap_last = gpio_get(static_cast<uint>(cap));
            if (use_pio) {
                float rate = 0.0f;
                int h = pio_glue::ts_setup(static_cast<uint8_t>(cap), rate);
                if (h >= 0) {
                    g_ct[t].pio_handle = h;
                    g_ct[t].pio_rate   = rate;
                } else {
                    std::printf("[CT] PIO-Capture fuer Timer %d nicht moeglich, "
                                "Fallback auf Software\n", t);
                }
            }
        }
        for (int m = 0; m < 4; ++m) {
            int mp = config::ct_match_pin(t, m);
            g_ct[t].mat_pin[m] = static_cast<int8_t>(mp);
            if (mp >= 0) {
                gpio_init(static_cast<uint>(mp));
                gpio_set_dir(static_cast<uint>(mp), true);  // Ausgang
                gpio_put(static_cast<uint>(mp), false);
                // Match-PIO schon hier (Core0) anlegen und parken: die Anlage im
                // Trap kostete ~110 us und verdarb das erste Telegramm nach dem Boot.
                if (config::tmatch_pio()) {
                    float rate = 0.0f;
                    const int h = pio_glue::tx_setup(static_cast<uint8_t>(mp), rate);
                    if (h >= 0 && rate > 0.0f) {
                        g_ct[t].tx_rate = rate;
                        pio_glue::tx_park(h);
                        g_ct[t].tx_spare[m] = h;
                    }
                }
            }
        }
    }
}

void adc_simulate() {
    // Wenn START != 0 oder BURST gesetzt → Conversion sofort fertig.
    bool start = ((g_adc.cr >> 24) & 0x7u) != 0;
    bool burst = ((g_adc.cr >> 16) & 0x1u) != 0;
    if (!start && !burst) return;
    uint32_t sel = g_adc.cr & 0xFFu;
    for (int ch = 0; ch < 8; ++ch) {
        if (sel & (1u << ch)) {
            uint16_t sample = adc_sample_channel(ch);     // 10-Bit
            g_adc.dr[ch] = (1u << 31) |                   // DONE
                           (static_cast<uint32_t>(sample) << 6);
            g_adc.dr[ch] &= ~(1u << 30);                  // OVERRUN clearen
            g_adc.gdr = (1u << 31) | (static_cast<uint32_t>(sample) << 6) |
                        (static_cast<uint32_t>(ch) << 24);
            g_adc.stat |= (1u << ch);
        }
    }
    if (g_adc.inten & 0x100u) irq_inject::pend(lpc_irq::ADC);
    if (!burst) g_adc.cr &= ~(0x7u << 24);
}

uint8_t adc_read_byte(uint32_t addr) {
    adc_simulate();
    uint32_t lane = (addr & 3u) * 8u;
    uint32_t base = addr & ~3u;
    if (base == ADC_CR)    return static_cast<uint8_t>((g_adc.cr    >> lane) & 0xFFu);
    if (base == ADC_GDR)   return static_cast<uint8_t>((g_adc.gdr   >> lane) & 0xFFu);
    if (base == ADC_INTEN) return static_cast<uint8_t>((g_adc.inten >> lane) & 0xFFu);
    if (base == ADC_STAT)  return static_cast<uint8_t>((g_adc.stat  >> lane) & 0xFFu);
    if (base >= ADC_DR0 && base < ADC_DR0 + 32) {
        uint32_t ch = (base - ADC_DR0) / 4u;
        uint32_t v = g_adc.dr[ch];
        g_adc.dr[ch] &= ~(1u << 31);   // DONE w-after-read clearen
        g_adc.stat &= ~(1u << ch);
        return static_cast<uint8_t>((v >> lane) & 0xFFu);
    }
    return 0;
}

void adc_write_byte(uint32_t addr, uint8_t val) {
    uint32_t lane = (addr & 3u) * 8u;
    uint32_t base = addr & ~3u;
    auto patch = [&](uint32_t& v) {
        v = (v & ~(0xFFu << lane)) | (static_cast<uint32_t>(val) << lane);
    };
    if (base == ADC_CR)    { patch(g_adc.cr);    adc_simulate(); }
    else if (base == ADC_INTEN) patch(g_adc.inten);
}

// =========================================================================
// SSP0/SSP1 — Bridge auf RP2350-Hardware-SPI (spi0/spi1), konfigurierbar.
//
// Der per config::spi_bridge_lpc gewählte LPC-SSP wird voll-duplex auf die
// echte RP2350-SPI abgebildet: Jeder Schreibzugriff auf das Datenregister
// (DR) löst eine SPI-Transaktion aus; das gleichzeitig empfangene Byte/Wort
// landet im RX-Schatten und wird beim DR-Lesen zurückgeliefert. CR0 steuert
// Datenbreite (DSS) sowie SPI-Modus (CPOL/CPHA). Der nicht gebrückte SSP
// (und der Fall „Bridge inaktiv") fällt auf Loopback (RX=TX) zurück, damit
// Apps ohne angeschlossene SPI-Hardware weiter booten.
//
// Bekannte Grenze: Der SCK-Takt wird über spi_bridge_hz konfiguriert, nicht
// aus den LPC-CPSR/SCR-Registern abgeleitet. Chip-Selects sind nicht Teil der
// SSP-Bridge; sie laufen wie gehabt über das GPIO-Modell (echte Pins).
// =========================================================================
struct SspModel {
    uint32_t cr0, cr1, cpsr, imsc, ris, tx;
    uint8_t  irq_num;
    // RX-FIFO (8 Eintraege wie am LPC). Frueher nur ein Register: ein zweites
    // Byte vor dem Auslesen ging verloren.
    uint16_t rxq[8];
    uint8_t  rx_head, rx_count;
};
SspModel g_ssp[2]{};

spi_inst_t* g_spi_hw    = nullptr;   // nullptr → Bridge inaktiv (Loopback)
bool        g_spi_ready = false;
int         g_spi_lpc   = 0;         // welcher LPC-SSP gebrückt ist

void ssp_apply_format(uint32_t idx);

void spi_bridge_init() {
    g_spi_hw    = nullptr;
    g_spi_ready = false;
    g_spi_lpc   = config::spi_bridge_lpc();
    if (!config::spi_bridge_enabled()) return;
    int sck  = config::spi_bridge_sck_pin();
    int mosi = config::spi_bridge_mosi_pin();
    int miso = config::spi_bridge_miso_pin();
    if (sck < 0 || mosi < 0 || miso < 0) return;
    g_spi_hw = config::spi_bridge_instance() ? spi1 : spi0;
    spi_init(g_spi_hw, config::spi_bridge_hz());
    gpio_set_function(static_cast<uint>(sck),  GPIO_FUNC_SPI);
    gpio_set_function(static_cast<uint>(mosi), GPIO_FUNC_SPI);
    gpio_set_function(static_cast<uint>(miso), GPIO_FUNC_SPI);
    g_spi_ready = true;
    ssp_apply_format(static_cast<uint32_t>(g_spi_lpc));
}

// Virtueller NCN5130: aktiviert das NCN-Modell auf der konfigurierten LPC-SSP.
// Die betroffene SSP-Instanz wird dadurch NICHT als HW-SPI-Bridge behandelt,
// sondern von ncn5130::spi_exchange() bedient (siehe ssp_write_byte).
void ncn_bridge_init() {
    ncn5130::set_enabled(0, false);
    ncn5130::set_enabled(1, false);
    ncn5130::set_loopback(config::ncn_loopback());
    // Reale KNX-PHY (STKNX/Selfbus) einrichten bzw. abschalten. Nur wenn NCN an
    // UND beide Bus-Pins gesetzt sind; sonst bleibt der Software-Loopback-Pfad.
    if (config::ncn_enabled() && config::ncn_tx_pin() >= 0 && config::ncn_rx_pin() >= 0) {
        ncn5130::phy_init(config::ncn_tx_pin(), config::ncn_rx_pin());
    } else {
        ncn5130::phy_init(-1, -1);
    }
    if (!config::ncn_enabled()) return;
    ncn5130::set_enabled(config::ncn_ssp(), true);
}

// Übernimmt Datenbreite (DSS) und SPI-Modus (CPOL/CPHA) aus CR0 in die HW.
void ssp_apply_format(uint32_t idx) {
    if (!g_spi_ready || static_cast<int>(idx) != g_spi_lpc) return;
    uint bits = (g_ssp[idx].cr0 & 0xFu) + 1u;
    if (bits < 4u)  bits = 4u;
    if (bits > 16u) bits = 16u;
    spi_cpol_t cpol = (g_ssp[idx].cr0 & (1u << 6)) ? SPI_CPOL_1 : SPI_CPOL_0;
    spi_cpha_t cpha = (g_ssp[idx].cr0 & (1u << 7)) ? SPI_CPHA_1 : SPI_CPHA_0;
    spi_set_format(g_spi_hw, bits, cpol, cpha, SPI_MSB_FIRST);
}

bool ssp_is_bridged(uint32_t idx) {
    return g_spi_ready && static_cast<int>(idx) == g_spi_lpc;
}

uint32_t __not_in_flash_func(ssp_idx_for)(uint32_t addr) {
    if (addr >= SSP0_BASE && addr < SSP0_BASE + SSP_BLOCK) return 0;
    if (addr >= SSP1_BASE && addr < SSP1_BASE + SSP_BLOCK) return 1;
    return 0xFFFFFFFFu;
}
uint32_t ssp_base_for(uint32_t i) { return i ? SSP1_BASE : SSP0_BASE; }

void __not_in_flash_func(ssp_rx_push)(SspModel& s, uint16_t v) {
    if (s.rx_count >= 8u) { s.ris |= 0x1u; return; }      // RORRIS: Ueberlauf
    s.rxq[(s.rx_head + s.rx_count) & 7u] = v;
    ++s.rx_count;
    s.ris |= 0x4u;
    if (s.imsc & 0x4u) irq_inject::pend(s.irq_num);
}

// Virtueller NCN5130 als SPI-Master: anstehende Bytes (Antworten, Indications,
// Empfangsframes) taktet er von sich aus zum Host - ohne dass der Gast etwas
// schreiben muss. Bei Platz im RX-FIFO werden sie dort abgelegt.
void __not_in_flash_func(ssp_ncn_pump)(uint32_t idx) {
    if (!ncn5130::enabled(static_cast<int>(idx))) return;
    // Zeitgesteuerten Fortschritt (Sende-Abschluss, PHY) auch hier treiben:
    // ein Gast, der per Polling auf L_Data.con wartet, laeuft sonst nur weiter,
    // wenn zufaellig der SysTick-Shim aktiv ist.
    ncn5130::poll();
    SspModel& s = g_ssp[idx];
    uint8_t b;
    while (s.rx_count < 8u && ncn5130::pull_byte(b)) ssp_rx_push(s, b);
}

uint8_t __not_in_flash_func(ssp_read_byte)(uint32_t idx, uint32_t off) {
    SspModel& s = g_ssp[idx];
    uint32_t lane = (off & 3u) * 8u;
    switch (off & ~3u) {
        case SSP_CR0:  return static_cast<uint8_t>((s.cr0  >> lane) & 0xFFu);
        case SSP_CR1:  return static_cast<uint8_t>((s.cr1  >> lane) & 0xFFu);
        case SSP_DR:   {
            uint32_t v = s.rx_count ? s.rxq[s.rx_head] : 0u;
            // Byte 0 (bzw. Byte 1 bei >8 Bit) konsumiert den FIFO-Eintrag.
            const uint32_t bits = (s.cr0 & 0xFu) + 1u;
            const bool last = (bits <= 8u) ? ((off & 3u) == 0u) : ((off & 3u) == 1u);
            if (last && s.rx_count) {
                s.rx_head = static_cast<uint8_t>((s.rx_head + 1u) & 7u);
                --s.rx_count;
                if (!s.rx_count) s.ris &= ~0x4u;
                ssp_ncn_pump(idx);
            }
            return static_cast<uint8_t>((v >> lane) & 0xFFu);
        }
        case SSP_SR: {
            ssp_ncn_pump(idx);   // Poll-Schleife auf RNE sieht neue NCN-Bytes
            // TFE(0)+TNF(1) immer gesetzt (synchroner Transfer); RNE(2) bei
            // Daten im RX-FIFO, RFF(3) bei vollem FIFO. BSY(4) nie.
            uint8_t sr = 0x03u | (s.rx_count ? 0x04u : 0x00u) | (s.rx_count >= 8u ? 0x08u : 0x00u);
            return static_cast<uint8_t>((sr >> lane) & 0xFFu);
        }
        case SSP_CPSR: return static_cast<uint8_t>((s.cpsr >> lane) & 0xFFu);
        case SSP_IMSC: return static_cast<uint8_t>((s.imsc >> lane) & 0xFFu);
        case SSP_RIS:  return static_cast<uint8_t>((s.ris  >> lane) & 0xFFu);
        case SSP_MIS:  return static_cast<uint8_t>(((s.ris & s.imsc) >> lane) & 0xFFu);
        default: return 0;
    }
}

void __not_in_flash_func(ssp_write_byte)(uint32_t idx, uint32_t off, uint8_t val) {
    SspModel& s = g_ssp[idx];
    uint32_t lane = (off & 3u) * 8u;
    auto patch = [&](uint32_t& v) {
        v = (v & ~(0xFFu << lane)) | (static_cast<uint32_t>(val) << lane);
    };
    switch (off & ~3u) {
        case SSP_CR0:  patch(s.cr0);  ssp_apply_format(idx); break;
        case SSP_CR1:  patch(s.cr1);  break;
        case SSP_DR:   {
            patch(s.tx);
            // Frame-Größe aus DSS; das letzte Byte des Frames löst den
            // Transfer aus (8-Bit → Lane 0, >8-Bit → Lane 1).
            uint32_t bits = (s.cr0 & 0xFu) + 1u;
            bool complete = (bits <= 8u) ? ((off & 3u) == 0u)
                                         : ((off & 3u) == 1u);
            if (!complete) break;
            uint16_t rxv = 0;
            if (ncn5130::enabled(static_cast<int>(idx))) {
                // Virtueller NCN5130 (KNX-Sekundaerinterface): byte-transparenter
                // SPI-Austausch durch den NCN-Automaten statt HW-Bridge/Loopback.
                // Nur 8-Bit-Frames (NCN5130 kommuniziert byteweise).
                rxv = ncn5130::spi_exchange(static_cast<uint8_t>(s.tx & 0xFFu));
            } else if (ssp_is_bridged(idx)) {
                if (bits <= 8u) {
                    uint8_t tx = static_cast<uint8_t>(s.tx & 0xFFu), rx = 0;
                    spi_write_read_blocking(g_spi_hw, &tx, &rx, 1);
                    rxv = rx;
                } else {
                    uint16_t tx = static_cast<uint16_t>(s.tx & 0xFFFFu), rx = 0;
                    spi_write16_read16_blocking(g_spi_hw, &tx, &rx, 1);
                    rxv = rx;
                }
            } else {
                rxv = static_cast<uint16_t>(s.tx);   // Loopback-Fallback
            }
            s.tx = 0;
            ssp_rx_push(s, rxv);       // jeder Transfer liefert ein RX-Wort
            ssp_ncn_pump(idx);         // weitere NCN-Bytes (z. B. Antwort) nachtakten
            break;
        }
        case SSP_CPSR: patch(s.cpsr); break;
        case SSP_IMSC: patch(s.imsc); break;
        case SSP_ICR:  s.ris &= ~static_cast<uint32_t>(val) << lane; break;
        default: break;
    }
}

// =========================================================================
// I²C0 — echte Bridge auf RP2350-Hardware-I²C (i2c0/i2c1), konfigurierbar.
//
// Wir bilden die LPC-I²C-Master-Statemachine (CONSET STA/STO/SI/AA/I2EN +
// STAT-Codes) auf SDK-Transfers ab:
//   • Schreib-Transaktionen werden gepuffert und beim STOP bzw. beim
//     wiederholten START (nostop=true) auf den Bus geschrieben.
//   • Lese-Transaktionen lesen Byte für Byte direkt über den Controller in
//     einer Bus-Transaktion; AA=0 kennzeichnet das letzte Byte (mit STOP).
//
// Wie beim LPC setzt jeder Zustandswechsel SI; der nächste Schritt beginnt,
// wenn der Gast SI löscht. Das gilt im Interrupt- wie im Polling-Modus (sblib
// pollt SI ohne Timeout – ohne SI hing jede Übertragung für immer).
//
// Ist die Bridge nicht aktiviert/initialisiert, meldet das Modell START und
// danach NAK auf die Adresse (0x20/0x48), damit Apps ohne Slave weiterlaufen.
//
// Bekannte Grenze: Adress-ACK bei reinen Schreib-Transaktionen wird optimi-
// stisch (0x18/0x28) gemeldet; das echte NAK-Ergebnis steht erst beim Flush
// (STOP/RepStart) fest. Reine Bus-Scans über Schreibzugriffe erkennen daher
// fehlende Slaves erst verzögert; Lese-basierte Probes funktionieren korrekt.
// =========================================================================
struct I2cModel {
    uint32_t conset, conclr, stat, dat;
    // Bridge-Transaktionszustand
    uint8_t  addr7;       // 7-Bit-Slave-Adresse der aktuellen Transaktion
    bool     is_read;     // Richtung
    bool     in_txn;      // START gesendet, noch kein STOP
    bool     pending;     // SI wurde gelöscht, Hardware-Schritt steht an
    bool     addr_done;   // Adressbyte verarbeitet
    bool     rfirst;      // nächstes gelesenes Byte ist das erste der Transaktion
    uint8_t  wbuf[64];    // Puffer für Schreibdaten
    uint8_t  wlen;
};
I2cModel g_i2c{};

// CONSET/CONCLR-Bits
constexpr uint32_t I2C_AA   = 0x04u;
constexpr uint32_t I2C_SI   = 0x08u;
constexpr uint32_t I2C_STO  = 0x10u;
constexpr uint32_t I2C_STA  = 0x20u;
constexpr uint32_t I2C_I2EN = 0x40u;

i2c_inst_t* g_i2c_hw    = nullptr;   // nullptr → Bridge inaktiv (Stub)
bool        g_i2c_ready = false;

void i2c_bridge_init() {
    g_i2c_hw    = nullptr;
    g_i2c_ready = false;
    if (!config::i2c_bridge_enabled()) return;
    int sda = config::i2c_bridge_sda_pin();
    int scl = config::i2c_bridge_scl_pin();
    if (sda < 0 || scl < 0) return;
    g_i2c_hw = config::i2c_bridge_instance() ? i2c1 : i2c0;
    i2c_init(g_i2c_hw, config::i2c_bridge_hz());
    gpio_set_function(static_cast<uint>(sda), GPIO_FUNC_I2C);
    gpio_set_function(static_cast<uint>(scl), GPIO_FUNC_I2C);
    gpio_pull_up(static_cast<uint>(sda));
    gpio_pull_up(static_cast<uint>(scl));
    g_i2c_ready = true;
}

// Schreibpuffer auf den Bus schieben. nostop=true hält den Bus für einen
// folgenden Repeated START offen. Liefert false bei NAK/Timeout.
bool i2c_flush_write(bool nostop) {
    uint8_t n = g_i2c.wlen;
    g_i2c.wlen = 0;
    if (n == 0) return true;
    if (!g_i2c_ready) return false;
    int r = i2c_write_timeout_us(g_i2c_hw, g_i2c.addr7, g_i2c.wbuf, n,
                                 nostop, 5000u * (n + 1u));
    return r == n;
}

// Ein Byte direkt über den DW-I²C-Controller lesen. Anders als
// i2c_read_timeout_us() schaltet das den Controller zwischen den Bytes nicht
// ab und schickt keinen Repeated START: alle Bytes einer LPC-Lese-
// transaktion bleiben eine Bus-Transaktion (wichtig z. B. für SHT4x).
bool i2c_hw_read_byte(bool last, uint8_t& out) {
    if (!g_i2c_ready) return false;
    i2c_hw_t* hw = i2c_get_hw(g_i2c_hw);
    bool first = g_i2c.rfirst;
    g_i2c.rfirst = false;
    if (first && (hw->tar & 0x3FFu) != g_i2c.addr7) {
        hw->enable = 0;
        hw->tar    = g_i2c.addr7;
        hw->enable = 1;
    }
    hw->data_cmd = bool_to_bit(first && g_i2c_hw->restart_on_next) << I2C_IC_DATA_CMD_RESTART_LSB |
                   bool_to_bit(last) << I2C_IC_DATA_CMD_STOP_LSB |
                   I2C_IC_DATA_CMD_CMD_BITS;
    uint64_t deadline = time_us_64() + 5000u;
    for (;;) {
        if (hw->raw_intr_stat & I2C_IC_RAW_INTR_STAT_TX_ABRT_BITS) {
            (void)hw->clr_tx_abrt;           // Abbruch (z. B. Adress-NAK), STOP kam von der HW
            g_i2c_hw->restart_on_next = false;
            return false;
        }
        if (hw->rxflr) {
            out = static_cast<uint8_t>(hw->data_cmd & 0xFFu);
            g_i2c_hw->restart_on_next = !last;
            return true;
        }
        if (time_us_64() > deadline) {
            hw->enable = 0;                  // Controller zurücksetzen
            hw->enable = 1;
            g_i2c_hw->restart_on_next = false;
            return false;
        }
    }
}

// Lesetransaktion ohne abschließendes STOP-Byte beenden (Gast setzt STO,
// bevor das letzte Byte mit AA=0 gelesen wurde).
void i2c_hw_release() {
    if (!g_i2c_ready || !g_i2c_hw->restart_on_next) return;
    i2c_hw_t* hw = i2c_get_hw(g_i2c_hw);
    hw_set_bits(&hw->enable, I2C_IC_ENABLE_ABORT_BITS);
    uint64_t deadline = time_us_64() + 2000u;
    while ((hw->enable & I2C_IC_ENABLE_ABORT_BITS) && time_us_64() < deadline) {}
    (void)hw->clr_tx_abrt;
    g_i2c_hw->restart_on_next = false;
}

void i2c_reset_txn() {
    g_i2c.in_txn    = false;
    g_i2c.pending   = false;
    g_i2c.addr_done = false;
    g_i2c.wlen      = 0;
    g_i2c.stat      = 0xF8u;
}

// Neuer Zustand: STAT setzen, SI setzen, ggf. Interrupt.
void i2c_set_state(uint32_t code) {
    g_i2c.stat    = code;
    g_i2c.conset |= I2C_SI;
    if (g_i2c.conset & I2C_I2EN) irq_inject::pend(lpc_irq::I2C0);
}

// Hardware-Schritt. Wie beim LPC handelt die Hardware nur bei SI=0: START aus
// dem Ruhezustand sofort, sonst einmal nach jedem Löschen von SI.
void i2c_step() {
    if (!(g_i2c.conset & I2C_I2EN) || (g_i2c.conset & I2C_SI)) return;
    const bool sta = (g_i2c.conset & I2C_STA) != 0;
    const bool sto = (g_i2c.conset & I2C_STO) != 0;

    if (!g_i2c.in_txn) {
        if (sto) g_i2c.conset &= ~I2C_STO;
        if (sta) {
            g_i2c.in_txn    = true;
            g_i2c.addr_done = false;
            i2c_set_state(0x08u);
        }
        return;
    }
    if (!g_i2c.pending) return;
    g_i2c.pending = false;

    if (sto) {
        if (g_i2c.addr_done) {
            if (g_i2c.is_read) i2c_hw_release();
            else               i2c_flush_write(/*nostop=*/false);
        }
        g_i2c.conset &= ~I2C_STO;           // STO ist selbstlöschend
        i2c_reset_txn();
        if (sta) {                           // STOP + START
            g_i2c.in_txn = true;
            i2c_set_state(0x08u);
        }
        return;
    }
    if (sta) {                               // Repeated START
        bool ok = true;
        if (g_i2c.addr_done && !g_i2c.is_read) ok = i2c_flush_write(/*nostop=*/true);
        g_i2c.addr_done = false;
        // Die gepufferten Schreibdaten wurden erst jetzt gesendet: ein NAK
        // darauf als "Daten-NAK" melden, damit der Gast abbricht.
        i2c_set_state(ok ? 0x10u : 0x30u);
        return;
    }

    switch (g_i2c.stat) {
        case 0x08u:
        case 0x10u:                          // Adressbyte (SLA+R/W) aus DAT
            g_i2c.addr7     = static_cast<uint8_t>((g_i2c.dat >> 1) & 0x7Fu);
            g_i2c.is_read   = (g_i2c.dat & 1u) != 0;
            g_i2c.addr_done = true;
            g_i2c.wlen      = 0;
            g_i2c.rfirst    = true;
            if (!g_i2c_ready)        i2c_set_state(g_i2c.is_read ? 0x48u : 0x20u);  // kein Slave
            else                     i2c_set_state(g_i2c.is_read ? 0x40u : 0x18u);  // ACK optimistisch
            break;
        case 0x18u:
        case 0x28u:                          // Datenbyte senden (gepuffert)
            if (g_i2c.wlen < sizeof g_i2c.wbuf) g_i2c.wbuf[g_i2c.wlen++] = static_cast<uint8_t>(g_i2c.dat);
            i2c_set_state(0x28u);
            break;
        case 0x40u:
        case 0x50u: {                        // Byte empfangen, AA=0 → letztes Byte
            bool last = (g_i2c.conset & I2C_AA) == 0;
            uint8_t b = 0;
            if (!i2c_hw_read_byte(last, b)) {
                i2c_set_state(0x48u);        // NAK (Adresse oder Slave weg)
            } else {
                g_i2c.dat = b;
                i2c_set_state(last ? 0x58u : 0x50u);
            }
            break;
        }
        default:                             // NAK-/Endzustände: nur STA/STO führen weiter
            break;
    }
}

uint8_t i2c_read_byte(uint32_t addr) {
    uint32_t lane = (addr & 3u) * 8u;
    switch (addr & ~3u) {
        case I2C_CONSET: return static_cast<uint8_t>((g_i2c.conset >> lane) & 0xFFu);
        case I2C_STAT:   return static_cast<uint8_t>((g_i2c.stat   >> lane) & 0xFFu);
        case I2C_DAT:    return static_cast<uint8_t>((g_i2c.dat    >> lane) & 0xFFu);
        default: return 0;
    }
}

void i2c_write_byte(uint32_t addr, uint8_t val) {
    // Alle relevanten Bits liegen im untersten Byte; der Gast schreibt Wörter
    // als 4 Einzelbytes, die oberen Lanes werden ignoriert.
    if ((addr & 3u) != 0u) return;
    uint32_t reg = addr & ~3u;

    if (reg == I2C_DAT) {
        g_i2c.dat = val;
        return;
    }
    if (reg == I2C_CONCLR) {
        bool si_cleared = (g_i2c.conset & I2C_SI) && (val & I2C_SI);
        g_i2c.conset &= ~static_cast<uint32_t>(val);
        if (val & I2C_I2EN) { i2c_reset_txn(); return; }
        if (si_cleared && g_i2c.in_txn) g_i2c.pending = true;
        i2c_step();
        return;
    }
    if (reg == I2C_CONSET) {
        g_i2c.conset |= val;
        i2c_step();
        return;
    }
}

// =========================================================================
// PMU — RAM-Schatten von 4 GP-Registern + PCON. Power-Down-Modi werden
// auf RP2350-PM (sleep_us mit dormant) abgebildet, siehe pm_handle().
// =========================================================================
uint32_t g_pmu[5]{};   // [0]=PCON, [1..4]=GPREG0..3

void pm_handle();

uint8_t pmu_read_byte(uint32_t addr) {
    uint32_t off  = (addr - PMU_BASE) >> 2;
    uint32_t lane = (addr & 3u) * 8u;
    if (off < 5) return static_cast<uint8_t>((g_pmu[off] >> lane) & 0xFFu);
    return 0;
}

void pmu_write_byte(uint32_t addr, uint8_t val) {
    uint32_t off  = (addr - PMU_BASE) >> 2;
    uint32_t lane = (addr & 3u) * 8u;
    if (off >= 5) return;
    g_pmu[off] = (g_pmu[off] & ~(0xFFu << lane)) |
                 (static_cast<uint32_t>(val) << lane);
    if (off == 0) pm_handle();
}

// PCON.PM[2:0]: 0=sleep, 1=deep-sleep, 2=power-down, 3=deep-power-down.
// RP2350 erlaubt: WFI (sleep), Sleep-Mode (clock-gated), Dormant (DPD-ähnlich).
void pm_handle() {
    uint32_t pm = g_pmu[0] & 0x7u;
    switch (pm) {
        case 0: /* nothing — Guest macht WFI selbst */ break;
        case 1: /* deep-sleep — schon WFI; Marker setzen */ g_pmu[0] |= 0x800u; break;
        case 2: /* power-down — wir stoppen die meisten RP-Clocks erst beim WFI im Guest */
                g_pmu[0] |= 0x800u; break;
        case 3: /* deep-power-down — vom Guest aus nicht im Emulator zulässig */
                g_pmu[0] |= 0x800u; break;
    }
}

// Wird vom CLI/Run-Loop nach einem Guest-WFI aufgerufen, falls PM-Modus
// das verlangt. RP2350: clocks_hw->sleep_en* maskieren und WFI im Host.
// Aufwachen via beliebigem IRQ.
extern "C" void peripherals_lowpower_idle() {
    if ((g_pmu[0] & 0x7u) >= 2) {
        // Tief: Clocks heruntersetzen, dann WFI auf Host-Seite.
        clocks_hw->sleep_en0 = 0;
        clocks_hw->sleep_en1 = 0;
        scb_hw->scr |= M33_SCR_SLEEPDEEP_BITS;
        __asm volatile ("wfi");
        scb_hw->scr &= ~M33_SCR_SLEEPDEEP_BITS;
        clocks_hw->sleep_en0 = ~0u;
        clocks_hw->sleep_en1 = ~0u;
    } else {
        __asm volatile ("wfi");
    }
}

// --- Zustand für generischen MMIO-Schatten (siehe unten) ---
struct ShadowEntry { uint32_t addr; uint8_t val; bool used; };
constexpr uint32_t SHADOW_SLOTS = 1024;
ShadowEntry g_mmio_shadow[SHADOW_SLOTS]{};

} // namespace

// --- Diagnose: PC-Sampling-Profiler auf Core1 (CLI 'ct prof') ---------------
// Ein TIMER0-Alarm ist per EPPB-NMI-Maske auf Core1 als NMI verdrahtet und
// unterbricht damit auch Traps, SysTick-Shim und Capture-Alarm (alle Prio 0).
// Jede Probe: (Exception-Nummer << 24) | PC[23:0] in g_diag_buf.
uint32_t g_diag_buf[1000];
volatile uint32_t g_prof_n = 0, g_prof_max = 0, g_prof_period = 13;
volatile bool g_prof_ct_only = false;
namespace { int s_prof_alarm = -1; uint32_t s_prof_lfsr = 1; }
extern "C" void __not_in_flash_func(prof_nmi_c)(const uint32_t* f) {
    timer_hw->intr = 1u << s_prof_alarm;
    const uint32_t n = g_prof_n;
    if (n >= g_prof_max) return;
    s_prof_lfsr = s_prof_lfsr * 1103515245u + 12345u;
    // Optional nur im injizierten Handler eines Capture-Timers (Bus-Handler).
    if (g_prof_ct_only && !ct_active_capture_handler()) {
        timer_hw->alarm[s_prof_alarm] = timer_hw->timerawl + 5u;
        return;
    }
    g_diag_buf[n] = ((f[7] & 0xFFu) << 24) | (f[6] & 0x00FF'FFFFu);
    g_prof_n = n + 1;
    s_prof_lfsr = s_prof_lfsr * 1103515245u + 12345u;
    timer_hw->alarm[s_prof_alarm] = timer_hw->timerawl + g_prof_period + ((s_prof_lfsr >> 16) & 7u);
}
extern "C" __attribute__((naked, section(".time_critical.isr_prof_nmi"))) void isr_prof_nmi() {
    __asm volatile (
        "tst   lr, #4      \n"
        "ite   eq          \n"
        "mrseq r0, msp     \n"
        "mrsne r0, psp     \n"
        "b     prof_nmi_c  \n"
    );
}
namespace {
void prof_install(uint32_t* vtable) {
    if (s_prof_alarm < 0) {
        s_prof_alarm = hardware_alarm_claim_unused(false);
        if (s_prof_alarm < 0) return;
    }
    vtable[2] = reinterpret_cast<uint32_t>(&isr_prof_nmi);
    __dsb();
    hw_set_bits(&timer_hw->inte, 1u << s_prof_alarm);
    eppb_hw->nmi_mask[0] |= 1u << (TIMER0_IRQ_0 + static_cast<uint32_t>(s_prof_alarm));
}
}
namespace peripherals {
void prof_start(uint32_t period_us, uint32_t n, bool ct_only) {
    if (s_prof_alarm < 0) return;
    g_prof_ct_only = ct_only;
    g_prof_n = 0; g_prof_period = period_us ? period_us : 13u;
    g_prof_max = n > 1000u ? 1000u : n;
    timer_hw->alarm[s_prof_alarm] = timer_hw->timerawl + g_prof_period;
}
}

namespace peripherals {

void init() {
    live_map_poll(true);   // vor reset(): die Pin-Tabelle wird dort schon gebraucht
    reset();
    uart_hw_boot_init();   // uart0/uart1 EINMALIG (Core0) aus dem Reset holen
    i2c_bridge_init();
    spi_bridge_init();
    adc_bridge_init();
    ct_bridge_init();
    ncn5130::init();
    ncn_bridge_init();
    live_map_poll(true);   // Bridges belegen ggf. Pads
}

void i2c_bridge_reinit() { i2c_bridge_init(); live_map_poll(true); }
void spi_bridge_reinit() { spi_bridge_init(); live_map_poll(true); }
void temp_poll() { temp_poll_impl(); }
bool chip_temp(int32_t& cur, int32_t& mn, int32_t& mx) {
    cur = g_temp_cur; mn = g_temp_min; mx = g_temp_max;
    return cur != INT32_MIN;
}
void adc_bridge_reinit() { adc_bridge_init(); live_map_poll(true); }
void ct_bridge_reinit()  { ct_bridge_init(); live_map_poll(true); }
void ncn_bridge_reinit() { ncn_bridge_init(); }

void reset() {
    std::memset(g_gpio, 0, sizeof g_gpio);
    g_gpio_irq_primed = false;
    g_pin_irq_dirty = true;
    // IOCON-Resetwerte (UM10398 Kap. 7.4): Pin-Register 0xD0 (FUNC=0, Pull-up),
    // I2C-Pins PIO0_4/PIO0_5 (0x030/0x034) 0x00, Pin-Lokalisierung ab 0x0B0 = 0.
    std::memset(g_iocon, 0, sizeof g_iocon);
    for (uint32_t off = 0; off <= 0x0ACu; off += 4)
        if (off != 0x030u && off != 0x034u) g_iocon[off] = 0xD0u;
    g_systick_load = g_systick_val = g_systick_ctrl = 0;
    g_systick = {};
    g_systick.last_us = fast_time_us();
    g_systick_collector = {0, {0,0,0,0}, 0};
    systick_program_hw();   // realen Core1-SysTick (Host-Zeitbasis) neu setzen (falls Core1)
    g_syspllctrl   = 0;
    g_syspllclksel = 0;
    g_mainclksel   = 0;
    g_sysahbclkdiv = 1;
    g_sysahbclkctrl = 0x3F;
    g_uartclkdiv   = 0;
    g_pdruncfg     = 0xFFFF;
    g_bodctrl      = 0;
    g_current_hz   = 12'000'000;
    g_syscon_collector = {0, {0,0,0,0}, 0};
    g_pll_reconfig_pending = false;
    g_stats = {};
    g_uart0 = {};
    g_uart0.fdr = 0x10;
    g_uart0_rx_signaled = false;
    g_uart0_tx_gpio = -1;   // UART0-Pin-Routing bei Guest-(Neu)start zuruecksetzen
    g_uart0_rx_gpio = -1;
    for (auto& c : g_ct) c = {};
    g_ct[0].is32 = false; g_ct[0].irq_num = lpc_irq::CT16B0;
    g_ct[1].is32 = false; g_ct[1].irq_num = lpc_irq::CT16B1;
    g_ct[2].is32 = true;  g_ct[2].irq_num = lpc_irq::CT32B0;
    g_ct[3].is32 = true;  g_ct[3].irq_num = lpc_irq::CT32B1;
    for (auto& c : g_ct) {
        c.cap_pin = -1;
        for (auto& mp : c.mat_pin) mp = -1;
        c.pio_handle    = -1;
        c.pio_have_prev = false;
        c.pio_dir_rising = false;   // Idle high → erste Flanke fallend
        for (auto& h : c.tx_handle) h = -1;
        for (auto& h : c.tx_spare) h = -1;
    }

    g_wdt = {};
    g_wdt.tc = 0xFF;
    g_wdt.tv = 0xFF;
    g_wdt.wdt_clk_hz = 500'000;     // ≈ WDOSC default
    g_adc = {};
    for (auto& s : g_ssp) s = {};
    g_ssp[0].irq_num = lpc_irq::SSP0;
    g_ssp[1].irq_num = lpc_irq::SSP1;
    g_i2c = {};
    g_i2c.stat = 0xF8u;
    i2c_reset_txn();
    std::memset(g_pmu, 0, sizeof g_pmu);
    g_start_aprp = g_start_erp = g_start_srp = 0;
    g_start_primed = false;
    std::memset(g_mmio_shadow, 0, sizeof g_mmio_shadow);
}

// Reset der Gast-sichtbaren Peripherie bei jedem Gast-(Neu)start (Core1), wie
// ein echter LPC-Reset: Register, IOCON, GPIO (alle Pins Eingang), Timer, UART,
// WDT, Start-Logik. Erhalten bleiben die Host-seitigen Bridge-Ressourcen der
// Timer (Capture-/Match-Pins, PIO-Handles) und die Statistik. Frueher lief
// reset() nur beim RP2350-Boot -> ein Gast-Neustart erbte Timer-/UART-/GPIO-
// Zustaende und vNVIC-Freigaben des vorigen Laufs (Geister-IRQs vor der Init).
void guest_reset() {
    CtModel keep[4];
    std::memcpy(keep, g_ct, sizeof keep);
    const Stats st = g_stats;
    reset();
    g_stats = st;
    for (int t = 0; t < 4; ++t) {
        CtModel& c = g_ct[t];
        c.cap_pin    = keep[t].cap_pin;
        c.cap_last   = keep[t].cap_last;
        c.pio_handle = keep[t].pio_handle;
        c.pio_rate   = keep[t].pio_rate;
        c.tx_rate    = keep[t].tx_rate;
        for (int m = 0; m < 4; ++m) {
            c.mat_pin[m]   = keep[t].mat_pin[m];
            c.tx_handle[m] = keep[t].tx_handle[m];
            c.tx_spare[m]  = keep[t].tx_spare[m];
            if (c.tx_handle[m] >= 0) pio_glue::tx_cancel(c.tx_handle[m]);   // alten Pulsplan verwerfen
            if (c.mat_pin[m] >= 0 && c.tx_handle[m] < 0)
                gpio_put(static_cast<uint>(c.mat_pin[m]), false);
        }
    }
    for (uint8_t i = 0; i < config::LPC_PIN_COUNT; ++i)
        apply_gpio_to_hw(i, /*out=*/false, /*level=*/false);
}

// Bridge zum Emulator: WDT-Reset wird drüben asynchron behandelt.
extern "C" void peripherals_wdt_reset_guest() {
    emulator::request_guest_reset();
}

void __not_in_flash_func(on_post_write_hook)() {
    if (g_in_post_hook) return;
    g_in_post_hook = true;
    if (g_ct_dirty) {
        const uint32_t dirty = g_ct_dirty;
        g_ct_dirty = 0;
        for (uint32_t i = 0; i < 4; ++i) {
            if (!(dirty & (1u << i))) continue;
            ct_update_pwm(g_ct[i]);   // MRm-/PWMC-Schreibzugriff kann den PWM-Pegel aendern
            ct_tx_schedule_all(g_ct[i]);
        }
        // Timer-Konfiguration geaendert (Enable/MCR/MR ...) -> Host-SysTick-
        // "Alarm" neu berechnen, damit ein (ggf. Sub-ms-)Match-Interrupt
        // rechtzeitig einen Wakeup bekommt, auch wenn der Gast danach in
        // __WFI() idlet (und selbst wenn der Gast den SysTick nicht nutzt).
        // Im Bus-Handler erst beim Ruecksprung (ct_note_returned): seine Traps
        // schreiben das Modell ohnehin fort, Matches sieht er beim IR-Lesen.
        if (g_ct_dl_dirty && !ct_active_capture_handler()) { g_ct_dl_dirty = false; systick_program_hw(); }
    }
    if (g_pll_reconfig_pending) {
        g_pll_reconfig_pending = false;
        uint32_t target = recompute_target_hz();
        retarget_rp2350_clock(target);
    }
    g_in_post_hook = false;
}

uint32_t current_cpu_hz() { return g_current_hz; }

// =========================================================================
// A) Generischer Schatten für NICHT modellierte MMIO-Adressen.
// Unbekannte Schreibzugriffe landen hier statt im Watchdog-Reset; Rücklesen
// bleibt konsistent. Damit kann KEIN Programm mehr an einer nicht
// modellierten Peripherie abstürzen — es verliert dort nur die Funktion.
// Direkt-gemappte Tabelle (Kollision = Overwrite), ausreichend für die
// üblichen Konfig-Register-Rücklesemuster. (Datendefinition siehe oben.)
// =========================================================================
inline uint32_t __not_in_flash_func(shadow_slot)(uint32_t addr) {
    return (addr * 2654435761u) >> 22;   // 32→10 Bit
}
void __not_in_flash_func(shadow_store)(uint32_t addr, uint8_t val) {
    ShadowEntry& e = g_mmio_shadow[shadow_slot(addr)];
    e.addr = addr; e.val = val; e.used = true;
}
bool __not_in_flash_func(shadow_load)(uint32_t addr, uint8_t& out) {
    const ShadowEntry& e = g_mmio_shadow[shadow_slot(addr)];
    if (e.used && e.addr == addr) { out = e.val; return true; }
    return false;
}

// =========================================================================
// GPIO-Eingänge: echte RP2350-Pins lesen (für Input-konfigurierte LPC-Pins).
// Output-Pins kommen weiter aus dem Schatten g_gpio[].data.
// =========================================================================
// Cache: welche LPC-Eingaenge auf welchem RP-GPIO liegen (Pinmap abzueglich der
// von Bridges belegten Pads). Die Pruefung pro Pin (bridge_owns_gpio mit vielen
// Config-Abfragen) war pro Trap x 4 Byte x 48 Pins der groesste Einzelposten der
// Trap-Dauer. Neuaufbau alle 50 ms auf Core0 (live_map_poll) in den freien
// von zwei Puffern, danach Umschalten - Pinmap-/Config-Aenderungen wirken damit
// spaetestens nach 50 ms. Frueher baute Core1 die Tabelle selbst im Trap
// (Config-Abfragen aus dem Flash): alle 50 ms ein Trap von 20-60 us, der die
// Zustellung des KNX-Bit-Timer-Interrupts verzoegerte.
struct LiveMap {
    uint8_t n[4];                  // Anzahl gemappter Eingaenge je Port
    uint8_t pin[4][12];            // LPC-Pinnummer
    uint8_t gpio[4][12];           // RP-GPIO
    int8_t  any[48];               // RP-GPIO je LPC-Pin (auch Ausgaenge), -1 = keiner/Bridge
};
LiveMap g_live_buf[2]{};
volatile uint32_t g_live_idx = 0;     // aktiver Puffer (Core1 liest nur diesen)
uint32_t g_live_built_us = 0;

// LPC-Pins der Timer-Capture-/Match-Funktionen (UM10398 Tab. "Pin description"),
// Index = CT16B0, CT16B1, CT32B0, CT32B1; 0xFF = Funktion nicht vorhanden.
constexpr uint8_t NO_PIN = 0xFFu;
constexpr uint8_t CT_CAP0_LPC[4] = {
    lpc_pin_idx(0, 2), lpc_pin_idx(1, 8), lpc_pin_idx(1, 5), lpc_pin_idx(1, 0) };
constexpr uint8_t CT_MAT_LPC[4][4] = {
    { lpc_pin_idx(0, 8), lpc_pin_idx(0, 9), lpc_pin_idx(0, 10), NO_PIN },
    { lpc_pin_idx(1, 9), lpc_pin_idx(1, 10), NO_PIN, NO_PIN },
    { lpc_pin_idx(1, 6), lpc_pin_idx(1, 7), lpc_pin_idx(0, 1), lpc_pin_idx(0, 11) },
    { lpc_pin_idx(1, 1), lpc_pin_idx(1, 2), lpc_pin_idx(1, 3), lpc_pin_idx(1, 4) },
};

// RP-GPIO, dessen Pegel ein GPIODATA-Lesezugriff auf einen Capture-/Match-Pin
// liefern muss. Am LPC zeigt GPIODATA den Pin-Pegel unabhaengig von der IOCON-
// Funktion. Frueher lieferte P1_8 (EIB_IN = CT16B1_CAP0) nur den Schattenwert:
// sblibs Spike-Filter im Timer-IRQ (wartet auf "Pin high ODER TC+3") kam dann
// nur noch ueber den TC heraus und hing fuer immer, sobald der TC stand
// (Timer aus bzw. MR2=1 mit Reset -> TC 0/1).
int bridge_readback_gpio(uint8_t lpc) {
    for (int t = 0; t < 4; ++t) {
        if (CT_CAP0_LPC[t] == lpc && config::ct_capture_pin(t) >= 0)
            return config::ct_capture_pin(t);
        for (int m = 0; m < 4; ++m)
            if (CT_MAT_LPC[t][m] == lpc && config::ct_match_pin(t, m) >= 0)
                return config::ct_match_pin(t, m);
    }
    return -1;
}

// GPIODATA-Sicht auf die CAP0-Pins. Der Gast-Handler laeuft im Emulator
// einige 10 us (mit Capture-Queue bis ms) nach der Flanke. Laese er den Pin
// dann live, waere ein 35-us-KNX-Bit oft schon vorbei und sblibs Spike-Filter
// ("Pin wieder high, bevor TC um 3 weiter ist" -> Stoerung) verwuerfe das Bit.
// Daher: bis CAP_VIEW_US nach dem Zustellen eines Captures den Pegel NACH der
// erfassten Flanke melden (fallend -> low, wie die fruehere Schattensicht),
// danach den echten Pegel. So endet der Spike-Filter auch dann, wenn der TC
// nicht mehr um 3 weiterkommt (Timer aus / MR2=1 mit Reset), spaetestens
// CAP_VIEW_US nach der letzten Zustellung, sobald der Bus ruht (high).
constexpr uint64_t CAP_VIEW_US = 1000u;

inline uint32_t __not_in_flash_func(ct_cap_pin_view)(uint32_t port, uint32_t data) {
    for (int t = 0; t < 4; ++t) {
        const CtModel& c = g_ct[t];
        if (c.cap_pin < 0) continue;
        const uint8_t lpc = CT_CAP0_LPC[t];
        if (lpc / 12u != port) continue;
        if (fast_time_us() - c.cap_deliv_us >= CAP_VIEW_US) continue;
        const uint32_t bit = 1u << (lpc % 12u);
        const bool rise_only = (c.ccr & 0x3u) == 0x1u;
        data = rise_only ? (data | bit) : (data & ~bit);
    }
    return data;
}

void live_map_build(LiveMap& lm) {
    const auto& pm = config::pin_map();
    for (uint32_t port = 0; port < 4; ++port) {
        uint8_t k = 0;
        for (uint8_t pin = 0; pin < 12; ++pin) {
            const uint8_t lpc = lpc_pin_idx(static_cast<uint8_t>(port), pin);
            int g = (lpc < config::LPC_PIN_COUNT) ? pm.lpc_to_rp[lpc] : -1;
            if (g >= 0 && bridge_owns_gpio(g)) g = -1;
            lm.any[port * 12u + pin] = static_cast<int8_t>(g);
            // Capture-/Match-Pin der Bridge: nur lesen (any bleibt -1, das
            // GPIO-Modell treibt das Pad nie).
            if (g < 0) g = bridge_readback_gpio(lpc);
            if (g < 0) continue;
            lm.pin[port][k] = pin; lm.gpio[port][k] = static_cast<uint8_t>(g); ++k;
        }
        lm.n[port] = k;
    }
}

inline const LiveMap& live_map() { return g_live_buf[g_live_idx & 1u]; }

// Alle vier Ports mit einem Pad-Zugriff: Eingaenge live, Ausgaenge aus dem Schatten.
void __not_in_flash_func(gpio_live_all)(uint32_t live[4]) {
    const LiveMap& g_live = live_map();
    const uint64_t in = gpio_get_all64();
    for (uint32_t port = 0; port < 4; ++port) {
        uint32_t data = g_gpio[port].data;
        const uint32_t dir = g_gpio[port].dir;
        for (uint8_t k = 0; k < g_live.n[port]; ++k) {
            const uint8_t pin = g_live.pin[port][k];
            if ((dir >> pin) & 1u) continue;               // Output -> Schatten
            const uint32_t lvl = static_cast<uint32_t>((in >> g_live.gpio[port][k]) & 1u);
            data = (data & ~(1u << pin)) | (lvl << pin);
        }
        live[port] = data;   // Interrupt-Flanken: echter Pegel
    }
}

int __not_in_flash_func(lpc_out_gpio)(uint8_t lpc) {
    return (lpc < 48) ? live_map().any[lpc] : -1;
}

// Core0 (Hauptloop): Pin-Tabelle alle 50 ms neu aufbauen (bzw. sofort mit
// force) und atomar umschalten.
void live_map_poll(bool force) {
    const uint32_t now = time_us_32();
    if (!force && now - g_live_built_us < 50'000u) return;
    g_live_built_us = now;
    const uint32_t next = (g_live_idx + 1u) & 1u;
    live_map_build(g_live_buf[next]);
    __sync_synchronize();   // Tabelle vollstaendig, bevor Core1 sie sieht
    g_live_idx = next;
}

uint32_t __not_in_flash_func(gpio_live_port_data)(uint32_t port) {
    if (port >= 4) return 0;
    // Nur den angefragten Port: ein Pad-Zugriff, Eingaenge live, Ausgaenge aus dem Schatten.
    const LiveMap& g_live = live_map();
    const uint64_t in = gpio_get_all64();
    uint32_t data = g_gpio[port].data;
    const uint32_t dir = g_gpio[port].dir;
    for (uint8_t k = 0; k < g_live.n[port]; ++k) {
        const uint8_t pin = g_live.pin[port][k];
        if ((dir >> pin) & 1u) continue;
        const uint32_t lvl = static_cast<uint32_t>((in >> g_live.gpio[port][k]) & 1u);
        data = (data & ~(1u << pin)) | (lvl << pin);
    }
    return ct_cap_pin_view(port, data);
}

// Wird bei jedem MMIO-Trap aufgerufen: liest echte Eingänge, erkennt Flanken
// und pendet GPIO- und Start-Logik-IRQs. Da der Gast nativ ohne Host-Loop läuft, ist der
// MMIO-Trap der einzige synchrone Injektionspunkt — eine reine WFI-Warteschleife
// ganz ohne MMIO-Zugriff lässt sich so nicht wecken (Architektur-Grenze).
void __not_in_flash_func(sample_pin_interrupts)() {
    // --- Timer-Capture (KNX-Bus-Empfang): Flanken am CAP0-Pin timestampen. ---
    for (auto& c : g_ct) ct_sample_capture(c);

    // Ohne freigegebenen GPIO- oder Start-Logik-Interrupt gibt es nichts
    // auszuwerten (spart das Einlesen aller Pins je Trap). Die Flanken-Basis
    // wird beim spaeteren Freigeben neu aufgenommen (primed=false), damit keine
    // veralteten Pegel als Flanke erscheinen.
    if (!(g_gpio[0].ie | g_gpio[1].ie | g_gpio[2].ie | g_gpio[3].ie) && !g_start_erp) {
        g_gpio_irq_primed = false;
        g_start_primed    = false;
        return;
    }
    uint32_t live[4];
    gpio_live_all(live);

    // GPIO-/Start-Logik nur auswerten, wenn sich Pegel oder deren Register
    // geaendert haben (sonst ergibt sich exakt dasselbe Ergebnis).
    static uint32_t s_prev_live[4] = {0xFFFF'FFFFu, 0, 0, 0};
    if (!g_pin_irq_dirty && std::memcmp(s_prev_live, live, sizeof s_prev_live) == 0) return;
    std::memcpy(s_prev_live, live, sizeof s_prev_live);
    g_pin_irq_dirty = false;

    // --- LPC111x-GPIO-Interrupts: Port n -> IRQ PIO_n (EINT0..3 = IRQ 31..28).
    if (!g_gpio_irq_primed) {
        for (uint32_t p = 0; p < 4; ++p) g_gpio[p].prev_live = live[p] & 0xFFFu;
        g_gpio_irq_primed = true;
    }
    for (uint32_t p = 0; p < 4; ++p) {
        GpioPort& g = g_gpio[p];
        const uint32_t cur  = live[p] & 0xFFFu;
        const uint32_t rose = cur & ~g.prev_live;
        const uint32_t fell = ~cur & g.prev_live & 0xFFFu;
        g.prev_live = cur;
        const uint32_t edge_pins = ~g.is & 0xFFFu;
        const uint32_t edge_hit  = edge_pins &
            ((g.ibe & (rose | fell)) | (~g.ibe & ((g.iev & rose) | (~g.iev & fell))));
        const uint32_t level_act = g.is & ((g.iev & cur) | (~g.iev & ~cur)) & 0xFFFu;
        // Flanken-Bits bleiben bis IC stehen; Pegel-Bits folgen dem Pegel.
        g.ris = (g.ris & edge_pins) | edge_hit | level_act;
        const uint32_t mis = g.ris & g.ie;
        g.mis_signaled &= mis;
        if (mis & ~g.mis_signaled) {
            g.mis_signaled = mis;
            irq_inject::pend(static_cast<uint8_t>(lpc_irq::EINT0 - p));
        }
    }

    // --- Start-Logik: PIO0_0..11 -> Bit 0..11, PIO1_0 -> Bit 12 -> IRQ 0..12.
    const uint32_t start_cur = (live[0] & 0xFFFu) | ((live[1] & 1u) << 12);
    if (!g_start_primed) { g_start_prev = start_cur; g_start_primed = true; }
    const uint32_t s_rose = start_cur & ~g_start_prev;
    const uint32_t s_fell = ~start_cur & g_start_prev & START_MASK;
    g_start_prev = start_cur;
    const uint32_t s_hit = g_start_erp &
        ((g_start_aprp & s_rose) | (~g_start_aprp & s_fell));
    if (s_hit) {
        g_start_srp |= s_hit;
        for (uint8_t n = 0; n <= 12; ++n)
            if (s_hit & (1u << n)) irq_inject::pend(n);
    }
}

// Treibt die zeitbasierten Modelle (CT16/CT32, WWDT) weiter und pendet
// fällige IRQs. ct_advance/wdt_advance/g_ct/g_wdt liegen im anonymen
// Namespace oben, sind in dieser TU aber sichtbar.
void __not_in_flash_func(poll_timed_sources)() {
    // Erst Flanken aus der PIO-FIFO einreihen, DANN fortschreiben: sonst meldet
    // ct_advance einen Match (sblib: Inter-Char-Timeout MR2), obwohl die naechste
    // Startflanke schon vorher kam und nur noch nicht abgeholt war. Der Gast sah
    // dann Telegrammende mitten im Telegramm -> zwei ungueltige Teile, kein ACK
    // (v. a. T_ACKs der Gegenstelle -> 3 s Wiederholung, Download-Abbruch).
    for (auto& c : g_ct) { ct_sample_capture(c); ct_advance(c); }
    wdt_advance();
    systick_advance();
    ncn5130::poll();   // virtueller NCN5130: TX-Abschluss/L_Data.con (Core1)
    ssp_ncn_pump(0); ssp_ncn_pump(1);   // NCN-Bytes als SPI-Master zum Gast takten
    // UART0-RX-Interrupt (initialer Trigger): liegen Empfangsdaten vor und hat
    // der Gast den RBR-IRQ aktiviert (IER Bit0), UART0-IRQ penden. Laeuft auf
    // Core1 (via SysTick-Shim/WFI-Loop). Nach dem ersten Byte haelt sich die
    // Auslieferung ueber das Re-Pend im RBR-Read selbst am Laufen (dort ohne
    // ~1-ms-Latenz). Deckt CDC-Kopplung (Ring) UND HW-uart0 ab.
    if (g_uart0.ier & 0x01u) {
        bool have = config::uart0_cdc_enabled()
                        ? !ring_empty(g_uart0_rx)
                        : (g_uart0.hw && uart_is_readable(g_uart0.hw));
        // LEVEL-Halten: nur bei der Flanke "keine Daten -> Daten" EINMAL penden.
        // Liegen die Daten weiter an (Gast noch nicht gedraint), NICHT erneut
        // penden (sonst RX-IRQ-Sturm -> Thread-Starvation). Sind keine Daten da,
        // fuer die naechste Zustellung neu scharf machen.
        if (have) {
            if (!g_uart0_rx_signaled) {
                ++g_uart0_rx_irq_pends;
                irq_inject::pend(lpc_irq::UART0);
                g_uart0_rx_signaled = true;
            }
        } else {
            g_uart0_rx_signaled = false;
        }
    }
}

bool capture_armed() {
    // Nur Software-Capture braucht enges Polling. PIO-Capture puffert Flanken
    // in der FIFO und braucht kein tight-loop → erlaubt die 50-µs-Pause.
    for (auto& c : g_ct)
        if (c.cap_pin >= 0 && (c.ccr & 0x3u) && c.pio_handle < 0) return true;
    return false;
}

// Einmal pro Trap (vor den Byte-Zugriffen) aufgerufen: Pin-Interrupts und
// Capture abtasten. Frueher geschah das in JEDEM mmio_read8/write8, also 4x je
// 32-Bit-Zugriff.
uint64_t g_samp_cyc_sum = 0; uint32_t g_samp_n = 0, g_samp_max = 0;
void __not_in_flash_func(begin_access)() {
    ++g_trap_epoch;
    // Im Bus-Handler: nur der eigene Timer wird abgetastet, und zwar vor seinem
    // Fortschreiben in ct_read_reg/ct_write_reg (Reihenfolge Flanke vor Match).
    if (ct_active_capture_handler()) return;
    const uint32_t t0 = cyccnt();
    sample_pin_interrupts();
    const uint32_t d = cyccnt() - t0;
    g_samp_cyc_sum += d; ++g_samp_n; if (d > g_samp_max) g_samp_max = d;
}
void sample_cost(uint32_t& avg_cyc, uint32_t& max_cyc) {
    avg_cyc = g_samp_n ? static_cast<uint32_t>(g_samp_cyc_sum / g_samp_n) : 0u;
    max_cyc = g_samp_max;
}

// Wortzugriff auf CT16/CT32 ohne Byte-Zerlegung (fault.cpp, LDR/STR). false =
// keine Timer-Adresse -> byteweiser Standardpfad.
bool __not_in_flash_func(ct_word_access)(uint32_t addr, bool is_load, uint32_t& value) {
    const uint32_t idx = ct_idx_for(addr);
    if (idx >= 4 || (addr & 3u)) return false;
    const uint32_t reg = addr - ct_base_for(idx);
    g_last_mmio_addr = addr; g_last_mmio_write = !is_load;
    if (is_load) { g_stats.mmio_reads += 4; value = ct_read_reg(idx, reg); }
    else         { g_stats.mmio_writes += 4; ct_write_reg(idx, reg, value, 0xFFFF'FFFFu); }
    return true;
}

// Lesezugriff (Byte/Halbwort/Wort, ausgerichtet) auf den maskierten GPIO-DATA-
// Bereich in EINEM Durchlauf - der byteweise Standardpfad las den Port je Byte
// neu ein (Wort-LDR = 4 Durchlaeufe, ~1400 Takte; sblib digitalRead im
// KNX-Spike-Filter). false = keine GPIO-DATA-Adresse -> Standardpfad.
bool __not_in_flash_func(gpio_data_read)(uint32_t addr, uint32_t size, uint32_t& value) {
    if (addr < GPIO_BASE || addr >= GPIO_PORTS_END || (addr & (size - 1u))) return false;
    const uint32_t port_off = addr - GPIO_BASE;
    const uint32_t port     = port_off / GPIO_PORT_STRIDE;
    const uint32_t local    = port_off % GPIO_PORT_STRIDE;
    if (port >= 4 || local >= GPIO_DATA_END) return false;
    g_stats.mmio_reads += size;
    g_last_mmio_addr = addr; g_last_mmio_write = false;
    const uint32_t mask = (local >> 2) & 0xFFFu;
    const uint32_t data = gpio_live_port_data(port) & mask;
    const uint32_t shift = (addr & 3u) * 8u;
    const uint32_t vmask = (size >= 4u) ? 0xFFFF'FFFFu : ((1u << (size * 8u)) - 1u);
    value = (data >> shift) & vmask;
    return true;
}

bool __not_in_flash_func(mmio_read8)(uint32_t addr, uint8_t& out) {
    ++g_stats.mmio_reads;
    g_last_mmio_addr = addr; g_last_mmio_write = false;

    if (addr >= GPIO_BASE && addr < GPIO_PORTS_END) {
        uint32_t port_off = addr - GPIO_BASE;
        uint32_t port     = port_off / GPIO_PORT_STRIDE;
        uint32_t local    = port_off % GPIO_PORT_STRIDE;
        if (port < 4) {
            if (local < GPIO_DATA_END) {
                // Maskierter DATA-Read: Bits[11:2] der Adresse = Pin-Maske.
                // Eingänge kommen live von echten RP2350-Pins.
                uint32_t mask = (local >> 2) & 0xFFFu;
                uint32_t data = gpio_live_port_data(port) & mask;
                out = static_cast<uint8_t>((data >> ((addr & 3u) * 8u)) & 0xFFu);
                return true;
            }
            if (local >= GPIO_DIR_OFFSET && local < GPIO_DIR_OFFSET + 4) {
                out = static_cast<uint8_t>((g_gpio[port].dir >> ((addr & 3u) * 8u)) & 0xFFu);
                return true;
            }
            const GpioPort& g = g_gpio[port];
            uint32_t v = 0;
            switch (local & ~3u) {
                case GPIO_IS_OFFSET:  v = g.is;  break;
                case GPIO_IBE_OFFSET: v = g.ibe; break;
                case GPIO_IEV_OFFSET: v = g.iev; break;
                case GPIO_IE_OFFSET:  v = g.ie;  break;
                case GPIO_RIS_OFFSET: v = g.ris; break;
                case GPIO_MIS_OFFSET: v = g.ris & g.ie; break;
                default: break;
            }
            out = static_cast<uint8_t>((v >> ((addr & 3u) * 8u)) & 0xFFu);
            return true;
        }
        out = 0; return true;
    }
    if (addr >= IOCON_BASE && addr < IOCON_END) {
        out = g_iocon[addr - IOCON_BASE]; return true;
    }
    if (addr >= SYSCON_BASE && addr < SYSCON_BASE + 0x300) {
        uint32_t aligned = addr & ~3u;
        uint32_t v = syscon_read32(aligned);
        out = static_cast<uint8_t>((v >> ((addr & 3u) * 8)) & 0xFFu);
        return true;
    }
    // SysTick + ICTR/ACTLR-Block (0xE000E000-0xE000E01F): von der MPU getrappt,
    // da SysTick auf dem M33 privilegiert-only ist. Emuliert (systick_read32).
    if (addr >= 0xE000'E000u && addr <= 0xE000'E01Fu) {
        uint32_t v = systick_read32(addr & ~3u);
        out = static_cast<uint8_t>((v >> ((addr & 3u) * 8u)) & 0xFFu);
        return true;
    }
    if (addr >= UART0_BASE && addr < UART0_END) {
        if ((addr & 3u) == 0u) out = uart0_read_reg(addr & ~3u);
        else                   out = 0;
        return true;
    }
    {
        uint32_t idx = ct_idx_for(addr);
        if (idx < 4) {
            uint32_t off = addr - ct_base_for(idx);
            out = ct_read_byte(idx, off);
            return true;
        }
    }
    if (addr >= WDT_BASE && addr < WDT_END) {
        out = wdt_read_byte(addr); return true;
    }
    if (addr >= ADC_BASE && addr < ADC_END) {
        out = adc_read_byte(addr); return true;
    }
    {
        uint32_t idx = ssp_idx_for(addr);
        if (idx < 2) {
            out = ssp_read_byte(idx, addr - ssp_base_for(idx));
            return true;
        }
    }
    if (addr >= I2C_BASE && addr < I2C_END) {
        out = i2c_read_byte(addr); return true;
    }
    if (addr >= PMU_BASE && addr < PMU_END) {
        out = pmu_read_byte(addr); return true;
    }

    // NVIC-Region wird via vnvic getrappt (eigene MPU-Region) — sollte hier
    // nicht ankommen, ist aber als Fallback definiert.
    if (vnvic::is_nvic_addr(addr)) {
        out = vnvic::read8(addr); return true;
    }

    // Unbekannte Adressen: zuletzt geschriebenen Schatten-Wert liefern, sonst
    // 0 — damit Polling-Loops nicht hängen bleiben.
    if (shadow_load(addr, out)) return true;
    out = 0;
    return true;
}

bool __not_in_flash_func(mmio_write8)(uint32_t addr, uint8_t val) {
    ++g_stats.mmio_writes;
    g_last_mmio_addr = addr; g_last_mmio_write = true;

    if (addr >= GPIO_BASE && addr < GPIO_PORTS_END) {
        uint32_t port_off = addr - GPIO_BASE;
        uint32_t port     = port_off / GPIO_PORT_STRIDE;
        uint32_t local    = port_off % GPIO_PORT_STRIDE;
        if (port < 4) {
            if (local < GPIO_DATA_END) {
                // Maskierter DATA-Write (LPC "masked access", UM10398 12.4.1):
                // Adressbits[11:2] sind die 12-bit Pin-Maske; nur Pins mit
                // gesetztem Maskenbit werden aus dem geschriebenen Wert
                // uebernommen. Der Zugriff kommt BYTEWEISE (STR = 4x
                // mmio_write8). Die Maske gilt PRO BYTE: fuer Byte n zaehlen die
                // Maskenbits [n*8 .. n*8+7] und die Wert-Bits an denselben
                // Positionen.
                //
                // FRUEHER wurde die volle 12-bit-Maske auf JEDES Byte angewendet
                // (data = (old & ~mask) | (val<<shift & mask)). Bei einem 32-bit
                // masked-access-Store loeschten dann die hoeherwertigen Null-
                // Bytes das soeben gesetzte Pin-Bit sofort wieder: z. B.
                // digitalWrite(PIO0_7,1) -> Byte0 setzt bit7, Byte1 (=0) macht
                // (old&~0x80)|(0&0x80) und LOESCHT bit7. Ergebnis: Ausgaenge
                // toggelten nie (Pin haing praktisch dauerhaft low; nur das
                // winzige Fenster zwischen Byte0- und Byte1-Write war je high).
                // Das betraf ALLE ueber masked access getriebenen Ausgaenge.
                uint32_t full_mask = (local >> 2) & 0xFFFu;   // 12-bit Pin-Maske
                uint32_t byte_n    = addr & 3u;
                uint32_t byte_mask = (full_mask >> (byte_n * 8u)) & 0xFFu;
                if (byte_mask != 0u) {
                    uint32_t shift = byte_n * 8u;
                    uint32_t old   = g_gpio[port].data;
                    uint32_t cur_b = (old >> shift) & 0xFFu;
                    uint32_t new_b = (cur_b & ~byte_mask) |
                                     (static_cast<uint32_t>(val) & byte_mask);
                    g_gpio[port].data = (old & ~(0xFFu << shift)) | (new_b << shift);
                    ++g_stats.gpio_writes;
                    gpio_apply_port(static_cast<uint8_t>(port), old,
                                    g_gpio[port].data, g_gpio[port].dir, g_gpio[port].dir);
                }
                return true;
            }
            if (local >= GPIO_DIR_OFFSET && local < GPIO_DIR_OFFSET + 4) {
                uint32_t shift = (addr & 3u) * 8u;
                const uint32_t old_dir = g_gpio[port].dir;
                g_gpio[port].dir = (g_gpio[port].dir & ~(0xFFu << shift)) |
                                   (static_cast<uint32_t>(val) << shift);
                gpio_apply_port(static_cast<uint8_t>(port), g_gpio[port].data,
                                g_gpio[port].data, old_dir, g_gpio[port].dir);
                return true;
            }
            GpioPort& g = g_gpio[port];
            const uint32_t shift = (addr & 3u) * 8u;
            const uint32_t lane  = (static_cast<uint32_t>(val) << shift) & 0xFFFu;
            auto patch = [&](uint32_t& r) {
                r = ((r & ~(0xFFu << shift)) | lane) & 0xFFFu;
            };
            g_pin_irq_dirty = true;
            switch (local & ~3u) {
                case GPIO_IS_OFFSET:  patch(g.is);  break;
                case GPIO_IBE_OFFSET: patch(g.ibe); break;
                case GPIO_IEV_OFFSET: patch(g.iev); break;
                case GPIO_IE_OFFSET:  patch(g.ie);  break;
                case GPIO_IC_OFFSET:                 // Flanken-Status quittieren
                    g.ris &= ~lane;
                    g.mis_signaled &= ~lane;
                    break;
                default: break;                      // RIS/MIS read-only
            }
        }
        return true;  // andere GPIO-Subregister still akzeptieren
    }
    if (addr >= IOCON_BASE && addr < IOCON_END) {
        uint32_t off = addr - IOCON_BASE;
        const uint8_t prev = g_iocon[off];
        g_iocon[off] = val;
        // MODE-Bits (Pull-up/-down) liegen in Byte 0 des 32-bit-Registers; den
        // Pull nur bei tatsaechlicher Aenderung nachziehen (Firmware schreibt
        // IOCON oft zyklisch mit gleichem Wert).
        if (prev != val && (off & 3u) == 0u) apply_iocon_pull(off);
        return true;
    }
    if (addr >= SYSCON_BASE && addr < SYSCON_BASE + 0x300) {
        syscon_collect_byte(addr, val);
        return true;
    }
    // SysTick + ICTR/ACTLR-Block (0xE000E000-0xE000E01F): byteweise sammeln und
    // beim vollstaendigen 32-bit-Wort emulieren (systick_write32). Der Gast
    // schreibt via STR (4x mmio_write8); die Register-Semantik (CSR/RVR/CVR)
    // ist nur wortweise sinnvoll.
    if (addr >= 0xE000'E000u && addr <= 0xE000'E01Fu) {
        systick_collect_byte(addr, val);
        return true;
    }
    if (addr >= UART0_BASE && addr < UART0_END) {
        if ((addr & 3u) == 0u) uart0_write_reg(addr & ~3u, val);
        return true;
    }
    {
        uint32_t idx = ct_idx_for(addr);
        if (idx < 4) {
            uint32_t off = addr - ct_base_for(idx);
            ct_write_byte(idx, off, val);
            return true;
        }
    }
    if (addr >= WDT_BASE && addr < WDT_END) {
        wdt_write_byte(addr, val); return true;
    }
    if (addr >= ADC_BASE && addr < ADC_END) {
        adc_write_byte(addr, val); return true;
    }
    {
        uint32_t idx = ssp_idx_for(addr);
        if (idx < 2) {
            ssp_write_byte(idx, addr - ssp_base_for(idx), val);
            return true;
        }
    }
    if (addr >= I2C_BASE && addr < I2C_END) {
        i2c_write_byte(addr, val); return true;
    }
    if (addr >= PMU_BASE && addr < PMU_END) {
        pmu_write_byte(addr, val); return true;
    }

    if (vnvic::is_nvic_addr(addr)) {
        ++g_stats.nvic_writes;
        vnvic::write8(addr, val);
        return true;
    }

    // Guest->Host Debug-Bridge: der Gast schreibt Zeichen byteweise auf
    // DEBUG_BRIDGE_PORT (+0x00 = DATA). Wird hier in den Ringpuffer gelegt und
    // ueber CLI 'dbg' / DEBUG.TXT sichtbar. Andere Offsets im 16-Byte-Fenster
    // werden still akzeptiert (Reserve fuer kuenftige Steuerregister).
    if (addr >= debug_bridge::DEBUG_BRIDGE_PORT &&
        addr <  debug_bridge::DEBUG_BRIDGE_PORT + 0x10u) {
        if (addr == debug_bridge::DEBUG_BRIDGE_PORT)
            debug_bridge::put_byte(val);
        return true;
    }

    // Nicht modellierte Peripherie: in den generischen Schatten schreiben statt
    // Watchdog-Reset. Kein Programm stürzt mehr an unbekannten Registern ab.
    shadow_store(addr, val);
    return true;
}

Stats stats() { return g_stats; }

void systick_debug(uint32_t& reads, uint32_t& writes,
                   uint32_t& csr, uint32_t& rvr, uint32_t& cvr,
                   uint64_t& ticks) {
    reads  = g_systick.trap_reads;
    writes = g_systick.trap_writes;
    csr    = g_systick.csr;
    rvr    = g_systick.rvr;
    cvr    = g_systick.cvr;
    ticks  = g_systick.irq_ticks;
}

bool guest_output_level(uint8_t port, uint8_t pin, bool& level) {
    if (port >= 4u || pin >= 12u) return false;
    if (((g_gpio[port].dir >> pin) & 1u) == 0u) return false;   // nicht als Ausgang
    level = ((g_gpio[port].data >> pin) & 1u) != 0u;
    return true;
}

// Core0-Seite der virtuellen UART0<->CDC#2-Kopplung (nur im uart0_cdc-Modus):
//   uart0_cdc_tx_pop  - naechstes Gast-TX-Byte fuer CDC#2 (false = leer)
//   uart0_cdc_rx_push - ein von CDC#2 empfangenes Byte an den Gast-RX
bool uart0_cdc_tx_pop(uint8_t& b) { return ring_pop(g_uart0_tx, b); }
void uart0_cdc_rx_push(uint8_t b) { ring_push(g_uart0_rx, b); }
bool uart0_isp_pads(uart_inst_t*& inst, int& rx_gpio) {
    uart0_apply_pins();
    if (!g_uart0.hw || g_uart0_rx_gpio < 0 || g_uart0_tx_gpio < 0) return false;
    inst    = g_uart0.hw;
    rx_gpio = g_uart0_rx_gpio;
    return true;
}

bool reset_pin_is_reset_function() {
    constexpr uint32_t IOCON_RESET_PIO0_0 = 0x00C;
    return (g_iocon[IOCON_RESET_PIO0_0] & 0x7u) == 0u;
}

uint32_t uart0_cdc_rx_free() {
    const uint32_t used = (g_uart0_rx.head.load(std::memory_order_acquire) -
                           g_uart0_rx.tail.load(std::memory_order_acquire)) &
                          (UART0_RING - 1u);
    return (UART0_RING - 1u) - used;
}

void uart0_debug(uint8_t& ier, bool& nvic_en, uint32_t& rx_irq_pends,
                 uint32_t& rbr_reads, uint32_t& tx_writes) {
    ier          = g_uart0.ier;
    nvic_en      = (vnvic::snapshot().iser & (1u << lpc_irq::UART0)) != 0u;
    rx_irq_pends = g_uart0_rx_irq_pends;
    rbr_reads    = g_uart0_rbr_reads;
    tx_writes    = g_uart0_tx_writes;
}

// Live-RX-Zustand: meldet die LPC-UART0 GERADE Empfangsdaten (LSR.DR)? Zeigt, ob
// eine haengende serial.begin()-Drain-Schleife echte Bytes sieht (HW/Leitung)
// oder faelschlich dauerhaft "readable" ist. Nebenwirkungsfrei (kein RBR-pop).
bool uart0_rx_live() {
    if (config::uart0_cdc_enabled()) return !ring_empty(g_uart0_rx);
    return g_uart0.hw && uart_is_readable(g_uart0.hw);
}

// Misst den REALEN Pad-Zustand der HW-uart0-Bruecke (GP-Funktion, RX-Pegel,
// uart-CR). gpio_get_function/gpio_get lesen die echten SIO-/PADS-/IO-Register
// (unabhaengig von der gewaehlten Funktion) -> zeigt, ob GP0/GP1 wirklich auf
// FUNC_UART liegen und ob die RX-Leitung idle-high (1) oder low (0, -> 0x00) ist.
void uart0_pad_debug(int& hw_sel, int& tx_gpio, int& rx_gpio,
                     int& tx_func, int& rx_func, int& rx_level,
                     uint32_t& uart_cr, uint32_t& uart_lcr_h) {
    hw_sel   = (g_uart0.hw == rp2350_hw::inst0()) ? 0 : (g_uart0.hw == rp2350_hw::inst1()) ? 1 : -1;
    tx_gpio  = g_uart0_tx_gpio;
    rx_gpio  = g_uart0_rx_gpio;
    tx_func  = (tx_gpio >= 0) ? static_cast<int>(gpio_get_function(static_cast<uint>(tx_gpio))) : -1;
    rx_func  = (rx_gpio >= 0) ? static_cast<int>(gpio_get_function(static_cast<uint>(rx_gpio))) : -1;
    rx_level = (rx_gpio >= 0) ? (gpio_get(static_cast<uint>(rx_gpio)) ? 1 : 0) : -1;
    uart_cr    = g_uart0.hw ? uart_get_hw(g_uart0.hw)->cr    : 0u;
    uart_lcr_h = g_uart0.hw ? uart_get_hw(g_uart0.hw)->lcr_h : 0u;
}

void last_mmio(uint32_t& addr, bool& is_write) {
    addr     = g_last_mmio_addr;
    is_write = g_last_mmio_write;
}

void ct_advance_debug(uint32_t& underflow_guards, uint64_t& max_ticks) {
    underflow_guards = g_ct_underflow_guards;
    max_ticks        = g_ct_max_ticks;
}

// Diagnose je CT-Timer (0=CT16B0,1=CT16B1,2=CT32B0,3=CT32B1): Grundzustand +
// Match-IRQ-Pend-Zaehler. Erlaubt zu sehen, WELCHER Timer wie oft einen IRQ
// pendet (Runaway-/Sturm-Erkennung) und mit welcher Konfiguration (pre/MR0/MCR).
void ct_lat_debug(int idx, uint32_t& n, uint32_t& avg, uint32_t& max, uint32_t& last) {
    const CtModel& c = g_ct[idx & 3];
    n = c.lat_n; max = c.lat_max; last = c.lat_last;
    avg = c.lat_n ? static_cast<uint32_t>(c.lat_sum / c.lat_n) : 0u;
}

uint32_t ct_noack_count() { return g_ctd.noack_n; }

void ct_lat_hist(int, uint32_t hist[8], uint32_t& late_n, uint32_t& late_max_ns) {
    for (int i = 0; i < 8; ++i) hist[i] = g_ctd.lat_hist[i];
    late_n = g_ctd.tx_late_n; late_max_ns = g_ctd.tx_late_max_ns;
}

void ct_lat_split(int idx, uint32_t avg[3], uint32_t max[3]) {
    const CtModel& c = g_ct[idx & 3];
    const uint32_t n = c.lat_n ? c.lat_n : 1u;
    avg[0] = static_cast<uint32_t>(c.lat_sum_det / n); max[0] = c.lat_max_det;
    avg[1] = static_cast<uint32_t>(c.lat_sum_inj / n); max[1] = c.lat_max_inj;
    avg[2] = static_cast<uint32_t>(c.lat_sum_hdl / n); max[2] = c.lat_max_hdl;
}

// Von irq_inject nach dem Synthetisieren eines Frames: Injektionszeitpunkt fuer
// die Latenzaufteilung merken (nur der erste Frame nach dem Pend zaehlt).
void __not_in_flash_func(ct_note_injected)(uint8_t irq) {
    for (auto& c : g_ct) {
        if (c.irq_num != irq) continue;
        const uint64_t now = fast_time_us();
        c.hdl_t0 = now; c.hdl_ep0 = g_trap_epoch;
        c.hdl_c0[0] = cyccnt(); c.hdl_c0[1] = g_cyc_trap; c.hdl_c0[2] = g_cyc_alarm; c.hdl_c0[3] = g_cyc_shim;
        ct_tr(c.irq_num, 11, c.ir, c.capq_n);
        if (c.lat_armed && !c.lat_t_inj) c.lat_t_inj = now;
    }
}

void __not_in_flash_func(ct_note_returned)(int irq) {
    for (auto& c : g_ct) {
        if (static_cast<int>(c.irq_num) != irq || !c.hdl_t0) continue;
        const uint32_t d = static_cast<uint32_t>(fast_time_us() - c.hdl_t0);
        c.hdl_t0 = 0; ++c.hdl_n; c.hdl_sum += d;
        c.hdl_cyc[0] += cyccnt() - c.hdl_c0[0]; c.hdl_cyc[1] += g_cyc_trap - c.hdl_c0[1];
        c.hdl_cyc[2] += g_cyc_alarm - c.hdl_c0[2]; c.hdl_cyc[3] += g_cyc_shim - c.hdl_c0[3];
        ct_tr(c.irq_num, 12, c.ir, c.capq_n);
        if (d > c.hdl_max) c.hdl_max = d;
        const uint32_t t = g_trap_epoch - c.hdl_ep0;
        c.hdl_traps += t; if (t > c.hdl_traps_max) c.hdl_traps_max = t;
        if (c.cap_pin >= 0) ct_sample_capture(c);   // im Handler nur teilweise abgetastet
        if (c.capq_n || c.ir_deferred) { ct_advance(c); ct_cap_deliver(c); }
        // Startpuls zurueckgezogen und der Gast hat CR0 gelesen: jetzt nach seiner
        // Entscheidung planen (MR = 0xFFFF -> kein Puls, sonst verspaetet).
        if (c.tx_hold && !c.cr0_keep) { c.tx_hold = 0; ct_advance(c); ct_tx_schedule_all(c); }
        if (g_ct_dl_dirty) { g_ct_dl_dirty = false; systick_program_hw(); }
    }
}

void ct_capq_debug(int idx, uint32_t& queued, uint32_t& peak, uint32_t& drop, uint32_t& flush, uint32_t& deferred) {
    const CtModel& c = g_ct[idx & 3];
    queued = c.capq_queued; peak = c.capq_peak; drop = c.capq_drop; flush = c.capq_flush; deferred = c.def_n;
}
void ct_startbit_debug(int idx, uint32_t& hold, uint32_t& pull, uint32_t& split, uint32_t& dhold, uint32_t& retro) {
    const CtModel& c = g_ct[idx & 3]; hold = c.sb_hold_n; pull = c.sb_pull_n; split = c.capq_tx; dhold = c.db_hold_n; retro = c.retro_n;
}
void ct_tccomp_debug(int idx, uint32_t& n, uint32_t& last) {
    const CtModel& c = g_ct[idx & 3]; n = c.tc_comp_n; last = c.tc_comp_last;
}

void ct_trace_snap(uint32_t lpc_addr) { g_ct_snap_addr = lpc_addr; }
void ct_trace_start(int idx, bool wait_tx, bool ring) {
    g_ct_trace_irq = -1; g_ct_trace_n = 0; g_ct_trace_wait_tx = wait_tx;
    g_ct_trace_ring = ring; g_ct_trace_frozen = false; g_ct_post = 0; g_fl_n = 0;
    g_ct_trace_irq = g_ct[idx & 3].irq_num;
}
void ct_ack_debug(int idx, uint32_t& frames, uint32_t& missing, uint32_t& def_drop) {
    frames = g_ct[idx & 3].ma_frames; missing = g_ct[idx & 3].ma_missing; def_drop = g_ct[idx & 3].def_drop;
}
void ct_trace_dump() {
    uint32_t n = g_ct_trace_n;
    g_ct_trace_irq = -1;
    if (g_ct_trace_ring) {
        std::printf("-- Ring %s, %lu Eintraege gesamt\n", g_ct_trace_frozen ? "eingefroren (fehlendes ACK)" : "nicht ausgeloest",
                    static_cast<unsigned long>(n));
        if (n > CT_TRACE_N) {   // in zeitliche Reihenfolge bringen (Rotation in-place)
            uint32_t k = n % CT_TRACE_N;
            for (uint32_t r = 0; r < k; ++r) {
                const CtTrace first = g_ct_trace[0];
                for (uint32_t i = 0; i + 1 < CT_TRACE_N; ++i) g_ct_trace[i] = g_ct_trace[i + 1];
                g_ct_trace[CT_TRACE_N - 1] = first;
            }
            n = CT_TRACE_N;
        }
        g_ct_trace_ring = false;
        n = 0;
        if (g_ct_trace_frozen && g_ct_snap_addr) {
            for (uint32_t i = 0; i < sizeof g_ct_snap; i += 16) {
                std::printf("  RAM %08lx:", static_cast<unsigned long>(g_ct_snap_addr + i));
                for (uint32_t j = 0; j < 16; ++j) std::printf(" %02x", g_ct_snap[i + j]);
                std::printf("\n");
            }
        }
    }
    static const char* nm[22] = {"?","cap-ein","cap-zu","match-hold","match-nach","match","IR-rd","IR-wr",
                                 "TC-wr","MR2-wr","MCR-wr","inject","return","CCR-wr","TCR-wr","flush","tx-puls","MR0-wr","ACK-fehlt","match-weg","startbit","MR-nachgeh"};
    const uint32_t t0 = n ? g_ct_trace[0].t : 0;
    for (uint32_t i = 0; i < n; ++i) {
        const CtTrace& e = g_ct_trace[i];
        const uint32_t dt = (e.t - t0) / (clock_get_hz(clk_sys) / 10'000'000u);   // 0.1 us
        std::printf("%6lu.%lu %-10s %08lx %08lx\n", static_cast<unsigned long>(dt / 10u), static_cast<unsigned long>(dt % 10u), nm[e.type < 22 ? e.type : 0],
                    static_cast<unsigned long>(e.a), static_cast<unsigned long>(e.b));
        if ((i & 31) == 31) sleep_ms(20);   // UART-Puffer nicht ueberlaufen lassen
    }
    std::printf("-- %lu Eintraege\n", static_cast<unsigned long>(n));
    const uint32_t fn = g_fl_n;
    if (fn) {
        std::printf("-- Telegramm-Log (t in us, cap-zu: CR0 / Flanke-us)\n");
        const uint32_t first = fn > CT_FL_N ? fn - CT_FL_N : 0u;
        if (first) std::printf("-- (die ersten %lu Ereignisse des Telegramms verdraengt)\n", static_cast<unsigned long>(first));
        uint32_t t_us = 0;
        uint16_t prev = g_fl[first % CT_FL_N].t;
        for (uint32_t i = first; i < fn; ++i) {
            const CtFl& e = g_fl[i % CT_FL_N];
            t_us += (static_cast<uint32_t>(static_cast<uint16_t>(e.t - prev)) * 128u) / 150u;
            prev = e.t;
            std::printf("%6lu %-10s %04x %04x\n", static_cast<unsigned long>(t_us), nm[e.type < 22 ? e.type : 0], e.a, e.b);
            if ((i & 31) == 31) sleep_ms(20);
        }
        g_fl_n = 0;
    }
}

void ct_rx_debug(int idx, uint32_t& cap_n, uint32_t& overrun, uint32_t& hn, uint32_t& havg, uint32_t& hmax,
                 uint32_t& tavg, uint32_t& tmax) {
    const CtModel& c = g_ct[idx & 3];
    tavg = c.hdl_n ? static_cast<uint32_t>(c.hdl_traps / c.hdl_n) : 0u; tmax = c.hdl_traps_max;
    cap_n = c.cap_n; overrun = c.cap_overrun; hn = c.hdl_n; hmax = c.hdl_max;
    havg = c.hdl_n ? static_cast<uint32_t>(c.hdl_sum / c.hdl_n) : 0u;
}
void ct_hdl_cyc(int idx, uint32_t out[4]) {
    const CtModel& c = g_ct[idx & 3];
    for (int i = 0; i < 4; ++i) out[i] = c.hdl_n ? static_cast<uint32_t>(c.hdl_cyc[i] / c.hdl_n) : 0u;
}

int ct_tx_handle(int idx, int m) { return g_ct[idx & 3].tx_handle[m & 3]; }

void ct_tx_debug(int idx, uint32_t& emitted, uint32_t skip[4]) {
    const CtModel& c = g_ct[idx & 3];
    emitted = c.dbg_tx_emit;
    for (int i = 0; i < 4; ++i) skip[i] = c.dbg_tx_skip[i];
}

void ct_debug(int idx, bool& enabled, uint32_t& pre, uint32_t& mr0,
              uint32_t& mcr, uint32_t& tc, uint32_t& ir, uint32_t& pends,
              uint32_t& mr1, uint32_t& mr2, uint32_t& mr3) {
    if (idx < 0 || idx > 3) {
        enabled = false; pre = mr0 = mcr = tc = ir = pends = mr1 = mr2 = mr3 = 0;
        return;
    }
    const CtModel& c = g_ct[idx];
    enabled = c.enabled;
    pre     = c.pre;
    mr0     = c.mr[0];
    mr1     = c.mr[1];
    mr2     = c.mr[2];
    mr3     = c.mr[3];
    mcr     = c.mcr;
    tc      = c.tc;
    ir      = c.ir;
    pends   = c.dbg_pends;
}

void uart0_init_debug(uint32_t& init_enter, uint32_t& init_exit) {
    init_enter = g_uart_init_enter;
    init_exit  = g_uart_init_exit;
}

// Vom Host-SysTick-Shim (emulator.cpp) genutzt: programmiert den realen Core1-
// SysTick auf den naechsten Deadline (adaptiver "HW-Alarm").
void __not_in_flash_func(systick_hw_rearm)() { systick_program_hw(); }
void set_guest_vectors_active(bool on) {
    g_host_vectors_ok = on;
    if (get_core_num() == 1u) { if (on) systick_program_hw(); else systick_hw->csr = 0u; }
}

// Capture-Alarm (s. isr_capture_alarm) in eine Gast-Vektortabelle eintragen und
// auf dem aufrufenden Core (Core1) freigeben. Loader und Handover rufen das mit
// ihrer Tabelle auf, bevor sie VTOR umstellen; ein Core1-Reset loescht die
// NVIC-Freigabe wieder.
void capture_alarm_install(uint32_t* vtable) {
    prof_install(vtable);
    if (s_cap_alarm < 0) {
        s_cap_alarm = hardware_alarm_claim_unused(false);
        if (s_cap_alarm < 0) { std::printf("[EMU] Capture-Alarm: kein freier TIMER0-Alarm\n"); return; }
    }
    const uint32_t irq = TIMER0_IRQ_0 + static_cast<uint32_t>(s_cap_alarm);
    vtable[16u + irq] = reinterpret_cast<uint32_t>(&isr_capture_alarm);
    __dsb();
    irq_set_priority(irq, 0u);
    hw_set_bits(&timer_hw->inte, 1u << s_cap_alarm);
    timer_hw->alarm[s_cap_alarm] = timer_hw->timerawl + 1000u;
    irq_clear(irq);
    irq_set_enabled(irq, true);
}

// Vom Host-SysTick-Shim konsumiert: Anzahl seit dem letzten Aufruf faelliger
// Gast-SysTick-Perioden (die der Shim durch entsprechend viele Aufrufe des
// Gast-Handlers nachholt). Zeroing beim Lesen.
uint32_t __not_in_flash_func(systick_take_guest_ticks)() {
    uint32_t n = g_systick.guest_ticks_pending;
    g_systick.guest_ticks_pending = 0;
    return n;
}

} // namespace peripherals
