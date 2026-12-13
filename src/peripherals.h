#pragma once
//
// LPC1115-Peripherie-Modelle. Alle MMIO-Zugriffe der Gast-Firmware werden
// über mmio_read8/mmio_write8 geleitet (vom Trap-Handler aus aufgerufen).
//

#include <cstdint>

// Diagnose: aufsummierte Core1-Takte (DWT) in Traps, Capture-Alarm und SysTick-Shim.
extern uint32_t g_diag_buf[1000];          // gemeinsamer CLI-Diagnosepuffer
extern volatile uint32_t g_prof_n, g_prof_max;
extern volatile uint32_t g_cyc_trap, g_cyc_alarm, g_cyc_shim;
struct CycAcc {
    volatile uint32_t& acc; uint32_t t0;
    explicit CycAcc(volatile uint32_t& a) : acc(a), t0(*reinterpret_cast<volatile uint32_t*>(0xE0001004u)) {}
    ~CycAcc() { acc += *reinterpret_cast<volatile uint32_t*>(0xE0001004u) - t0; }
};

struct uart_inst;
typedef struct uart_inst uart_inst_t;   // wie hardware/uart.h

namespace peripherals {

void init();
void reset();
// Gast-Reset (Core1, bei jedem Gast-Start): Register zuruecksetzen, Bridge-
// Ressourcen (PIO/Capture/Match) erhalten.
void guest_reset();

// (Re-)Initialisiert die I²C-Hardware-Bridge anhand der aktuellen config.
// Wird nach dem Einlesen von CONFIG.INI aufgerufen, damit die Bridge auch
// ohne Power-Cycle aktiv wird.
void i2c_bridge_reinit();

// (Re-)Initialisiert die SPI- bzw. ADC-Hardware-Bridge anhand der aktuellen
// config (analog zu i2c_bridge_reinit, nach dem Einlesen von CONFIG.INI).
void spi_bridge_reinit();
void adc_bridge_reinit();
// Chiptemperatur-Ueberwachung (Core0-Loop): misst ~1x/s den internen Sensor.
void temp_poll();
// Aktuell/Min/Max in 1/10 °C; false, solange noch nicht gemessen.
bool chip_temp(int32_t& cur, int32_t& mn, int32_t& mx);
void ct_bridge_reinit();
void ncn_bridge_reinit();

// Vom Trap-Handler nach erfolgter Emulation aufgerufen — Stats/PLL-Folgen.
void on_post_write_hook();

// Einmal je MMIO-Trap vor den Byte-Zugriffen (Pin-/Capture-Abtastung).
void begin_access();
void sample_cost(uint32_t& avg_cyc, uint32_t& max_cyc);   // Diagnose
bool mmio_read8 (uint32_t addr, uint8_t&  out);
// Wortzugriff auf die Timer CT16/CT32 in einem Schritt (LDR/STR); false = keine
// Timer-Adresse (dann byteweise ueber mmio_read8/mmio_write8).
bool ct_word_access(uint32_t addr, bool is_load, uint32_t& value);
bool gpio_data_read(uint32_t addr, uint32_t size, uint32_t& value);   // GPIO-DATA in einem Durchlauf
bool mmio_write8(uint32_t addr, uint8_t   val);

// Aktuelle resultierende CPU-Frequenz, die per SYSCON-Schreibvorgängen
// des Gastes auf dem RP2350 eingestellt wurde (0 = Default 48 MHz IRC).
uint32_t current_cpu_hz();

// Liest echte Eingänge, erkennt Flanken und pendet GPIO- (PIO_0..3) und Start-Logik-IRQs (0..12).
// Normalerweise aus dem MMIO-Trap aufgerufen; bei aktivem WFI-Pin-Wakeup
// auch aus dem SVC-Warte-Handler (src/emulator.cpp), damit eine reine
// WFI-Warteschleife durch echte Pin-Flanken geweckt werden kann.
void sample_pin_interrupts();

// Treibt die zeitbasierten Modelle (CT16/CT32-Timer, WWDT) lazy weiter und
// pendet fällige IRQs. Wird aus dem WFI-Warte-Handler periodisch gepollt,
// da diese Modelle sonst nur bei MMIO-Zugriffen voranschreiten.
void poll_timed_sources();
// Core0-Hauptloop: Tabelle LPC-Pin -> RP-GPIO (Pinmap ohne Bridge-Pads) alle
// 50 ms neu aufbauen; force = sofort (nach Pinmap-/Bridge-Aenderung).
void live_map_poll(bool force = false);

// True, sobald mindestens ein Timer-Capture-Kanal scharf ist (CCR-Flanke
// aktiv und Pin gebunden). Der WFI-Warte-Handler pollt dann eng (ohne die
// 50-µs-Pause), damit KNX-Busflanken (~104 µs/Bit) zeitlich aufgelöst werden.
bool capture_armed();

// Capture-Alarm: TIMER0-Alarm, der PIO-Capture-Flanken alle ~20 us abholt
// (Details in peripherals.cpp). Traegt den Handler in die uebergebene Gast-
// Vektortabelle ein und gibt den IRQ auf dem aufrufenden Core frei.
void capture_alarm_install(uint32_t* vtable);
// Core1: Gast-Vektortabelle aktiv (true) bzw. noch SDK-Tabelle (false). Solange
// false, bleibt der Host-SysTick aus.
void set_guest_vectors_active(bool on);
void prof_start(uint32_t period_us, uint32_t n, bool ct_only);   // PC-Sampling-Profiler Core1 (Diagnose)
void ct_hdl_cyc(int idx, uint32_t out[4]);   // mittlere Takte je Handlerlauf: gesamt/Trap/Alarm/Shim

struct Stats {
    uint64_t mmio_writes;
    uint64_t mmio_reads;
    uint64_t gpio_writes;
    uint64_t pll_reconfigs;
    uint64_t nvic_writes;
};
Stats stats();

// SysTick-Diagnose: Trap-Zaehler (Reads/Writes auf 0xE000E010-01F) + aktuelle
// emulierte Registerwerte. Zeigt, ob der unprivilegierte Gast-SysTick-Zugriff
// ueberhaupt getrappt wird und ob CTRL (ENABLE|TICKINT) korrekt gesetzt ist.
void systick_debug(uint32_t& reads, uint32_t& writes,
                   uint32_t& csr, uint32_t& rvr, uint32_t& cvr,
                   uint64_t& ticks);

// Host-SysTick-"Alarm" (adaptiver Core1-SysTick als Zeitbasis). Vom Host-Shim
// (emulator.cpp isr_systick_shim) genutzt:
//   systick_hw_rearm()        - realen SysTick auf naechsten Deadline programmieren
//   systick_take_guest_ticks() - faellige Gast-SysTick-Perioden abholen (Handler-Nachhol)
void     systick_hw_rearm();
uint32_t systick_take_guest_ticks();

// Liefert true, wenn der LPC-Pin (port 0..3, pin 0..11) vom Gast als AUSGANG
// konfiguriert ist; dann steht in 'level' der zuletzt geschriebene Pegel (aus
// dem GPIO-Schatten g_gpio). Fuer Core0 (LED-Poll), um die Onboard-LED die
// Gast-Blink-LED (PIO0.7) spiegeln zu lassen. Cross-Core-Read ist benign
// (32-bit-aligned, hoechstens ein Update Verzug).
bool guest_output_level(uint8_t port, uint8_t pin, bool& level);

// Core0-Seite der virtuellen UART0<->CDC#2-Kopplung (config uart0_cdc). Von der
// USB-Seite (uart_bridge::uart0_cdc_poll auf Core0) aufgerufen.
bool uart0_cdc_tx_pop(uint8_t& b);   // Gast-TX-Byte holen (false = leer)
void uart0_cdc_rx_push(uint8_t b);   // von CDC#2 empfangenes Byte an Gast-RX
uint32_t uart0_cdc_rx_free();        // freie Plaetze im Gast-RX-Ring (Flusskontrolle)

// ISP ueber Pins (Core0, Gast gestoppt): routet die konfigurierten UART0-Pads
// (uart0_tx/uart0_rx) und liefert RP-UART-Instanz + RX-GPIO. false, wenn keine
// gueltigen Pads konfiguriert sind.
bool uart0_isp_pads(uart_inst_t*& inst, int& rx_gpio);

// true, solange LPC-P0_0 seine RESET-Funktion hat (IOCON_RESET_PIO0_0.FUNC=0,
// Reset-Default). Nutzt der Gast P0_0 als GPIO, ist der RESET-Eingang aus.
bool reset_pin_is_reset_function();

// UART0-Diagnose (via 'uart status'). Zeigt, WO der RX-Interrupt-Pfad bricht:
//   ier        - aktueller IER-Schatten (Bit0=RBR-IRQ, Bit1=THRE-IRQ). 0 = Gast
//                hat serial.begin() noch nicht erreicht.
//   nvic_en    - UART0 (IRQ21) im vNVIC enabled (Gast rief NVIC_EnableIRQ).
//   rx_irq_pends - wie oft UART0-RX-IRQ gepended wurde (Datenzustellung angestossen).
//   rbr_reads  - wie oft der Gast das RBR gelesen hat (=Handler holt Bytes ab).
//   tx_writes  - wie oft der Gast ins THR geschrieben hat (=Handler sendet).
void uart0_debug(uint8_t& ier, bool& nvic_en, uint32_t& rx_irq_pends,
                 uint32_t& rbr_reads, uint32_t& tx_writes);

// Letzter getrappter MMIO-Zugriff (Adresse + R/W). Die Adresse identifiziert das
// zuletzt beruehrte LPC-Peripherie-Register. Aendert sie sich zwischen zwei
// Abfragen nicht, steht der Gast in einer Nicht-MMIO-Schleife an dieser Stelle.
void last_mmio(uint32_t& addr, bool& is_write);

// Diagnose des CT-Timer-Advance: Anzahl gegriffener Underflow-Schutzfaelle
// (last_us>now, z. B. nach time_us_64-Diskontinuitaet durch Gast-PLL-Reconfig)
// + groesster je berechneter Tick-Wert. underflow_guards>0 erklaert einen
// fruehreren ct_advance-Endlos-Loop.
void ct_advance_debug(uint32_t& underflow_guards, uint64_t& max_ticks);
// Diagnose je CT-Timer (0=CT16B0,1=CT16B1,2=CT32B0,3=CT32B1): Grundzustand +
// Match-IRQ-Pend-Zaehler (pends). Zeigt, welcher Timer wie oft einen IRQ pendet
// (Runaway-/Sturm-Erkennung) und mit welcher Konfiguration (pre/MR0..3/MCR/TC/IR).
// Match-PIO-Diagnose: uebergebene Pulse + Verwerfungsgruende (siehe peripherals.cpp).
void ct_tx_debug(int idx, uint32_t& emitted, uint32_t skip[4]);
int  ct_tx_handle(int idx, int m);
// Verspaetung (TC-Ticks) des ersten MR0-Writes nach Reset-Match mit IRQ.
void ct_lat_split(int idx, uint32_t avg[3], uint32_t max[3]);
uint32_t ct_noack_count();   // lange fremde Telegramme ohne ACK danach (Bus)
void ct_lat_hist(int idx, uint32_t hist[8], uint32_t& late_n, uint32_t& late_max_ns);   // Histogramm IRQ->MR0, verspaetete Pulse   // Erkennung/Injektion/Handler [us]
void ct_note_injected(uint8_t irq);
void ct_note_returned(int irq);
void ct_trace_start(int idx, bool wait_tx, bool ring = false);
void ct_trace_snap(uint32_t lpc_addr);
void ct_ack_debug(int idx, uint32_t& frames, uint32_t& missing, uint32_t& def_drop);
void ct_tccomp_debug(int idx, uint32_t& n, uint32_t& last);
void ct_startbit_debug(int idx, uint32_t& hold, uint32_t& pull, uint32_t& split, uint32_t& dhold, uint32_t& retro);
void ct_trace_dump();
void ct_capq_debug(int idx, uint32_t& queued, uint32_t& peak, uint32_t& drop, uint32_t& flush, uint32_t& deferred);
void ct_rx_debug(int idx, uint32_t& cap_n, uint32_t& overrun, uint32_t& hn, uint32_t& havg, uint32_t& hmax, uint32_t& tavg, uint32_t& tmax);
void ct_lat_debug(int idx, uint32_t& n, uint32_t& avg, uint32_t& max, uint32_t& last);   // Match-PIO-Handle des Kanals (-1 = keins)
void ct_debug(int idx, bool& enabled, uint32_t& pre, uint32_t& mr0,
              uint32_t& mcr, uint32_t& tc, uint32_t& ir, uint32_t& pends,
              uint32_t& mr1, uint32_t& mr2, uint32_t& mr3);

// Diagnose der HW-uart0-Initialisierung: Enter/Exit-Zaehler um den (potenziell
// blockierenden) SDK-uart_init(). init_enter>init_exit = uart_init haengt gerade
// (Busy-Wait im Fault-Handler-Kontext -> Core1 blockiert, SysTick-Shim steht).
void uart0_init_debug(uint32_t& init_enter, uint32_t& init_exit);

// Live-RX-Zustand der LPC-UART0 (LSR.DR): true = meldet gerade Empfangsdaten.
// Zeigt, ob eine haengende serial.begin()-Drain-Schleife echte Bytes sieht.
bool uart0_rx_live();

// Pad-Diagnose der HW-UART0-Bruecke: liest den REALEN RP2350-Pad-Zustand der
// gerouteten uart0-Pins (statt Emulator-Schatten). Damit laesst sich MESSEN, ob
// TX/RX korrekt auf GPIO_FUNC_UART (=2) liegen und welchen Pegel die RX-Leitung
// fuehrt — entscheidend fuer die Loopback-/FT12-Diagnose.
//   hw_sel  : 0=uart0, 1=uart1, -1=kein HW-Backing (idle/CDC)
//   tx_gpio/rx_gpio: aktuell geroutete RP2350-Pads (-1 = keins)
//   tx_func/rx_func: reale Pad-Funktion (gpio_get_function); 2=GPIO_FUNC_UART
//   rx_level: realer Eingangspegel des RX-Pads (0=LOW -> Dauer-0x00-Frames)
//   uart_cr : uart0/1-Control-Register (Bit0 UARTEN, Bit8 TXE, Bit9 RXE)
//   uart_lcr_h: uart0/1-Leitungsformat (WLEN Bits6:5, STP2 Bit3, PEN Bit1,
//               EPS Bit2, FEN Bit4). 8E1+FIFO = 0x76.
void uart0_pad_debug(int& hw_sel, int& tx_gpio, int& rx_gpio,
                     int& tx_func, int& rx_func, int& rx_level,
                     uint32_t& uart_cr, uint32_t& uart_lcr_h);

} // namespace peripherals
