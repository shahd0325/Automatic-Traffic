/*
 
 * Shahd Soltan   64220071
 * Haneen Ibrahim 62240024
 * Mohamed Harmal 62190064
 
 */
#include <xc.h>
#include <stdint.h>
#pragma config FOSC = HS
#pragma config WDTE = OFF
#pragma config PWRTE = ON
#pragma config BOREN = ON
#pragma config LVP = OFF
#pragma config CPD = OFF
#pragma config WRT = OFF
#pragma config CP = OFF
#define _XTAL_FREQ 20000000UL

/* ===================== TRAFFIC LIGHT OUTPUTS =====================
 * All traffic LEDs are treated as active-HIGH.
 * (LED turns ON when the pin is 1)
 */
#define RED_A   RD0
#define YEL_A   RD1
#define GRN_A   RD2

#define RED_B   RD3
#define YEL_B   RD4
#define GRN_B   RD7

/* ===================== VEHICLE SENSORS =====================
 * IR sensors are active-LOW:
 * 0 = car detected, 1 = no car
 */
#define IR_A    RB0
#define IR_B    RB1

/* ===================== PEDESTRIAN BUTTON =====================
 * The push button is on RB2 and is active-LOW (pressed = 0).
 * NOTE: PIC16F877A has NO hardware interrupt on RB2.
 * We emulate an interrupt using periodic polling + debounce.
 */
#define PED_BTN RB2

/* ===================== PEDESTRIAN CROSSING TIME =====================
 * How long both roads stay RED to allow pedestrians to cross.
 */
#define PED_TIME_S  10   // seconds

/* ===================== ROAD B 7-SEGMENT WIRING =====================
 * Road B uses a common-anode 7-segment display (segments are active-LOW).
 * The segments are distributed across multiple ports, so we update them
 * using shadow registers to avoid read-modify-write issues.
 *
 * Segment mapping:
 *   a -> RA4
 *   b -> RA1
 *   c -> RA2
 *   d -> RA3
 *   e -> RB3
 *   f -> RE0
 *   g -> RC7
 */
#define SEG_B_A_PIN   4   // RA4
#define SEG_B_B_PIN   1   // RA1
#define SEG_B_C_PIN   2   // RA2
#define SEG_B_D_PIN   3   // RA3
#define SEG_B_E_PIN   3   // RB3
#define SEG_B_F_PIN   0   // RE0
#define SEG_B_G_BIT   7   // RC7

/* ===================== 7-SEGMENT DIGIT TABLE =====================
 * Standard "common cathode" patterns (a..g in bits 0..6).
 * Since our displays are common ANODE (active-LOW), we invert (~) these
 * patterns before writing them to the ports.
 */
static const uint8_t seg_cc[10] = {
    0b00111111, // 0
    0b00000110, // 1
    0b01011011, // 2
    0b01001111, // 3
    0b01100110, // 4
    0b01101101, // 5
    0b01111101, // 6
    0b00000111, // 7
    0b01111111, // 8
    0b01101111  // 9
};

/* ===================== PORT SHADOW REGISTERS =====================
 * On PIC16, writing single bits like PORTBbits.RB3 can cause unwanted
 * read-modify-write problems. We keep "shadow" bytes in RAM and then
 * commit only the bits we control.
 */
static volatile uint8_t porta_shadow = 0x00;
static volatile uint8_t portb_shadow = 0x00;
static volatile uint8_t porte_shadow = 0x00;
static volatile uint8_t portc_shadow = 0xFF;

static inline void porta_commit_used_bits(void)
{
    // We only drive RA1..RA4. Leave other RA pins unchanged.
    const uint8_t mask = (1u << 1) | (1u << 2) | (1u << 3) | (1u << 4);
    PORTA = (PORTA & ~mask) | (porta_shadow & mask);
}

static inline void portb_commit_rb3(void)
{
    // Only update RB3 (segment e for Road B)
    PORTB = (PORTB & ~(1u << SEG_B_E_PIN)) | (portb_shadow & (1u << SEG_B_E_PIN));
}

static inline void porte_commit_re0(void)
{
    // Only update RE0 (segment f for Road B)
    PORTE = (PORTE & ~(1u << SEG_B_F_PIN)) | (porte_shadow & (1u << SEG_B_F_PIN));
}

static inline void portc_commit(void)
{
    // We control all of PORTC here (RC0..RC6 for Road A, RC7 for Road B segment g)
    PORTC = portc_shadow;
}

/* ===================== ROAD A 7-SEG DISPLAY =====================
 * Road A display uses RC0..RC6 (a..g), common anode => active-LOW.
 * RC7 is reserved for Road B segment g, so we preserve it.
 */
static void segA_show(uint8_t d)
{
    uint8_t p = (~seg_cc[d % 10]) & 0x7F;               // active-LOW pattern for a..g
    portc_shadow = (portc_shadow & 0x80) | p;           // keep RC7 as-is
    portc_commit();
}

static void segA_dash(void)
{
    // Dash = only middle segment (g) ON (active-LOW).
    // For a..g (RC0..RC6): a..f OFF (1), g ON (0) => 0b0011_1111
    portc_shadow = (portc_shadow & 0x80) | 0x3F;
    portc_commit();
}

/* ===================== ROAD B 7-SEG DISPLAY =====================
 * Road B segments are split across ports; common anode => active-LOW.
 */
static void segB_show(uint8_t d)
{
    uint8_t p = (~seg_cc[d % 10]) & 0x7F;

    // a..d are on RA4,RA1,RA2,RA3
    if ((p >> 0) & 1) porta_shadow |=  (1u << SEG_B_A_PIN); else porta_shadow &= ~(1u << SEG_B_A_PIN);
    if ((p >> 1) & 1) porta_shadow |=  (1u << SEG_B_B_PIN); else porta_shadow &= ~(1u << SEG_B_B_PIN);
    if ((p >> 2) & 1) porta_shadow |=  (1u << SEG_B_C_PIN); else porta_shadow &= ~(1u << SEG_B_C_PIN);
    if ((p >> 3) & 1) porta_shadow |=  (1u << SEG_B_D_PIN); else porta_shadow &= ~(1u << SEG_B_D_PIN);
    porta_commit_used_bits();

    // e is on RB3
    if ((p >> 4) & 1) portb_shadow |=  (1u << SEG_B_E_PIN); else portb_shadow &= ~(1u << SEG_B_E_PIN);
    portb_commit_rb3();

    // f is on RE0
    if ((p >> 5) & 1) porte_shadow |=  (1u << SEG_B_F_PIN); else porte_shadow &= ~(1u << SEG_B_F_PIN);
    porte_commit_re0();

    // g is on RC7
    if ((p >> 6) & 1) portc_shadow |=  (1u << SEG_B_G_BIT); else portc_shadow &= ~(1u << SEG_B_G_BIT);
    portc_commit();
}

static void segB_dash(void)
{
    // Dash = only g ON (active-LOW), so:
    // a..f OFF => set their pins HIGH
    porta_shadow |= (1u << 1) | (1u << 2) | (1u << 3) | (1u << 4);
    porta_commit_used_bits();

    portb_shadow |= (1u << SEG_B_E_PIN);
    portb_commit_rb3();

    porte_shadow |= (1u << SEG_B_F_PIN);
    porte_commit_re0();

    // g ON (active-LOW) => RC7 = 0
    portc_shadow &= ~(1u << SEG_B_G_BIT);
    portc_commit();
}

/* ===================== TRAFFIC CONTROLLER STATE MACHINE =====================
 * We use a simple fixed sequence:
 *   1) A RED  + B GREEN  (9 seconds countdown)
 *   2) B YELLOW          (3 seconds countdown)  [A stays RED]
 *   3) B RED  + A GREEN  (9 seconds countdown)
 *   4) A YELLOW          (3 seconds countdown)  [B stays RED + dash on B display]
 * Optional: pedestrian request inserts an ALL-RED phase.
 */
typedef enum {
    ST_A_RED_B_GREEN = 0,   // A: red,   B: green
    ST_B_YELLOW,            // B: yellow (A stays red)
    ST_B_RED_A_GREEN,       // B: red,   A: green
    ST_A_YELLOW_B_RED_DASH, // A: yellow, B: red (B display shows dash)
    ST_PED_ALL_RED          // pedestrian phase: both red, both displays dash
} state_t;

/* ===================== TIMEKEEPING FLAGS =====================
 * Timer0 ISR generates:
 *   - tick_1s   : once per second (state machine step)
 *   - tick_10ms : for button polling / debounce
 */
volatile uint16_t ms = 0;
volatile uint8_t  tick_1s = 0;
volatile uint8_t  tick_10ms = 0;

static volatile state_t st = ST_A_RED_B_GREEN;
static uint8_t idx = 0;

/* Countdown sequences (we do NOT display 0 anywhere) */
static const uint8_t seq_9_to_1[] = {9,8,7,6,5,4,3,2,1};
static const uint8_t seq_yellow[] = {3,2,1};

#define LEN_9TO1   (sizeof(seq_9_to_1)/sizeof(seq_9_to_1[0]))
#define LEN_YEL    (sizeof(seq_yellow)/sizeof(seq_yellow[0]))

/* Each road can extend green once if its sensor is active at the end of green. */
static uint8_t green_extend_used_A = 0;
static uint8_t green_extend_used_B = 0;

/* Pedestrian request latched by software-debounced button press. */
static volatile uint8_t ped_req = 0;

static uint8_t sensor_active_A(void) { return (IR_A == 0); }
static uint8_t sensor_active_B(void) { return (IR_B == 0); }

/* ===================== APPLY LED OUTPUTS =====================
 * Convert the current state into actual LED outputs.
 */
static void apply_lights(state_t s)
{
    // Start by turning everything off
    RED_A = 0; YEL_A = 0; GRN_A = 0;
    RED_B = 0; YEL_B = 0; GRN_B = 0;

    switch (s)
    {
        case ST_A_RED_B_GREEN:
            RED_A = 1;
            GRN_B = 1;
            break;

        case ST_B_YELLOW:
            RED_A = 1;
            YEL_B = 1;
            break;

        case ST_B_RED_A_GREEN:
            GRN_A = 1;
            RED_B = 1;
            break;

        case ST_A_YELLOW_B_RED_DASH:
            YEL_A = 1;
            RED_B = 1;
            break;

        case ST_PED_ALL_RED:
        default:
            // Pedestrians crossing: stop both roads
            RED_A = 1;
            RED_B = 1;
            break;
    }
}

/* ===================== UPDATE THE DISPLAYS =====================
 * Decide what each 7-seg should show for the current state.
 */
static void show_displays(void)
{
    switch (st)
    {
        case ST_A_RED_B_GREEN:
            // Both roads show the 9..1 countdown
            segA_show(seq_9_to_1[idx]);
            segB_show(seq_9_to_1[idx]);
            break;

        case ST_B_YELLOW:
            // Transition for Road B: A stays red and shows dash; B shows 3..1
            segA_dash();
            segB_show(seq_yellow[idx]);
            break;

        case ST_B_RED_A_GREEN:
            // Both roads show the 9..1 countdown
            segA_show(seq_9_to_1[idx]);
            segB_show(seq_9_to_1[idx]);
            break;

        case ST_A_YELLOW_B_RED_DASH:
            // A shows 3..1; B is red and display shows dash
            segA_show(seq_yellow[idx]);
            segB_dash();
            break;

        case ST_PED_ALL_RED:
        default:
            // Pedestrian crossing: both displays show dash
            segA_dash();
            segB_dash();
            break;
    }
}

/* ===================== ENTER A NEW STATE =====================
 * Resets the per-state second index and refreshes LEDs/displays.
 */
static void start_state(state_t newst)
{
    st = newst;
    idx = 0;

    // When a road becomes green, allow its sensor extension again
    if (st == ST_B_RED_A_GREEN) {        // A green
        green_extend_used_A = 0;
    }
    if (st == ST_A_RED_B_GREEN) {        // B green
        green_extend_used_B = 0;
    }

    apply_lights(st);
    show_displays();
}

/* ===================== PEDESTRIAN BUTTON (SOFTWARE "INTERRUPT") =====================
 * RB2 has no hardware interrupt on PIC16F877A, so we poll it every 10 ms.
 * Debounce rule:
 *   - input must remain stable for ~30 ms (3 samples) before we accept a change
 * Event:
 *   - when it changes from released(1) to pressed(0), we set ped_req = 1
 */
static void poll_ped_button_10ms(void)
{
    static uint8_t last_raw = 1;
    static uint8_t stable_cnt = 0;
    static uint8_t debounced = 1;

    uint8_t raw = (PED_BTN ? 1u : 0u);

    if (raw == last_raw) {
        if (stable_cnt < 3) stable_cnt++;
    } else {
        stable_cnt = 0;
        last_raw = raw;
    }

    if (stable_cnt >= 3) {
        if (debounced != raw) {
            // Falling edge: released -> pressed
            if (debounced == 1 && raw == 0) {
                ped_req = 1;
            }
            debounced = raw;
        }
    }
}

/* ===================== TIMER0 INTERRUPT =====================
 * Timer0 ISR is used only for time flags (10 ms and 1 second).
 * The main loop does the heavier work.
 */
void __interrupt() isr(void)
{
    if (T0IF) {
        T0IF = 0;
        TMR0 = 100;      // reload for next tick

        ms++;

        // 10 ms tick (for button polling)
        if ((ms % 10u) == 0u) {
            tick_10ms = 1;
        }

        // 1 second tick (for state machine timing)
        if (ms >= 1000u) {
            ms = 0;
            tick_1s = 1;
        }
    }
}

/* ===================== HARDWARE INITIALIZATION =====================
 * - Disable analog functions so ports behave as digital I/O
 * - Configure directions (TRIS)
 * - Enable Timer0 interrupt
 */
static void init_hw(void)
{
    // Disable analog inputs and comparators (make pins digital)
    ADCON1 = 0x06;
    CMCON  = 0x07;

    // Disable PSP mode so PORTD behaves as normal I/O
    TRISEbits.PSPMODE = 0;

    // PORTD: traffic LEDs
    TRISD = 0x00;
    PORTD = 0x00;

    // PORTC: Road A 7-seg (RC0..RC6) and Road B segment g (RC7)
    TRISC = 0x00;
    PORTC = 0xFF;        // all segments OFF (active-LOW)
    portc_shadow = 0xFF;
    portc_commit();

    // PORTA: Road B segments a..d on RA1..RA4, RA5 left as input
    TRISA = 0x20;
    TRISAbits.TRISA1 = 0;
    TRISAbits.TRISA2 = 0;
    TRISAbits.TRISA3 = 0;
    TRISAbits.TRISA4 = 0;

    // Set Road B segment pins OFF initially (active-LOW => HIGH)
    porta_shadow |= (1u << 1) | (1u << 2) | (1u << 3) | (1u << 4);
    porta_commit_used_bits();

    // PORTE: Road B segment f on RE0
    TRISEbits.TRISE0 = 0;
    porte_shadow |= (1u << SEG_B_F_PIN);
    porte_commit_re0();

    // PORTB: sensors and button are inputs; RB3 is output for segment e
    TRISB = 0xFF;
    TRISBbits.TRISB0 = 1; // IR_A
    TRISBbits.TRISB1 = 1; // IR_B
    TRISBbits.TRISB2 = 1; // pedestrian button
    TRISBbits.TRISB3 = 0; // segment e for Road B

    portb_shadow |= (1u << SEG_B_E_PIN);
    portb_commit_rb3();

    // Enable PORTB weak pull-ups (helps keep RB2 HIGH when button not pressed)
    OPTION_REGbits.nRBPU = 0;

    // Timer0 setup: internal clock, prescaler 1:32
    OPTION_REGbits.T0CS = 0;
    OPTION_REGbits.PSA  = 0;
    OPTION_REGbits.PS2  = 1;
    OPTION_REGbits.PS1  = 0;
    OPTION_REGbits.PS0  = 0;

    // Enable Timer0 interrupt
    TMR0 = 100;
    T0IF = 0;
    T0IE = 1;
    GIE  = 1;

    // Start the controller in the first phase
    start_state(ST_A_RED_B_GREEN);
}

/* ===================== MAIN PROGRAM =====================
 * - Poll the pedestrian button every 10 ms (debounced)
 * - Step the traffic state machine once per second
 */
void main(void)
{
    init_hw();

    while (1) {

        // Debounced button sampling (software interrupt behavior)
        if (tick_10ms) {
            tick_10ms = 0;
            poll_ped_button_10ms();
        }

        // Main state machine timing (1-second steps)
        if (tick_1s) {
            tick_1s = 0;

            switch (st)
            {
                case ST_A_RED_B_GREEN:
                    if (idx + 1 < LEN_9TO1) {
                        idx++;
                        show_displays();
                    } else {
                        // Safe point: either serve pedestrians, extend green once, or move on
                        if (ped_req) {
                            ped_req = 0;
                            start_state(ST_PED_ALL_RED);
                        }
                        else if (sensor_active_B() && (green_extend_used_B == 0)) {
                            green_extend_used_B = 1;
                            idx = 0;
                            show_displays();
                        } else {
                            start_state(ST_B_YELLOW);
                        }
                    }
                    break;

                case ST_B_YELLOW:
                    if (idx + 1 < LEN_YEL) {
                        idx++;
                        show_displays();
                    } else {
                        start_state(ST_B_RED_A_GREEN);
                    }
                    break;

                case ST_B_RED_A_GREEN:
                    if (idx + 1 < LEN_9TO1) {
                        idx++;
                        show_displays();
                    } else {
                        if (ped_req) {
                            ped_req = 0;
                            start_state(ST_PED_ALL_RED);
                        }
                        else if (sensor_active_A() && (green_extend_used_A == 0)) {
                            green_extend_used_A = 1;
                            idx = 0;
                            show_displays();
                        } else {
                            start_state(ST_A_YELLOW_B_RED_DASH);
                        }
                    }
                    break;

                case ST_A_YELLOW_B_RED_DASH:
                    if (idx + 1 < LEN_YEL) {
                        idx++;
                        show_displays();
                    } else {
                        start_state(ST_A_RED_B_GREEN);
                    }
                    break;

                case ST_PED_ALL_RED:
                default:
                    // Keep both roads stopped long enough for pedestrians to cross
                    if (idx + 1 < PED_TIME_S) {
                        idx++;
                        show_displays();
                    } else {
                        start_state(ST_A_RED_B_GREEN);
                    }
                    break;
            }
        }
    }
}
