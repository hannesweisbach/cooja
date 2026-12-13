/*
 * Test firmware for the MSPSim MSP430G2230 emulation.
 *
 * The test selects a mode by patching test_mode in the loaded image before
 * the CPU starts. Each mode reports on port pins, and the capture modes also
 * store the captured timer values in captures[].
 */
#include <msp430.h>
#include <stdint.h>

enum {
  MODE_DCO_1MHZ = 1,  /* Timer_A from SMCLK at CALxxx_1MHZ: P1.2 toggles every 1 ms */
  MODE_DCO_8MHZ,      /* ... at CALxxx_8MHZ */
  MODE_DCO_12MHZ,     /* ... at CALxxx_12MHZ */
  MODE_DCO_16MHZ,     /* ... at CALxxx_16MHZ */
  MODE_VLO,           /* Timer_A from ACLK = VLO, 12 ticks: P1.2 toggles every 12 VLO cycles */
  MODE_WDT,           /* WDT+ interval mode, ACLK = VLO / 64: P1.5 toggles in the WDT ISR */
  MODE_PORT_IRQ,      /* P1.7 falling edge interrupt (LPM4): P1.6 toggles in the port ISR */
  MODE_CAPTURE_A,     /* CCR1 captures rising edges on CCI1A (P1.2) */
  MODE_CAPTURE_B,     /* CCR1 captures rising edges on CCI1B (P1.6) */
  MODE_UP_DOWN,       /* Up/down mode, TACCR0 = 999: P1.2 toggles on TAIFG, P1.5 on CCR1 = 500 */
  MODE_SMCLK_DIV,     /* MCLK 8 MHz, SMCLK = MCLK / 8, up mode: P1.2 toggles on TAIFG every 1000 SMCLK */
  MODE_ACLK_CAPTURE,  /* CCR0 captures rising edges of ACLK = VLO on CCI0B */
};

#define CAPTURES 8

/* In flash, so that the test can patch it in the loaded image. Read it
 * through a volatile pointer, so that the compiler does not use 0xff. */
const uint8_t test_mode = 0xff;
#define TEST_MODE (*(volatile const uint8_t *)&test_mode)
volatile uint16_t captures[CAPTURES];
volatile uint8_t capture_count;

static void
dco_calibrated(uint8_t bcsctl1, uint8_t dcoctl)
{
  DCOCTL = 0;
  BCSCTL1 = bcsctl1;
  DCOCTL = dcoctl;
}

static void
store_capture(uint16_t value)
{
  if(capture_count < CAPTURES) {
    captures[capture_count++] = value;
  }
}

static void
timer_1ms(uint16_t ticks_per_ms)
{
  P1DIR |= BIT2;
  TACCR0 = ticks_per_ms - 1;
  TACCTL0 = CCIE;
  TACTL = TASSEL_2 | MC_1 | TACLR;
  __bis_SR_register(LPM0_bits | GIE);
}

int
main(void)
{
  WDTCTL = WDTPW | WDTHOLD;
  P1OUT = 0;

  switch(TEST_MODE) {
  case MODE_DCO_1MHZ:
    dco_calibrated(CALBC1_1MHZ, CALDCO_1MHZ);
    timer_1ms(1000);
    break;
  case MODE_DCO_8MHZ:
    dco_calibrated(CALBC1_8MHZ, CALDCO_8MHZ);
    timer_1ms(8000);
    break;
  case MODE_DCO_12MHZ:
    dco_calibrated(CALBC1_12MHZ, CALDCO_12MHZ);
    timer_1ms(12000);
    break;
  case MODE_DCO_16MHZ:
    dco_calibrated(CALBC1_16MHZ, CALDCO_16MHZ);
    timer_1ms(16000);
    break;
  case MODE_VLO:
    BCSCTL3 = LFXT1S_2;
    P1DIR |= BIT2;
    TACCR0 = 12 - 1;
    TACCTL0 = CCIE;
    TACTL = TASSEL_1 | MC_1 | TACLR;
    __bis_SR_register(LPM3_bits | GIE);
    break;
  case MODE_WDT:
    BCSCTL3 = LFXT1S_2;
    P1DIR |= BIT5;
    WDTCTL = WDT_ADLY_1_9;
    IE1 |= WDTIE;
    __bis_SR_register(LPM3_bits | GIE);
    break;
  case MODE_PORT_IRQ:
    dco_calibrated(CALBC1_1MHZ, CALDCO_1MHZ);
    P1DIR |= BIT6;
    P1IES |= BIT7;
    P1IFG = 0;
    P1IE |= BIT7;
    __bis_SR_register(LPM4_bits | GIE);
    break;
  case MODE_CAPTURE_A:
  case MODE_CAPTURE_B:
    dco_calibrated(CALBC1_1MHZ, CALDCO_1MHZ);
    P1SEL |= TEST_MODE == MODE_CAPTURE_A ? BIT2 : BIT6;
    TACCTL1 = CM_1 | (TEST_MODE == MODE_CAPTURE_A ? CCIS_0 : CCIS_1) | CAP | CCIE;
    TACTL = TASSEL_2 | MC_2 | TACLR;
    __bis_SR_register(LPM0_bits | GIE);
    break;
  case MODE_UP_DOWN:
    dco_calibrated(CALBC1_1MHZ, CALDCO_1MHZ);
    P1DIR |= BIT2 | BIT5;
    TACCR0 = 999;
    TACCR1 = 500;
    TACCTL1 = CCIE;
    TACTL = TASSEL_2 | MC_3 | TACLR | TAIE;
    __bis_SR_register(LPM0_bits | GIE);
    break;
  case MODE_SMCLK_DIV:
    dco_calibrated(CALBC1_8MHZ, CALDCO_8MHZ);
    BCSCTL2 = DIVS_3;
    P1DIR |= BIT2;
    TACCR0 = 999;
    TACTL = TASSEL_2 | MC_1 | TACLR | TAIE;
    __bis_SR_register(LPM0_bits | GIE);
    break;
  case MODE_ACLK_CAPTURE:
    dco_calibrated(CALBC1_1MHZ, CALDCO_1MHZ);
    BCSCTL3 = LFXT1S_2;
    TACCTL0 = CM_1 | CCIS_1 | CAP | CCIE;
    TACTL = TASSEL_2 | MC_2 | TACLR;
    __bis_SR_register(LPM0_bits | GIE);
    break;
  }
  for(;;) {
    __bis_SR_register(LPM4_bits);
  }
}

void __attribute__((interrupt(TIMER0_A0_VECTOR)))
timer_a0_isr(void)
{
  if(TACCTL0 & CAP) {
    store_capture(TACCR0);
  } else {
    P1OUT ^= BIT2;
  }
}

void __attribute__((interrupt(TIMER0_A1_VECTOR)))
timer_a1_isr(void)
{
  switch(TAIV) {
  case TAIV_TACCR1:
    if(TACCTL1 & CAP) {
      store_capture(TACCR1);
    } else {
      P1OUT ^= BIT5;
    }
    break;
  case TAIV_TAIFG:
    P1OUT ^= BIT2;
    break;
  default:
    break;
  }
}

void __attribute__((interrupt(WDT_VECTOR)))
wdt_isr(void)
{
  P1OUT ^= BIT5;
}

void __attribute__((interrupt(PORT1_VECTOR)))
port1_isr(void)
{
  P1IFG &= ~BIT7;
  P1OUT ^= BIT6;
}
