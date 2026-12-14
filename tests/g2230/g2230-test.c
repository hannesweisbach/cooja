/*
 * Test firmware for the MSPSim MSP430G2230 emulation.
 *
 * The test selects a mode by patching test_mode in the loaded image before
 * the CPU starts. Each mode reports on port pins, and the capture and USI
 * modes also store the captured timer values or received bytes in
 * captures[].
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
  MODE_USI_SPI,       /* USI SPI master, SMCLK / 4, MSB first: sends spi_tx[], stores the received bytes */
  MODE_USI_UART,      /* USI UART transmitter like a software UART: clock TA0.0 (TACCR0 = 51), 16 bit, LSB first */
  MODE_USI_SLAVE,     /* USI SPI slave, USICKPH = 1, LPM4: sends spi_tx[], stores the received bytes */
  MODE_PWM,           /* Timer_A up mode, TACCR0 = 999, TACCR1 = 250, OUTMOD_7 on TA0.1 (P1.2) */
};

#define CAPTURES 8

/* In flash, so that the test can patch it in the loaded image. Read it
 * through a volatile pointer, so that the compiler does not use 0xff. */
const uint8_t test_mode = 0xff;
#define TEST_MODE (*(volatile const uint8_t *)&test_mode)
volatile uint16_t captures[CAPTURES];
volatile uint8_t capture_count;

static const uint8_t spi_tx[] = { 0xa5, 0x3c, 0x0f };
static const char uart_tx[] = "Hi";
static volatile uint8_t usi_index;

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

/* Start bit 0, 8 data bits LSB first, stop bit 1. */
static void
uart_send(uint8_t c)
{
  USISR = 0x200 | (uint16_t)c << 1;
  USICNT = USI16B | 10;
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
  case MODE_USI_SPI:
    dco_calibrated(CALBC1_1MHZ, CALDCO_1MHZ);
    /* On the G2230, SDO and SDI also need P1SEL. */
    P1SEL |= BIT6 | BIT7;
    USICTL0 = USIPE7 | USIPE6 | USIPE5 | USIMST | USIOE | USISWRST;
    USICTL1 = USIIE;
    USICKCTL = USIDIV_2 | USISSEL_2;
    USICTL0 &= ~USISWRST;
    USISRL = spi_tx[0];
    USICNT = 8;
    __bis_SR_register(LPM0_bits | GIE);
    break;
  case MODE_USI_UART:
    dco_calibrated(CALBC1_1MHZ, CALDCO_1MHZ);
    /* TA0.0 toggles every 52 us: one bit per period, 9615 Bd. P1.5 shows it. */
    P1DIR |= BIT5;
    P1SEL |= BIT5 | BIT6;
    TACCR0 = 51;
    TACCTL0 = OUTMOD_4;
    TACTL = TASSEL_2 | MC_1 | TACLR;
    USICTL0 = USIPE6 | USIMST | USILSB | USISWRST;
    /* Idle high: load ones through the transparent latch, then drive SDO. */
    USISR = 0xffff;
    USICTL0 |= USIGE | USIOE;
    USICTL0 &= ~USIGE;
    USICTL1 = USIIE;
    USICKCTL = USISSEL_5;
    USICTL0 &= ~USISWRST;
    uart_send(uart_tx[0]);
    __bis_SR_register(LPM0_bits | GIE);
    break;
  case MODE_USI_SLAVE:
    dco_calibrated(CALBC1_1MHZ, CALDCO_1MHZ);
    P1SEL |= BIT6 | BIT7;
    USICTL0 = USIPE7 | USIPE6 | USIPE5 | USIOE | USISWRST;
    USICTL1 = USICKPH | USIIE;
    USICTL0 &= ~USISWRST;
    USISRL = spi_tx[0];
    USICNT = 8;
    __bis_SR_register(LPM4_bits | GIE);
    break;
  case MODE_PWM:
    dco_calibrated(CALBC1_1MHZ, CALDCO_1MHZ);
    P1DIR |= BIT2;
    P1SEL |= BIT2;
    TACCR0 = 999;
    TACCR1 = 250;
    TACCTL1 = OUTMOD_7;
    TACTL = TASSEL_2 | MC_1 | TACLR;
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

void __attribute__((interrupt(USI_VECTOR)))
usi_isr(void)
{
  if(TEST_MODE == MODE_USI_UART) {
    if(uart_tx[++usi_index] != 0) {
      uart_send(uart_tx[usi_index]);
    } else {
      USICTL1 &= ~USIIE;
    }
    return;
  }
  store_capture(USISRL);
  if(++usi_index < sizeof(spi_tx)) {
    USISRL = spi_tx[usi_index];
    USICNT = 8;
  } else {
    USICTL1 &= ~USIIE;
  }
}
