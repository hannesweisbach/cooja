/*
 * Copyright (c) 2026, Hannes Weisbach
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * ``AS IS'' AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL THE
 * COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
 * STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED
 * OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package se.sics.mspsim.platform.g2230;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import se.sics.mspsim.core.BasicClockModulePlus;
import se.sics.mspsim.core.IOPort;
import se.sics.mspsim.core.IOPort.PinState;
import se.sics.mspsim.core.MSP430;
import se.sics.mspsim.core.TimeEvent;
import se.sics.mspsim.util.ELF;
import se.sics.mspsim.util.MapTable;

/**
 * Runs firmware/g2230/g2230-test.elf (built from tests/g2230) in the
 * MSP430G2230 emulation.
 */
class G2230NodeTest {
  private static final String FIRMWARE = "firmware/g2230/g2230-test.elf";

  // Test modes, as in tests/g2230/g2230-test.c.
  private static final int MODE_VLO = 5;
  private static final int MODE_WDT = 6;
  private static final int MODE_PORT_IRQ = 7;
  private static final int MODE_CAPTURE_A = 8;
  private static final int MODE_CAPTURE_B = 9;
  private static final int MODE_UP_DOWN = 10;
  private static final int MODE_SMCLK_DIV = 11;
  private static final int MODE_ACLK_CAPTURE = 12;
  private static final int MODE_USI_SPI = 13;
  private static final int MODE_USI_UART = 14;
  private static final int MODE_USI_SLAVE = 15;
  private static final int MODE_PWM = 16;

  // spi_tx[] in the firmware.
  private static final int[] SPI_TX = { 0xa5, 0x3c, 0x0f };

  private static final double[] DCO = BasicClockModulePlus.G2XX_DCO_FREQUENCIES;

  /**
   * One firmware run. Records, on each report of P1 to the port listeners, P1OUT,
   * P1DIR and the pin levels (which include the outputs of modules).
   */
  private static final class Run {
    final MSP430 cpu;
    final MapTable map;
    final IOPort port1;
    final List<double[]> changes = new ArrayList<>();
    private boolean done;

    Run(int mode) throws IOException {
      map = ELF.readELF(FIRMWARE).getMap();
      cpu = G2230Node.makeCPU(G2230Node.makeChipConfig(), FIRMWARE);
      cpu.memory[map.getFunctionAddress("test_mode")] = mode;
      port1 = cpu.getIOUnit(IOPort.class, "P1");
      port1.addPortListener((source, data) -> changes.add(
          new double[] { cpu.getTimeMillis(), port1.getOut(), port1.getDirection(), data }));
      cpu.reset();
      // The reset is applied by the first step and clears the event queues.
      cpu.emulateOP(-1);
    }

    BasicClockModulePlus clock() {
      return cpu.getIOUnit(BasicClockModulePlus.class);
    }

    void at(double millis, Runnable action) {
      cpu.scheduleTimeEventMillis(new TimeEvent(0, "test") {
        @Override
        public void execute(long t) {
          action.run();
        }
      }, millis - cpu.getTimeMillis());
    }

    void pin(double millis, int pin, PinState state) {
      at(millis, () -> port1.setPinState(pin, state));
    }

    void runUntil(double millis) {
      done = false;
      at(millis, () -> done = true);
      while (!done) {
        cpu.emulateOP(-1);
      }
    }

    /** Times (ms) at which the given P1 pin, configured as output, changed its level. */
    List<Double> toggles(int pin) {
      var times = new ArrayList<Double>();
      int last = -1;
      for (double[] change : changes) {
        if ((((int) change[2] >> pin) & 1) == 0) {
          last = -1;
          continue;
        }
        int level = ((int) change[1] >> pin) & 1;
        if (last >= 0 && level != last) {
          times.add(change[0]);
        }
        last = level;
      }
      return times;
    }

    /**
     * The levels of a P1 pin as reported to the port listeners: the first
     * report, then each change, as { time in ms, level }. A pin that the MCU
     * does not drive is reported high.
     */
    List<double[]> levels(int pin) {
      var levels = new ArrayList<double[]>();
      int last = -1;
      for (double[] change : changes) {
        int level = ((int) change[3] >> pin) & 1;
        if (level != last) {
          levels.add(new double[] { change[0], level });
          last = level;
        }
      }
      return levels;
    }

    int word(String symbol, int index) {
      int address = map.getFunctionAddress(symbol) + 2 * index;
      return cpu.memory[address] | (cpu.memory[address + 1] << 8);
    }

    int byteValue(String symbol) {
      return cpu.memory[map.getFunctionAddress(symbol)];
    }
  }

  /**
   * Asserts that each period between toggles, and the time from the first to
   * the last toggle, is as expected within toleranceMillis.
   */
  private static void assertPeriod(double expectedMillis, List<Double> toggles, double toleranceMillis) {
    assertTrue(toggles.size() >= 5, "too few toggles: " + toggles.size());
    for (int i = 1; i < toggles.size(); i++) {
      double period = toggles.get(i) - toggles.get(i - 1);
      assertEquals(expectedMillis, period, toleranceMillis, "period " + i + " of " + toggles.size());
    }
    int periods = toggles.size() - 1;
    assertEquals(expectedMillis * periods, toggles.get(periods) - toggles.get(0), toleranceMillis,
        "time of " + periods + " periods");
  }

  /** The level at a time, from {@link Run#levels}. */
  private static int levelAt(List<double[]> levels, double millis) {
    int level = (int) levels.get(0)[1];
    for (double[] change : levels) {
      if (change[0] > millis) {
        break;
      }
      level = (int) change[1];
    }
    return level;
  }

  /** The times of the edges to a level, from {@link Run#levels}. */
  private static List<Double> edges(List<double[]> levels, int level) {
    var times = new ArrayList<Double>();
    for (int i = 1; i < levels.size(); i++) {
      if (levels.get(i)[1] == level) {
        times.add(levels.get(i)[0]);
      }
    }
    return times;
  }

  /**
   * Decodes UART frames (8N1, LSB first). Asserts the start and stop bits and
   * that each edge in a frame is on a bit boundary.
   */
  private static String decodeUart(List<double[]> levels, double bitMillis, double toleranceMillis) {
    var text = new StringBuilder();
    double frameEnd = Double.NEGATIVE_INFINITY;
    for (int i = 1; i < levels.size(); i++) {
      double time = levels.get(i)[0];
      if (time < frameEnd) {
        double bits = (time - (frameEnd - 9.5 * bitMillis)) / bitMillis;
        assertEquals(Math.rint(bits) * bitMillis, bits * bitMillis, toleranceMillis,
            "edge at " + time + " ms is not on a bit boundary");
        continue;
      }
      if (levels.get(i)[1] != 0) {
        continue;
      }
      assertEquals(0, levelAt(levels, time + 0.5 * bitMillis), "start bit at " + time + " ms");
      int value = 0;
      for (int bit = 0; bit < 8; bit++) {
        value |= levelAt(levels, time + (bit + 1.5) * bitMillis) << bit;
      }
      assertEquals(1, levelAt(levels, time + 9.5 * bitMillis), "stop bit of the frame at " + time + " ms");
      text.append((char) value);
      frameEnd = time + 9.5 * bitMillis;
    }
    return text.toString();
  }

  /** One MCLK cycle and one tick of the emulation time base, in ms. */
  private static double resolutionMillis(double mclkFrequency) {
    return 1000 / mclkFrequency + 1000.0 / BasicClockModulePlus.TIME_BASE_FREQUENCY;
  }

  private static void assertCalibratedDco(int mode, int frequency) throws IOException {
    int[] calibration = BasicClockModulePlus.calibrate(DCO, frequency);
    double modelFrequency = BasicClockModulePlus.modelDCOFrequency(DCO, calibration[0], calibration[1]);
    assertEquals(frequency, modelFrequency, frequency * 0.005, "calibration quality of the model");

    var run = new Run(mode);
    run.runUntil(20);
    assertEquals(Math.round(modelFrequency), run.clock().getMCLKFrequency());
    // Timer_A counts frequency / 1000 SMCLK cycles per toggle of P1.2.
    assertPeriod(frequency / 1000.0 / modelFrequency * 1000, run.toggles(2), resolutionMillis(modelFrequency));
  }

  @Test
  void loadsTheFirmwareIntoErasedFlash() throws IOException {
    MSP430 cpu = G2230Node.makeCPU(G2230Node.makeChipConfig(), FIRMWARE);
    // .text ends at 0xfc60; .data and .bss (0x14 bytes) run in RAM and load
    // at 0xfc60, but have no bytes in the file: the flash there stays erased.
    assertEquals(0xff, cpu.memory[0xfc60]);
    assertEquals(0xff, cpu.memory[0xfc73]);
    assertEquals(0xff, cpu.memory[0xffde]);
    // A vector that the firmware does not set (port 2): erased.
    assertEquals(0xff, cpu.memory[0xffe6]);
    assertEquals(0xff, cpu.memory[0xffe7]);
    // Information memory: erased, with the DCO calibration in segment A.
    assertEquals(0xff, cpu.memory[0x1000]);
    assertEquals(0x01, cpu.memory[0x10f6]);
    // RAM: 0.
    assertEquals(0, cpu.memory[0x0200]);
  }

  @Test
  void calibratedDco1MHz() throws IOException {
    assertCalibratedDco(1, 1_000_000);
  }

  @Test
  void calibratedDco8MHz() throws IOException {
    assertCalibratedDco(2, 8_000_000);
  }

  @Test
  void calibratedDco12MHz() throws IOException {
    assertCalibratedDco(3, 12_000_000);
  }

  @Test
  void calibratedDco16MHz() throws IOException {
    assertCalibratedDco(4, 16_000_000);
  }

  @Test
  void vloClocksTimerA() throws IOException {
    var run = new Run(MODE_VLO);
    run.runUntil(20);
    assertEquals(BasicClockModulePlus.DEFAULT_VLO_FREQUENCY, run.clock().getACLKFrequency());
    assertPeriod(12.0 / BasicClockModulePlus.DEFAULT_VLO_FREQUENCY * 1000, run.toggles(2), resolutionMillis(run.clock().getMCLKFrequency()));
  }

  @Test
  void vloFrequencyCanBeChanged() throws IOException {
    var run = new Run(MODE_VLO);
    run.clock().setVLOFrequency(10_000);
    run.runUntil(20);
    assertPeriod(12.0 / 10_000 * 1000, run.toggles(2), resolutionMillis(run.clock().getMCLKFrequency()));
  }

  @Test
  void watchdogIntervalInterruptUsesVlo() throws IOException {
    var run = new Run(MODE_WDT);
    run.runUntil(60);
    // WDT_ADLY_1_9: ACLK / 64.
    assertPeriod(64.0 / BasicClockModulePlus.DEFAULT_VLO_FREQUENCY * 1000, run.toggles(5), resolutionMillis(run.clock().getMCLKFrequency()));
  }

  @Test
  void portInterruptOnFallingEdgeWakesFromLpm4() throws IOException {
    var run = new Run(MODE_PORT_IRQ);
    run.pin(5, 7, PinState.HI);
    run.pin(10, 7, PinState.LOW);
    run.pin(12, 7, PinState.HI);
    run.pin(20, 7, PinState.LOW);
    run.runUntil(30);
    var toggles = run.toggles(6);
    assertEquals(2, toggles.size(), "P1.6 toggles: " + toggles);
    assertEquals(10.0, toggles.get(0), 0.05);
    assertEquals(20.0, toggles.get(1), 0.05);
  }

  private static void assertCaptures(int mode, int pin) throws IOException {
    var run = new Run(mode);
    double[] edges = { 5.0, 6.0, 8.5 };
    for (double edge : edges) {
      run.pin(edge - 0.5, pin, PinState.LOW);
      run.pin(edge, pin, PinState.HI);
    }
    run.runUntil(10);
    assertEquals(edges.length, run.byteValue("capture_count"));

    int[] calibration = BasicClockModulePlus.calibrate(DCO, 1_000_000);
    double ticksPerMilli = BasicClockModulePlus.modelDCOFrequency(DCO, calibration[0], calibration[1]) / 1000;
    for (int i = 1; i < edges.length; i++) {
      int ticks = (run.word("captures", i) - run.word("captures", i - 1)) & 0xffff;
      assertEquals((edges[i] - edges[i - 1]) * ticksPerMilli, ticks, 1.0, "capture " + i);
    }
  }

  @Test
  void timerCapturesEdgesOnCci1a() throws IOException {
    assertCaptures(MODE_CAPTURE_A, 2);
  }

  @Test
  void timerCapturesEdgesOnCci1b() throws IOException {
    assertCaptures(MODE_CAPTURE_B, 6);
  }

  /** The model frequency of the DCO at the calibration for a frequency. */
  private static double calibratedFrequency(int frequency) {
    int[] calibration = BasicClockModulePlus.calibrate(DCO, frequency);
    return BasicClockModulePlus.modelDCOFrequency(DCO, calibration[0], calibration[1]);
  }

  @Test
  void upDownModeComparesBothWaysAndOverflowsAtZero() throws IOException {
    var run = new Run(MODE_UP_DOWN);
    run.runUntil(20);
    double mclk = calibratedFrequency(1_000_000);
    double tolerance = resolutionMillis(mclk);
    // TAIFG when TAR counts down to 0: every 2 * TACCR0 ticks.
    assertPeriod(2 * 999 / mclk * 1000, run.toggles(2), tolerance);
    // TACCR1 = 500 on the way up and down: 2 * (999 - 500) and 2 * 500 ticks apart.
    var compares = run.toggles(5);
    assertTrue(compares.size() >= 10, "too few compares: " + compares.size());
    for (int i = 1; i < compares.size(); i++) {
      double ticks = i % 2 == 1 ? 2 * (999 - 500) : 2 * 500;
      assertEquals(ticks / mclk * 1000, compares.get(i) - compares.get(i - 1), tolerance, "compare " + i);
    }
  }

  @Test
  void timerCountsDividedSmclk() throws IOException {
    var run = new Run(MODE_SMCLK_DIV);
    run.runUntil(20);
    double mclk = calibratedFrequency(8_000_000);
    assertEquals(Math.round(mclk / 8), run.clock().getSMCLKFrequency());
    // Up mode, TACCR0 = 999: TAIFG every 1000 SMCLK = 8000 MCLK cycles.
    assertPeriod(8000 / mclk * 1000, run.toggles(2), resolutionMillis(mclk));
  }

  @Test
  void timerCapturesAclkOnCci0b() throws IOException {
    var run = new Run(MODE_ACLK_CAPTURE);
    run.runUntil(5);
    int captures = run.byteValue("capture_count");
    assertEquals(8, captures);
    double ticksPerAclk = calibratedFrequency(1_000_000) / BasicClockModulePlus.DEFAULT_VLO_FREQUENCY;
    for (int i = 1; i < captures; i++) {
      int ticks = (run.word("captures", i) - run.word("captures", i - 1)) & 0xffff;
      assertEquals(ticksPerAclk, ticks, 1.0, "capture " + i);
    }
    int total = (run.word("captures", captures - 1) - run.word("captures", 0)) & 0xffff;
    assertEquals((captures - 1) * ticksPerAclk, total, 1.0, "ticks in " + (captures - 1) + " ACLK periods");
  }

  @Test
  void calibrationDataIsInstalled() throws IOException {
    var run = new Run(MODE_VLO);
    int[] calibration = BasicClockModulePlus.calibrate(DCO, 1_000_000);
    assertEquals(calibration[0], run.cpu.memory[0x10FF], "CALBC1_1MHZ");
    assertEquals(calibration[1], run.cpu.memory[0x10FE], "CALDCO_1MHZ");
  }

  @Test
  void usiSpiMasterSendsAndReceives() throws IOException {
    var run = new Run(MODE_USI_SPI);
    // A wire from SDO (P1.6) to SDI (P1.7).
    run.port1.addPortListener((source, data) -> {
      PinState sdo = run.port1.getOutput(6);
      if (sdo != null) {
        run.port1.setPinState(7, sdo);
      }
    });
    run.runUntil(2);
    assertEquals(SPI_TX.length, run.byteValue("capture_count"));
    for (int i = 0; i < SPI_TX.length; i++) {
      assertEquals(SPI_TX[i], run.word("captures", i), "received byte " + i);
    }

    // SCLK (P1.5) is SMCLK / 4 and inactive low. The pin is reported high
    // until USIPE5 makes the USI drive it. The emulation runs due events
    // after each instruction, so while the CPU runs (the interrupt routine
    // loads the next byte) an edge can be late by one instruction: at most
    // 6 MCLK cycles.
    double mclk = calibratedFrequency(1_000_000);
    double tolerance = 6 / mclk * 1000 + resolutionMillis(mclk);
    var sclk = run.levels(5);
    var rising = edges(sclk, 1);
    var falling = edges(sclk, 0).stream().filter(t -> t > rising.get(0)).toList();
    assertEquals(8 * SPI_TX.length, rising.size(), "rising SCLK edges");
    assertEquals(8 * SPI_TX.length, falling.size(), "falling SCLK edges");
    for (int i = 0; i < rising.size(); i++) {
      assertEquals(2 / mclk * 1000, falling.get(i) - rising.get(i), tolerance, "high phase " + i);
      if (i % 8 != 0) {
        assertEquals(4 / mclk * 1000, rising.get(i) - rising.get(i - 1), tolerance, "period " + i);
      } else {
        // 8 bits: 7.5 periods from the first rising to the last falling edge.
        assertEquals(30 / mclk * 1000, falling.get(i + 7) - rising.get(i), tolerance, "byte " + i / 8);
      }
    }
    // USICKPH = 0: SDO changes on the rising edge and is valid on the falling
    // edge. MSB first. Each SCLK edge is its own report, in order.
    var bits = new ArrayList<Integer>();
    int lastSclk = 1;
    for (double[] change : run.changes) {
      int data = (int) change[3];
      int level = data >> 5 & 1;
      if (lastSclk == 1 && level == 0 && bits.size() < 8 * SPI_TX.length && change[0] > rising.get(0)) {
        bits.add(data >> 6 & 1);
      }
      lastSclk = level;
    }
    for (int i = 0; i < SPI_TX.length; i++) {
      int value = 0;
      for (int bit = 0; bit < 8; bit++) {
        value = value << 1 | bits.get(8 * i + bit);
      }
      assertEquals(SPI_TX[i], value, "byte " + i + " on SDO");
    }
  }

  @Test
  void usiUartClockedByTimerOutput() throws IOException {
    var run = new Run(MODE_USI_UART);
    run.runUntil(5);
    double mclk = calibratedFrequency(1_000_000);
    double tolerance = resolutionMillis(mclk);
    // TA0.0 on P1.5 (OUTMOD_4, TACCR0 = 51): low when P1DIR.5 is set, then it
    // toggles every 52 SMCLK cycles.
    var ta0 = run.levels(5);
    assertEquals(0, ta0.get(1)[1]);
    assertPeriod(52 / mclk * 1000, ta0.stream().skip(2).map(change -> change[0]).toList(), tolerance);
    // USICLK follows TA0.0: one bit per period of 104 SMCLK cycles.
    var sdo = run.levels(6);
    assertEquals("Hi", decodeUart(sdo, 104 / mclk * 1000, tolerance));
    assertEquals(1, sdo.get(sdo.size() - 1)[1], "the line stays at the stop bit");
  }

  @Test
  void usiSpiSlaveShiftsOnTheExternalClock() throws IOException {
    var run = new Run(MODE_USI_SLAVE);
    int[] sent = { 0x5a, 0xc3, 0x81 };
    int[] sdo = new int[sent.length];
    double time = 1;
    for (int i = 0; i < sent.length; i++) {
      int index = i;
      for (int bit = 7; bit >= 0; bit--) {
        run.pin(time, 7, (sent[i] >> bit & 1) != 0 ? PinState.HI : PinState.LOW);
        // USICKPH = 1: SDO is valid before the first edge, and both sides
        // sample on the rising edge.
        run.at(time + 0.025, () -> {
          sdo[index] = sdo[index] << 1 | (run.port1.getOutput(6) == PinState.HI ? 1 : 0);
          run.port1.setPinState(5, PinState.HI);
        });
        run.pin(time + 0.05, 5, PinState.LOW);
        time += 0.1;
      }
      // Time for the interrupt routine to load the next byte.
      time += 0.5;
    }
    run.runUntil(time);
    assertEquals(sent.length, run.byteValue("capture_count"));
    for (int i = 0; i < sent.length; i++) {
      assertEquals(sent[i], run.word("captures", i), "received byte " + i);
      assertEquals(SPI_TX[i], sdo[i], "byte " + i + " on SDO");
    }
  }

  @Test
  void timerOutputModeResetSetMakesPwm() throws IOException {
    var run = new Run(MODE_PWM);
    run.runUntil(10);
    double mclk = calibratedFrequency(1_000_000);
    double tolerance = resolutionMillis(mclk);
    var levels = run.levels(2);
    var rising = edges(levels, 1);
    var falling = edges(levels, 0);
    // OUTMOD_7: set when TAR counts to TACCR0 = 999, reset when it counts to
    // TACCR1 = 250. High for 251 of 1000 SMCLK cycles.
    assertPeriod(1000 / mclk * 1000, rising, tolerance);
    for (double rise : rising) {
      double fall = falling.stream().filter(t -> t > rise).findFirst().orElseThrow();
      assertEquals(251 / mclk * 1000, fall - rise, tolerance, "high phase at " + rise + " ms");
    }
  }
}
