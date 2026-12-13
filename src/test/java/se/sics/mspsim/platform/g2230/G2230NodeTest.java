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

  private static final double[] DCO = BasicClockModulePlus.G2XX_DCO_FREQUENCIES;

  /** One firmware run; records P1 outputs and output directions on each port write. */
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
          new double[] { cpu.getTimeMillis(), port1.getOut(), port1.getDirection() }));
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
}
