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

package se.sics.mspsim.core;

import se.sics.mspsim.core.EmulationLogger.WarningType;
import se.sics.mspsim.util.Utils;

/**
 * Basic Clock Module+ of the MSP430x2xx family (SLAU144, chapter 5), as found
 * in the MSP430F2xx and MSP430G2xx devices.
 *
 * <p>The DCO frequency is modelled from the typical values in the device
 * datasheet: one frequency per RSELx at DCOx = 3, a constant ratio S_DCO
 * between neighbouring DCOx taps, and the datasheet formula for the
 * MODx-modulated average frequency. Factory calibration constants
 * (CALBC1_xMHZ/CALDCO_xMHZ) that match this model are written to information
 * segment A, unless the firmware image already contains them.
 *
 * <p>Known limitation: the serial peripherals (USART, USCI, eUSCI) count
 * SMCLK in CPU cycles, so their timing is only exact when SMCLK and MCLK run
 * at the same rate.
 */
public class BasicClockModulePlus extends ClockSystem {

  private static final int BCSCTL3 = 0x53;
  private static final int DCOCTL = 0x56;
  private static final int BCSCTL1 = 0x57;
  private static final int BCSCTL2 = 0x58;

  // BCSCTL1
  private static final int XT2OFF = 0x80;
  private static final int XTS = 0x40;
  // BCSCTL2
  private static final int SELS = 0x08;
  private static final int DCOR = 0x01;
  // BCSCTL3
  private static final int XT2OF = 0x02;
  private static final int LFXT1OF = 0x01;
  // IFG1
  private static final int OFIFG = 0x02;

  /** Unit of MSPSim's virtual time: one tick of this frequency. */
  public static final int TIME_BASE_FREQUENCY = 32_000_000;

  /** Frequency step between DCOx and DCOx + 1 (S_DCO, typical). */
  public static final double DCO_STEP = 1.08;

  /**
   * Typical fDCO(RSELx, DCOx = 3) in Hz from the MSP430G22x0 datasheet
   * (SLAS753E). The datasheet gives no typical value for RSELx = 7, 12 and
   * 14; the geometric mean of the neighbours is used, which lies inside the
   * specified min/max range in all three cases.
   */
  public static final double[] G2XX_DCO_FREQUENCIES = {
    0.12e6, 0.15e6, 0.21e6, 0.30e6, 0.41e6, 0.58e6, 0.80e6, Math.sqrt(0.80e6 * 1.6e6),
    1.6e6, 2.3e6, 3.4e6, 4.25e6, Math.sqrt(4.25e6 * 7.8e6), 7.8e6, Math.sqrt(7.8e6 * 15.25e6), 15.25e6
  };

  /** Typical VLO frequency (fVLO). */
  public static final int DEFAULT_VLO_FREQUENCY = 12_000;
  /** Frequency of a watch crystal on LFXT1 in low-frequency mode. */
  public static final int LFXT1_WATCH_CRYSTAL_FREQUENCY = 32_768;

  /** Calibrated frequencies and the address of their CALDCO_xMHZ byte. */
  private static final int[][] CALIBRATIONS = {
    { 16_000_000, 0x10F8 }, { 12_000_000, 0x10FA }, { 8_000_000, 0x10FC }, { 1_000_000, 0x10FE }
  };
  private static final int TAG_DCO_30_ADDRESS = 0x10F6;
  private static final int TAG_DCO_30 = 0x01;

  private final Timer[] timers;
  private final double[] dcoFrequencies;
  private final boolean hasLfxt1;
  private final boolean hasXt2;

  private int lfxt1Frequency = LFXT1_WATCH_CRYSTAL_FREQUENCY;
  private int xt2Frequency;
  private int vloFrequency = DEFAULT_VLO_FREQUENCY;
  private double dcoScale = 1.0;

  private int dcoctl;
  private int bcsctl1;
  private int bcsctl2;
  private int bcsctl3;

  private int dcoFrequency;
  private int mclkFrequency;
  private int smclkFrequency;
  private int aclkFrequency;
  private int faultFlags;
  private boolean warnedDcor;
  private int stoppedClocks;

  /**
   * Creates a Basic Clock Module+.
   *
   * @param cpu            the CPU
   * @param memory         the memory, already loaded with the firmware image
   * @param timers         the timers to notify when clock frequencies change
   * @param dcoFrequencies typical fDCO(RSELx, 3) for RSELx = 0..15, in Hz
   * @param hasLfxt1       whether the device has LFXT1 oscillator pins
   * @param hasXt2         whether the device has an XT2 oscillator
   */
  public BasicClockModulePlus(MSP430Core cpu, int[] memory, Timer[] timers,
                              double[] dcoFrequencies, boolean hasLfxt1, boolean hasXt2) {
    super("BasicClockModulePlus", cpu, memory, 0);
    if (dcoFrequencies.length != 16) {
      throw new IllegalArgumentException("need 16 DCO frequencies, got " + dcoFrequencies.length);
    }
    this.timers = timers;
    this.dcoFrequencies = dcoFrequencies.clone();
    this.hasLfxt1 = hasLfxt1;
    this.hasXt2 = hasXt2;
    installCalibrationData(memory);
  }

  @Override
  public int getMaxDCOFrequency() {
    return TIME_BASE_FREQUENCY;
  }

  @Override
  public int getAddressRangeMin() {
    return BCSCTL3;
  }

  @Override
  public int getAddressRangeMax() {
    return BCSCTL2;
  }

  @Override
  public void reset(int type) {
    dcoctl = 0x60;
    bcsctl1 = 0x87;
    bcsctl2 = 0x00;
    bcsctl3 = 0x05;
    // Without a crystal, ACLK has no source until the firmware selects the
    // VLO; that is the reset state of the hardware, so do not warn about it.
    updateClocks(cpu.cycles, false);
  }

  @Override
  public int read(int address, boolean word, long cycles) {
    int value = readByte(address);
    if (word) {
      value |= readByte((address + 1) & 0xffff) << 8;
    }
    return value;
  }

  private int readByte(int address) {
    return switch (address) {
      case BCSCTL3 -> (bcsctl3 & ~(XT2OF | LFXT1OF)) | faultFlags;
      case DCOCTL -> dcoctl;
      case BCSCTL1 -> bcsctl1;
      case BCSCTL2 -> bcsctl2;
      default -> memory[address] & 0xff;
    };
  }

  @Override
  public void write(int address, int data, boolean word, long cycles) {
    writeByte(address, data & 0xff);
    if (word) {
      writeByte((address + 1) & 0xffff, (data >> 8) & 0xff);
    }
    updateClocks(cycles);
  }

  private void writeByte(int address, int value) {
    if (DEBUG) log("write " + Utils.hex16(address) + " = " + Utils.hex8(value));
    switch (address) {
      case BCSCTL3 -> bcsctl3 = value;
      case DCOCTL -> dcoctl = value;
      case BCSCTL1 -> bcsctl1 = value;
      case BCSCTL2 -> bcsctl2 = value;
      default -> memory[address] = value;
    }
  }

  /** Sets the VLO frequency, for example as measured on a real device. */
  public void setVLOFrequency(int frequency) {
    vloFrequency = frequency;
    updateClocks(cpu.cycles);
  }

  /** Sets the frequency of the crystal or external clock on LFXT1. */
  public void setLFXT1Frequency(int frequency) {
    lfxt1Frequency = frequency;
    updateClocks(cpu.cycles);
  }

  /** Sets the frequency of the crystal or external clock on XT2. */
  public void setXT2Frequency(int frequency) {
    xt2Frequency = frequency;
    updateClocks(cpu.cycles);
  }

  /**
   * Scales all DCO frequencies, to model a device that deviates from the
   * typical values. The calibration constants are not changed, so the
   * calibrated frequencies deviate by the same factor, as they do on a real
   * device that runs away from its calibration temperature and voltage.
   */
  public void setDCOScale(double scale) {
    dcoScale = scale;
    updateClocks(cpu.cycles);
  }

  public int getDCOFrequency() {
    return dcoFrequency;
  }

  public int getMCLKFrequency() {
    return mclkFrequency;
  }

  public int getSMCLKFrequency() {
    return smclkFrequency;
  }

  public int getACLKFrequency() {
    return aclkFrequency;
  }

  public int getVLOFrequency() {
    return vloFrequency;
  }

  /**
   * Returns the model's DCO frequency for a DCOCTL/BCSCTL1 setting, without
   * the scale set with {@link #setDCOScale(double)}.
   */
  public static double modelDCOFrequency(double[] dcoFrequencies, int bcsctl1, int dcoctl) {
    int rsel = bcsctl1 & 0x0f;
    int dco = (dcoctl >> 5) & 0x07;
    int mod = dcoctl & 0x1f;
    double fDco = dcoFrequencies[rsel] * Math.pow(DCO_STEP, dco - 3);
    if (dco == 7) {
      // MODx has no effect when DCOx = 7.
      return fDco;
    }
    double fDcoNext = fDco * DCO_STEP;
    return 32 * fDco * fDcoNext / (mod * fDco + (32 - mod) * fDcoNext);
  }

  /**
   * Returns the {BCSCTL1, DCOCTL} pair whose model frequency is closest to
   * the target frequency, in the format of the CALBC1_xMHZ/CALDCO_xMHZ
   * calibration constants.
   */
  public static int[] calibrate(double[] dcoFrequencies, double targetFrequency) {
    int[] best = null;
    double bestError = Double.MAX_VALUE;
    for (int rsel = 0; rsel < 16; rsel++) {
      for (int dco = 0; dco < 8; dco++) {
        for (int mod = 0; mod < (dco == 7 ? 1 : 32); mod++) {
          int bcs = XT2OFF | rsel;
          int dcoCtl = (dco << 5) | mod;
          double error = Math.abs(modelDCOFrequency(dcoFrequencies, bcs, dcoCtl) - targetFrequency);
          if (error < bestError) {
            bestError = error;
            best = new int[] { bcs, dcoCtl };
          }
        }
      }
    }
    return best;
  }

  /*
   * Writes TAG_DCO_30 and the DCO calibration constants to information
   * segment A, unless the firmware image provides that area itself.
   * Unprogrammed information memory reads as 0xff (erased). 0x00 and -1
   * also count as unprogrammed, for memory that a caller loads itself.
   */
  private void installCalibrationData(int[] memory) {
    for (int address = TAG_DCO_30_ADDRESS; address <= 0x10FF; address++) {
      int value = memory[address];
      if (value != 0 && value != 0xff && value != -1) {
        return;
      }
    }
    memory[TAG_DCO_30_ADDRESS] = TAG_DCO_30;
    memory[TAG_DCO_30_ADDRESS + 1] = 2 * CALIBRATIONS.length;
    for (int[] calibration : CALIBRATIONS) {
      int[] values = calibrate(dcoFrequencies, calibration[0]);
      memory[calibration[1]] = values[1];
      memory[calibration[1] + 1] = values[0];
    }
  }

  /* LFXT1CLK or VLOCLK, 0 if the selected source is not available. */
  private int lfxt1Clock() {
    boolean lowFrequencyMode = (bcsctl1 & XTS) == 0;
    int lfxt1Select = (bcsctl3 >> 4) & 3;
    if (lowFrequencyMode && lfxt1Select == 2) {
      return vloFrequency;
    }
    if (!hasLfxt1 || (lowFrequencyMode && lfxt1Select == 1)) {
      return 0;
    }
    return lfxt1Frequency;
  }

  /* XT2CLK, 0 if the device has no XT2 or it is switched off. */
  private int xt2Clock() {
    if (!hasXt2 || (bcsctl1 & XT2OFF) != 0) {
      return 0;
    }
    return xt2Frequency;
  }

  private void updateClocks(long cycles) {
    updateClocks(cycles, true);
  }

  private void updateClocks(long cycles, boolean warnStoppedClocks) {
    if ((bcsctl2 & DCOR) != 0 && !warnedDcor) {
      warnedDcor = true;
      logw(WarningType.EXECUTION, "DCOR (external DCO resistor) is not emulated; using the internal resistor");
    }
    dcoFrequency = (int) Math.round(dcoScale * modelDCOFrequency(dcoFrequencies, bcsctl1, dcoctl));

    int lfxt1 = lfxt1Clock();
    int xt2 = xt2Clock();
    // XT2CLK, or LFXT1CLK/VLOCLK on devices without XT2 (SELMx = 10, SELS = 1).
    int alternate = hasXt2 ? xt2 : lfxt1;

    int newFaultFlags = (lfxt1 == 0 ? LFXT1OF : 0) | (hasXt2 && xt2 == 0 ? XT2OF : 0);
    if (newFaultFlags != 0 && newFaultFlags != faultFlags) {
      cpu.getSFR().setBitIFG(0, OFIFG);
    }
    faultFlags = newFaultFlags;

    int mclk = switch ((bcsctl2 >> 6) & 3) {
      case 2 -> alternate;
      case 3 -> lfxt1;
      default -> dcoFrequency;
    };
    if (mclk == 0) {
      // Fail-safe: MCLK falls back to DCOCLK when its oscillator fails.
      mclk = dcoFrequency;
    }
    int smclk = (bcsctl2 & SELS) != 0 ? alternate : dcoFrequency;

    int newMclk = mclk >> ((bcsctl2 >> 4) & 3);
    int newSmclk = smclk >> ((bcsctl2 >> 1) & 3);
    int newAclk = lfxt1 >> ((bcsctl1 >> 4) & 3);
    int newStoppedClocks = (newAclk == 0 ? 1 : 0) | (newSmclk == 0 ? 2 : 0);
    if (warnStoppedClocks && newStoppedClocks != 0 && newStoppedClocks != stoppedClocks) {
      logw(WarningType.EXECUTION, "Clock source not available: ACLK=" + newAclk + " Hz, SMCLK=" + newSmclk
          + " Hz; the emulated clock runs at 1 Hz");
    }
    stoppedClocks = newStoppedClocks;
    // MSPSim's peripherals cannot handle a stopped clock.
    newAclk = Math.max(newAclk, 1);
    newSmclk = Math.max(newSmclk, 1);

    if (newMclk != mclkFrequency || newSmclk != smclkFrequency) {
      mclkFrequency = newMclk;
      smclkFrequency = newSmclk;
      cpu.setDCOFrq(mclkFrequency, smclkFrequency);
      updateTimers(cycles);
    }
    if (newAclk != aclkFrequency) {
      aclkFrequency = newAclk;
      cpu.setACLKFrq(aclkFrequency);
      updateTimers(cycles);
    }
  }

  private void updateTimers(long cycles) {
    if (timers != null) {
      for (Timer timer : timers) {
        timer.resetCounter(cycles);
      }
    }
  }

  @Override
  public void interruptServiced(int vector) {
  }

  @Override
  public String info() {
    return "  DCO: " + dcoFrequency + " Hz  MCLK: " + mclkFrequency + " Hz  SMCLK: " + smclkFrequency
        + " Hz  ACLK: " + aclkFrequency + " Hz  VLO: " + vloFrequency + " Hz"
        + "\n  DCOCTL: " + Utils.hex8(dcoctl) + "  BCSCTL1: " + Utils.hex8(bcsctl1)
        + "  BCSCTL2: " + Utils.hex8(bcsctl2) + "  BCSCTL3: " + Utils.hex8(read(BCSCTL3, false, 0));
  }
}
