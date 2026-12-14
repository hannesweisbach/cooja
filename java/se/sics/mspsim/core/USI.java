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
import se.sics.mspsim.core.IOPort.PinState;
import se.sics.mspsim.util.Utils;

/**
 * The Universal Serial Interface (USI) of the MSP430x2xx family (SLAU144,
 * chapter 14) in SPI mode, at the level of its pins.
 * <p>
 * A shift clock drives the bit counter and the shift register: on its rising
 * edge, USICNTx decrements and USISR samples SDI; on its falling edge, the
 * output latch passes the MSB (or LSB) of USISR to SDO. The latch is
 * transparent while the shift clock is low or USIGE is set. In master mode,
 * the shift clock comes from USICLK, the selected clock divided by USIDIVx,
 * which runs while USIIFG = 0 and USICNTx &gt; 0. SCLK is USICLK, inverted
 * if USICKPL is set. In slave mode, the shift clock comes from the SCLK pin.
 * USICKPH selects the SCLK edge that shifts: with USICKPH = 0, the shift
 * clock is the inverse of (SCLK xor USICKPL).
 * <p>
 * The clock sources are ACLK, SMCLK, the USISWCLK bit and the output units
 * of Timer_A (TACCR0 to TACCR2). USICLK from ACLK or SMCLK is scheduled in
 * time; from USISWCLK or a timer output, it follows the edges of that signal.
 * <p>
 * The reset state of the output latch is not documented; it is 0 here.
 * Like all events, clock edges are run after the instruction in which they
 * are due, so while the CPU runs an edge can be late by one instruction.
 * <p>
 * Not emulated: I2C mode (START and STOP detection, SCL hold, arbitration,
 * open-drain outputs) and the SCLK clock source (USISSELx = 0).
 */
public class USI extends IOUnit {

  // USICTL0
  public static final int USIPE7 = 0x80;
  public static final int USIPE6 = 0x40;
  public static final int USIPE5 = 0x20;
  public static final int USILSB = 0x10;
  public static final int USIMST = 0x08;
  public static final int USIGE = 0x04;
  public static final int USIOE = 0x02;
  public static final int USISWRST = 0x01;

  // USICTL1
  public static final int USICKPH = 0x80;
  public static final int USII2C = 0x40;
  public static final int USISTTIE = 0x20;
  public static final int USIIE = 0x10;
  public static final int USIAL = 0x08;
  public static final int USISTP = 0x04;
  public static final int USISTTIFG = 0x02;
  public static final int USIIFG = 0x01;

  // USICKCTL
  public static final int USICKPL = 0x02;
  public static final int USISWCLK = 0x01;

  // USICNT
  public static final int USISCLREL = 0x80;
  public static final int USI16B = 0x40;
  public static final int USIIFGCC = 0x20;
  public static final int USICNT_MASK = 0x1f;

  // Register offsets.
  private static final int CTL0 = 0;
  private static final int CTL1 = 1;
  private static final int CKCTL = 2;
  private static final int CNT = 3;
  private static final int SRL = 4;
  private static final int SRH = 5;

  // USISSELx.
  private static final int SSEL_SCLK = 0;
  private static final int SSEL_ACLK = 1;
  private static final int SSEL_SWCLK = 4;
  private static final int SSEL_TACCR0 = 5;

  // Flags that USISWRST holds in their reset state; USIIFG is held set.
  private static final int RESET_FLAGS = USISTTIFG | USISTP | USIAL;

  private final int vector;
  private final IOPort port;
  private final int sclkPin;
  private final int sdiPin;
  private final boolean sdoSdiNeedSel;
  private Timer timer;

  private int ctl0;
  private int ctl1;
  private int ckctl;
  private int cnt;
  private int sr;

  // USICLK of the master: inactive low.
  private boolean usiclk;
  private boolean shiftClock;
  // The output latch, which drives SDO.
  private boolean latch;
  // Rising edges of the clock source that the divider has counted.
  private int dividerCount;
  // Time (in getTime() ticks) of the next USICLK edge from ACLK or SMCLK.
  private double nextEdge;
  private boolean warnedI2C;

  private final TimeEvent clockEvent = new TimeEvent(0, "USI clock") {
    @Override
    public void execute(long t) {
      internalClockEdge();
    }
  };

  /**
   * Creates the USI and its functions on the pins of a port.
   *
   * @param sclk the SCLK pin, selected with USIPE5
   * @param sdo the SDO pin, selected with USIPE6
   * @param sdi the SDI pin, selected with USIPE7
   * @param sdoSdiNeedSel true if SDO and SDI also need the pin's PxSEL bit
   *        (MSP430G2230: SLAS753, tables 18 and 19)
   */
  public USI(MSP430Core cpu, int[] memory, int offset, int vector, IOPort port, int sclk, int sdo, int sdi,
      boolean sdoSdiNeedSel) {
    super("USI", "USI", cpu, memory, offset);
    this.vector = vector;
    this.port = port;
    this.sclkPin = sclk;
    this.sdiPin = sdi;
    this.sdoSdiNeedSel = sdoSdiNeedSel;
    port.addPinFunction(sclk, new IOPort.PinFunction() {
      @Override
      public boolean isSelected(boolean sel, boolean dir) {
        return (ctl0 & USIPE5) != 0;
      }

      @Override
      public PinState output() {
        if (!isMaster() || isI2C()) {
          return null;
        }
        return usiclk != ((ckctl & USICKPL) != 0) ? PinState.HI : PinState.LOW;
      }
    });
    port.addPinFunction(sdo, new IOPort.PinFunction() {
      @Override
      public boolean isSelected(boolean sel, boolean dir) {
        return (ctl0 & USIPE6) != 0 && (sel || !sdoSdiNeedSel);
      }

      @Override
      public PinState output() {
        if ((ctl0 & USIOE) == 0 || isI2C()) {
          return null;
        }
        return latch ? PinState.HI : PinState.LOW;
      }
    });
    port.addPinFunction(sdi, new IOPort.PinFunction() {
      @Override
      public boolean isSelected(boolean sel, boolean dir) {
        return (ctl0 & USIPE7) != 0 && (sel || !sdoSdiNeedSel);
      }

      @Override
      public PinState output() {
        return null;
      }
    });
    port.addPinInputListener(sclk, (source, pin, state) -> {
      if (!isMaster()) {
        update();
      }
    });
    reset(0);
  }

  /** Connects the Timer_A output units, the clock sources TACCR0 to TACCR2. */
  public void setTimer(Timer timer) {
    this.timer = timer;
    for (int i = 0; i < Math.min(3, timer.getCCRCount()); i++) {
      timer.addOutputListener(i, (source, index, level) -> {
        if (isMaster() && clockSource() == SSEL_TACCR0 + index) {
          sourceEdge(level);
        }
      });
    }
  }

  @Override
  public void reset(int type) {
    ctl0 = USISWRST;
    ctl1 = USIIFG;
    ckctl = 0;
    cnt = 0;
    // USISR is unchanged.
    usiclk = false;
    dividerCount = 0;
    clockEvent.remove();
    shiftClock = shiftClockLevel();
    update();
  }

  @Override
  public int read(int address, boolean word, long cycles) {
    int index = address - offset;
    if (word) {
      index &= ~1;
      return readRegister(index) | readRegister(index + 1) << 8;
    }
    return readRegister(index);
  }

  private int readRegister(int index) {
    return switch (index) {
      case CTL0 -> ctl0;
      case CTL1 -> ctl1;
      case CKCTL -> ckctl;
      case CNT -> cnt;
      case SRL -> sr & 0xff;
      case SRH -> sr >> 8;
      default -> 0;
    };
  }

  @Override
  public void write(int address, int value, boolean word, long cycles) {
    int index = address - offset;
    if (DEBUG) {
      log("write " + Utils.hex(address, 4) + " = " + Utils.hex(value, word ? 4 : 2));
    }
    if (word) {
      index &= ~1;
      writeRegister(index, value & 0xff);
      writeRegister(index + 1, (value >> 8) & 0xff);
    } else {
      writeRegister(index, value & 0xff);
    }
    update();
    startClock();
  }

  private void writeRegister(int index, int value) {
    switch (index) {
      case CTL0 -> ctl0 = value;
      case CTL1 -> {
        ctl1 = value;
        if ((ctl1 & USII2C) != 0 && !warnedI2C) {
          warnedI2C = true;
          logw(WarningType.EMULATION_ERROR, "USI I2C mode is not emulated");
        }
      }
      case CKCTL -> {
        int old = ckctl;
        ckctl = value;
        if (clockSource() != ((old >> 2) & 7) || ((old ^ value) & 0xe0) != 0) {
          // Another source or divider: start the clock anew.
          clockEvent.remove();
          dividerCount = 0;
        }
        if (clockSource() == SSEL_SWCLK && ((old ^ value) & USISWCLK) != 0) {
          sourceEdge((value & USISWCLK) != 0);
        }
      }
      case CNT -> {
        cnt = value;
        if ((cnt & USICNT_MASK) == 0) {
          ctl1 |= USIIFG;
        } else if ((cnt & USIIFGCC) == 0) {
          ctl1 &= ~(USIIFG | USISTP);
        }
      }
      case SRL -> sr = (sr & 0xff00) | value;
      case SRH -> sr = (sr & 0x00ff) | value << 8;
      default -> { }
    }
  }

  @Override
  public void interruptServiced(int vector) {
    // The flags are cleared by software.
  }

  private boolean isMaster() {
    return (ctl0 & USIMST) != 0;
  }

  private boolean isI2C() {
    return (ctl1 & USII2C) != 0;
  }

  private boolean inReset() {
    return (ctl0 & USISWRST) != 0;
  }

  private int clockSource() {
    return (ckctl >> 2) & 7;
  }

  private int count() {
    return cnt & USICNT_MASK;
  }

  private int bits() {
    return (cnt & USI16B) != 0 ? 16 : 8;
  }

  /** True while USICLK may start a new period. */
  private boolean clockEnabled() {
    return isMaster() && !inReset() && (ctl1 & USIIFG) == 0 && count() > 0;
  }

  /** The shift clock from USICLK or the SCLK pin, polarity and phase. */
  private boolean shiftClockLevel() {
    boolean clock;
    if (isMaster()) {
      clock = usiclk;
    } else if ((ctl0 & USIPE5) != 0) {
      clock = (port.getPinState(sclkPin) == PinState.HI) != ((ckctl & USICKPL) != 0);
    } else {
      clock = false;
    }
    return (ctl1 & USICKPH) != 0 ? clock : !clock;
  }

  /** The bit of USISR at the output: its MSB, or its LSB if USILSB is set. */
  private boolean outputBit() {
    int bit = (ctl0 & USILSB) != 0 ? 0 : bits() - 1;
    return (sr >> bit & 1) != 0;
  }

  /**
   * Brings the USI up to date after a register write or a clock edge: held
   * flags, the shift clock, the output latch, the interrupt, the pins and the
   * clock generation.
   */
  private void update() {
    if (inReset()) {
      ctl1 = (ctl1 & ~RESET_FLAGS) | USIIFG;
    }
    boolean level = shiftClockLevel();
    if (level != shiftClock) {
      shiftClock = level;
      if (level && !inReset() && count() > 0) {
        shift();
      }
    }
    if (!shiftClock || (ctl0 & USIGE) != 0) {
      latch = outputBit();
    }
    boolean pending = (ctl1 & USIIE) != 0 && (ctl1 & USIIFG) != 0
        || (ctl1 & USISTTIE) != 0 && (ctl1 & USISTTIFG) != 0;
    cpu.flagInterrupt(vector, this, pending);
    port.pinFunctionChanged();
  }

  /** Starts USICLK from ACLK or SMCLK if it may run and is not running. */
  private void startClock() {
    if (clockEnabled() && isInternalClock() && !clockEvent.isScheduled()) {
      nextEdge = cpu.getTime() + halfPeriod();
      cpu.scheduleTimeEvent(clockEvent, (long) Math.ceil(nextEdge));
    }
  }

  /** A rising edge of the shift clock: samples SDI, shifts and counts. */
  private void shift() {
    boolean sdi = (ctl0 & USIPE7) != 0 && (!sdoSdiNeedSel || (port.getSelect() >> sdiPin & 1) != 0);
    boolean in = sdi && port.getPinState(sdiPin) == PinState.HI;
    int bits = bits();
    int mask = (1 << bits) - 1;
    int data = sr & mask;
    if ((ctl0 & USILSB) != 0) {
      data = data >> 1 | (in ? 1 << (bits - 1) : 0);
    } else {
      data = (data << 1 & mask) | (in ? 1 : 0);
    }
    sr = (sr & ~mask) | data;
    int count = count() - 1;
    cnt = (cnt & ~USICNT_MASK) | count;
    if (count == 0) {
      ctl1 |= USIIFG;
    }
  }

  private void setUsiclk(boolean level) {
    usiclk = level;
    update();
  }

  /**
   * An edge of a clock source that is a signal (USISWCLK or a timer output).
   * The divider counts rising edges; USICLK toggles every USIDIVx / 2 of them,
   * or follows the source if USIDIVx is 1. A started period is finished.
   */
  private void sourceEdge(boolean rising) {
    int divider = 1 << (ckctl >> 5);
    if (divider == 1) {
      if (rising && !usiclk && clockEnabled()) {
        setUsiclk(true);
      } else if (!rising && usiclk) {
        setUsiclk(false);
      }
      return;
    }
    if (!rising) {
      return;
    }
    if (!usiclk && !clockEnabled()) {
      dividerCount = 0;
      return;
    }
    if (++dividerCount >= divider / 2) {
      dividerCount = 0;
      setUsiclk(!usiclk);
    }
  }

  private boolean isInternalClock() {
    int source = clockSource();
    return source >= SSEL_ACLK && source < SSEL_SWCLK;
  }

  /** Half a USICLK period from ACLK or SMCLK, in getTime() ticks. */
  private double halfPeriod() {
    int frequency = clockSource() == SSEL_ACLK ? cpu.aclkFrq : cpu.smclkFrq;
    int divider = 1 << (ckctl >> 5);
    return cpu.getTimeFrequency() * (double) divider / (2.0 * Math.max(frequency, 1));
  }

  /** The next edge of USICLK from ACLK or SMCLK. A started period is finished. */
  private void internalClockEdge() {
    if (usiclk) {
      setUsiclk(false);
    } else if (clockEnabled()) {
      setUsiclk(true);
    } else {
      return;
    }
    if ((usiclk || clockEnabled()) && isInternalClock()) {
      nextEdge += halfPeriod();
      long time = Math.max((long) Math.ceil(nextEdge), cpu.getTime() + 1);
      cpu.scheduleTimeEvent(clockEvent, time);
    }
  }

  @Override
  public String info() {
    return " USICTL0: $" + Utils.hex(ctl0, 2) + " USICTL1: $" + Utils.hex(ctl1, 2)
        + " USICKCTL: $" + Utils.hex(ckctl, 2) + " USICNT: $" + Utils.hex(cnt, 2)
        + " USISR: $" + Utils.hex(sr, 4) + (timer == null ? "" : " (Timer_A connected)");
  }
}
