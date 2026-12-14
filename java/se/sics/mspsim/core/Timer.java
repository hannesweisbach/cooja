/*
 * Copyright (c) 2007-2012, Swedish Institute of Computer Science.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name of the Institute nor the names of its contributors
 *    may be used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE INSTITUTE AND CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE INSTITUTE OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 * OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 *
 * This file is part of MSPSim.
 *
 * -----------------------------------------------------------------
 *
 * Timer
 *
 * Author  : Joakim Eriksson
 * Created : Sun Oct 21 22:00:00 2007
 */

package se.sics.mspsim.core;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import se.sics.mspsim.core.EmulationLogger.WarningType;
import se.sics.mspsim.util.Utils;

/**
 * Timer_A and Timer_B.
 * <p>
 * The counter is not ticked. It is computed from the CPU cycles: at cycle
 * counterStart the timer was at phase counterAcc of its counting period, and
 * it advances one phase every 'divider' CPU (MCLK) cycles. The period is
 * TxCCR0 + 1 ticks in up mode, 0x10000 ticks in continuous mode and
 * 2 * TxCCR0 ticks in up/down mode. Compares, the overflow (TxIFG) and
 * captures of ACLK are scheduled as cycle events at the cycle of the timer
 * clock tick on which they happen. The count is restarted from the current
 * phase whenever the timer clock or the period changes.
 * <p>
 * Capture inputs from port pins are reported by IOPort, see
 * {@link IOPort#setTimerCapture}. The output units change their signal OUTx
 * at the compares (EQUx and EQU0) as the output mode says; see
 * {@link #addOutputListener} and {@link #connectOutput}. Not emulated:
 * external timer clocks (TxCLK, INCLK, counted as SMCLK), synchronized
 * capture (SCS), and the Timer_B counter length and compare latches.
 */
public class Timer extends IOUnit {

  /** Is told about each change of the signal OUTx of an output unit. */
  public interface OutputListener {
    void outputChanged(Timer timer, int ccrIndex, boolean level);
  }

  public static final int TBIV = 0x011e;
  public static final int TAIV = 0x012e;

  public static final int TCTL = 0;
  public static final int TCCTL0 = 2;
  public static final int TCCTL1 = 4;
  public static final int TCCTL2 = 6;
  public static final int TCCTL3 = 8;
  public static final int TCCTL4 = 0xa;
  public static final int TCCTL5 = 0xc;
  public static final int TCCTL6 = 0xe;

  public static final int TR = 0x10;
  public static final int TCCR0 = 0x12;
  public static final int TCCR1 = 0x14;
  public static final int TCCR2 = 0x16;
  public static final int TCCR3 = 0x18;
  public static final int TCCR4 = 0x1a;
  public static final int TCCR5 = 0x1c;
  public static final int TCCR6 = 0x1e;

  public static final int STOP = 0;
  public static final int UP = 1;
  public static final int CONTIN = 2;
  public static final int UPDWN = 3;

  // Different capture modes...
  public static final int CAP_NONE = 0;
  public static final int CAP_UP = 1;
  public static final int CAP_DWN = 2;
  public static final int CAP_BOTH = 3;

  public static final int TCLR = 0x4;

  public static final int SRC_ACLK = 0;
  public static final int SRC_MCLK = 1;
  public static final int SRC_SMCLK = 2;
  public static final int SRC_PORT = 0x100;
  public static final int SRC_GND = 0x200;
  public static final int SRC_VCC = 0x201;
  public static final int SRC_CAOUT = 0x202; // Internal ??? What is this?

  public static final int CC_I = 0x08;
  public static final int CC_IFG = 0x01; // Bit 0
  public static final int CC_COV = 0x02; // Bit 1
  public static final int CC_IE = 0x10;  // Bit 4
  public static final int CC_TRIGGER_INT = CC_IE | CC_IFG;

  public static final int CM_NONE = 0;
  public static final int CM_RISING = 1;
  public static final int CM_FALLING = 2;
  public static final int CM_BOTH = 3;

  // Input map for timer A
  public static final int[] TIMER_Ax149 = {
    SRC_PORT + 0x10, SRC_ACLK, SRC_SMCLK, SRC_PORT + 0x21, // Timer
    SRC_PORT + 0x11, SRC_PORT + 0x22, SRC_GND, SRC_VCC,    // Cap 0
    SRC_PORT + 0x12, SRC_CAOUT, SRC_GND, SRC_VCC,          // Cap 1
    SRC_PORT + 0x13, SRC_ACLK, SRC_GND, SRC_VCC            // Cap 2
  };

  // Input map for timer B (configurable in later versions for other MSP430 versions)
  public static final int[] TIMER_Bx149 = {
    SRC_PORT + 0x47, SRC_ACLK, SRC_SMCLK, SRC_PORT + 0x47, // Timer
    SRC_PORT + 0x40, SRC_PORT + 0x40, SRC_GND, SRC_VCC,    // Cap 0
    SRC_PORT + 0x41, SRC_PORT + 0x41, SRC_GND, SRC_VCC,    // Cap 1
    SRC_PORT + 0x42, SRC_PORT + 0x42, SRC_GND, SRC_VCC,    // Cap 2
    SRC_PORT + 0x43, SRC_PORT + 0x43, SRC_GND, SRC_VCC,    // Cap 3
    SRC_PORT + 0x44, SRC_PORT + 0x44, SRC_GND, SRC_VCC,    // Cap 4
    SRC_PORT + 0x45, SRC_PORT + 0x45, SRC_GND, SRC_VCC,    // Cap 5
    SRC_PORT + 0x46, SRC_ACLK, SRC_GND, SRC_VCC            // Cap 6
  };

  public static final String[] capNames = {
    "NONE", "RISING", "FALLING", "BOTH"
  };

  public static final String[] modeNames = {
      "STOP", "UP", "CONT", "UPDWN"
  };

  // Guards against rounding when a tick falls exactly on a cycle.
  private static final double TICK_EPSILON = 1e-9;

  private final int timerOverflow;
  private final int tiv;
  private final int ccr1Vector;
  private final int ccr0Vector;
  private final int[] srcMap;

  // Number of capture/compare registers.
  private final int noCompare;
  private final CCR[] ccr;

  // The IO registers
  private int tctl;
  private int inputDivider = 1;
  private int clockSource;
  private int mode;

  private boolean interruptEnable;
  private boolean interruptPending;
  private int lastTIV;

  // The count: at cycle counterStart the timer was at phase counterAcc, and
  // it advances one phase every divider CPU cycles.
  private long counterStart;
  private int counterAcc;
  private double divider = 1;
  private int clockSpeed;

  // The count at the last updateCounter(): ticks since counterStart, the
  // fraction of the current tick that has passed, the phase in the period,
  // and the counter register (TR).
  private long tickIndex;
  private double tickFraction;
  private int phase;
  private int counter;

  // Tick (since counterStart) of the next overflow.
  private long overflowTick;

  // ACLK, for captures of ACLK edges: a rising edge was at cycle aclkStart,
  // and one ACLK period has aclkPeriod CPU cycles.
  private long aclkStart;
  private double aclkPeriod = 1;

  /* this is class represents a capture and compare register */
  private class CCR extends TimeEvent {
      int tcctl;
      int tccr;

      int capMode;
      boolean captureOn;
      int inputSel;
      int inputSrc;
      boolean sync;
      int outMode;
      // The signal OUTx of the output unit.
      boolean out;
      final List<OutputListener> outputListeners = new ArrayList<>();

      // Tick (since counterStart) of the next compare, or -1.
      long expTick = -1;
      // ACLK half period of the next ACLK edge capture: even is rising.
      long aclkEdge;

      final int interruptVector;
      final int index;

      CCR(long time, String name, int vector, int index) {
          super(time, name);
          interruptVector = vector;
          this.index = index;
      }

      String getName() {
          return "CCR " + index;
      }

      void setOut(boolean level) {
          if (out != level) {
              out = level;
              for (OutputListener listener : outputListeners) {
                  listener.outputChanged(Timer.this, index, level);
              }
          }
      }

      @Override
      public void execute(long t) {
          if (expTick >= 0) {
              // TR counted to TCCRx.
              tcctl |= CC_IFG;
              int period = period();
              long ticks = period == 0 ? -1 : ticksUntilCounter((int) ((expTick + counterAcc) % period), tccr);
              expTick = ticks > 0 ? expTick + ticks : -1;
              if (expTick >= 0) {
                  cpu.scheduleCycleEvent(this, cycleOfTick(expTick));
              }
              if (DEBUG) log("COMPARE " + index + " at " + t + " TCCR: " + tccr);
              compareOutputs(this);
              triggerInterrupt(t);
          } else if (capturesAclk()) {
              // Events run after the instruction: capture at the edge.
              captureNow(time);
              aclkEdge += capMode == CM_BOTH ? 1 : 2;
              cpu.scheduleCycleEvent(this, cycleOfAclkEdge(aclkEdge));
          }
      }

      boolean capturesAclk() {
          return captureOn && inputSrc == SRC_ACLK && capMode != CM_NONE;
      }

      /** Schedules the next compare or ACLK capture from the current count. */
      void schedule(long cycles) {
          expTick = -1;
          if (!captureOn) {
              long ticks = ticksUntilCounter(phase, tccr);
              if (ticks > 0) {
                  expTick = tickIndex + ticks;
                  cpu.scheduleCycleEvent(this, cycleOfTick(expTick));
                  return;
              }
          } else if (capturesAclk()) {
              aclkEdge = nextAclkEdge(cycles, capMode);
              cpu.scheduleCycleEvent(this, cycleOfAclkEdge(aclkEdge));
              return;
          }
          remove();
      }

      void captureNow(long cycles) {
          updateCounter(cycles);
          if ((tcctl & CC_IFG) != 0) {
              tcctl |= CC_COV;
          }
          tccr = counter;
          tcctl |= CC_IFG;
          if (DEBUG) log("CAPTURE " + index + " at " + cycles + " TCCR: " + tccr);
          triggerInterrupt(cycles);
      }

      /* this method only takes care of the interrupt triggering! */
      void triggerInterrupt(long cycles) {
          /* trigger if trigger should be... */
          if ((tcctl & CC_TRIGGER_INT) == CC_TRIGGER_INT) {
              if (index == 0) {
                  if (DEBUG) log("triggering interrupt");
                  cpu.flagInterrupt(interruptVector, Timer.this, true);
              } else if (lastTIV == 0) {
                  lastTIV = index * 2;
                  if (DEBUG) log("triggering interrupt TIV: " + lastTIV);
                  cpu.flagInterrupt(interruptVector, Timer.this, true);
              } else if (lastTIV > index * 2) {
                  /* interrupt already triggered, but set to this lower IRQ */
                  lastTIV = index * 2;
              }
          }
      }

      String info() {
          return "CCR" + index + ":" +
          "  CM: " + capNames[capMode] +
          "  CCIS:" + inputSel + "  Source: " +
          getSourceName(inputSrc) +
          "  Capture: " + captureOn +
          " IFG: " + ((tcctl & CC_IFG) > 0) + " IE: " + ((tcctl & CC_IE) > 0);
      }
  }

  private final TimeEvent counterTrigger = new TimeEvent(0, "Timer Counter Trigger") {
      @Override
      public void execute(long t) {
          int period = period();
          if (period == 0) {
              return;
          }
          interruptPending = true;
          overflowTick += period;
          cpu.scheduleCycleEvent(this, cycleOfTick(overflowTick));
          triggerOverflowInterrupt();
      }
  };

  /**
   * Creates a new <code>Timer</code> instance.
   *
   */
  public Timer(MSP430Core cpu, int[] memory, MSP430Config.TimerConfig config) {
    super(config.name, config.name, cpu, memory, config.offset);
    this.srcMap = config.srcMap;
    noCompare = config.ccrCount;
    if (config.overflowIV != 0) {
      timerOverflow = config.overflowIV;
    } else if (Arrays.equals(srcMap, TIMER_Ax149)) {
      timerOverflow = 0x0a;
    } else {
      timerOverflow = 0x0e;
    }
    tiv = config.timerIVAddr;
    ccr0Vector = config.ccr0Vector;
    ccr1Vector = config.ccrXVector;

    counterTrigger.name += ' ' + config.name;

    ccr = new CCR[noCompare];
    for (int i = 0; i < noCompare; i++) {
        ccr[i] = new CCR(0, "CCR" + i + " " + config.name, i == 0 ? ccr0Vector : ccr1Vector, i);
    }

    reset(0);
  }

  @Override
  public void reset(int type) {
      for (CCR reg : ccr) {
          reg.remove();
          reg.expTick = -1;
          reg.aclkEdge = 0;
          reg.outMode = 0;
          reg.capMode = 0;
          reg.inputSel = 0;
          int src = 4 + reg.index * 4;
          reg.inputSrc = src < srcMap.length ? srcMap[src] : SRC_GND;
          reg.captureOn = false;
          reg.sync = false;
          reg.tcctl = 0;
          reg.tccr = 0;
      }
      counterTrigger.remove();
      for (CCR reg : ccr) {
          reg.setOut(false);
      }

      tctl = 0;
      lastTIV = 0;
      interruptEnable = false;
      interruptPending = false;
      clockSource = srcMap[0];
      mode = STOP;
      inputDivider = 1;
      divider = 1;
      clockSpeed = 0;
      counterStart = 0;
      counterAcc = 0;
      tickIndex = 0;
      tickFraction = 0;
      phase = 0;
      counter = 0;
      overflowTick = 0;
      aclkStart = 0;
      aclkPeriod = aclkCycles();
  }

  /**
   * The output units when TR counts to the TCCRx of reg (EQUx): the action of
   * reg's output mode, and for EQU0 also the TCCR0 action of all units.
   * Modes 2, 3, 6 and 7 are not useful for unit 0: its EQUx is EQU0.
   */
  private void compareOutputs(CCR reg) {
    switch (reg.outMode) {
      case 1, 3 -> reg.setOut(true);
      case 2, 4, 6 -> reg.setOut(!reg.out);
      case 5, 7 -> reg.setOut(false);
      default -> { }
    }
    if (reg.index == 0) {
      for (CCR unit : ccr) {
        switch (unit.outMode) {
          case 2, 3 -> unit.setOut(false);
          case 6, 7 -> unit.setOut(true);
          default -> { }
        }
      }
    }
  }

  /** Adds a listener for the signal OUTx of output unit ccrIndex. */
  public void addOutputListener(int ccrIndex, OutputListener listener) {
    ccr[ccrIndex].outputListeners.add(listener);
  }

  /** The signal OUTx of output unit ccrIndex. */
  public boolean getOutput(int ccrIndex) {
    return ccr[ccrIndex].out;
  }

  /** The number of capture/compare registers and output units. */
  public int getCCRCount() {
    return noCompare;
  }

  /**
   * Drives a port pin with output unit ccrIndex when the pin's PxSEL and
   * PxDIR bits are set. Connect the module functions that take precedence
   * over the timer output first.
   */
  public void connectOutput(int ccrIndex, IOPort port, int pin) {
    port.addPinFunction(pin, new IOPort.PinFunction() {
      @Override
      public boolean isSelected(boolean sel, boolean dir) {
        return sel && dir;
      }

      @Override
      public IOPort.PinState output() {
        return ccr[ccrIndex].out ? IOPort.PinState.HI : IOPort.PinState.LOW;
      }
    });
    addOutputListener(ccrIndex, (timer, index, level) -> port.pinFunctionChanged());
  }

  /** CPU cycles per tick of the timer clock. */
  private double clockDivider() {
    int frequency = switch (clockSource) {
      case SRC_ACLK -> cpu.aclkFrq;
      case SRC_MCLK -> cpu.dcoFrq;
      // External clock inputs are not emulated: count SMCLK instead.
      default -> cpu.smclkFrq;
    };
    return inputDivider * (double) cpu.dcoFrq / Math.max(frequency, 1);
  }

  /** CPU cycles per ACLK period. */
  private double aclkCycles() {
    return (double) cpu.dcoFrq / Math.max(cpu.aclkFrq, 1);
  }

  /** Timer clock ticks in one counting period, or 0 if the timer does not count. */
  private int period() {
    return switch (mode) {
      case UP -> ccr[0].tccr == 0 ? 0 : ccr[0].tccr + 1;
      case CONTIN -> 0x10000;
      case UPDWN -> 2 * ccr[0].tccr;
      default -> 0;
    };
  }

  /** The counter register (TR) at a phase of the counting period. */
  private int counterAt(int phase) {
    return mode == UPDWN && phase > ccr[0].tccr ? 2 * ccr[0].tccr - phase : phase;
  }

  /** Ticks from phase 'from' until the count is at phase 'to' again: 1 to period. */
  private static long ticksBetween(int from, int to, int period) {
    int ticks = Math.floorMod(to - from, period);
    return ticks == 0 ? period : ticks;
  }

  /** Ticks from phase 'from' until TR counts to 'value', or -1 if it never does. */
  private long ticksUntilCounter(int from, int value) {
    int period = period();
    if (period == 0 || (mode != CONTIN && value > ccr[0].tccr)) {
      return -1;
    }
    long ticks = ticksBetween(from, value, period);
    if (mode == UPDWN) {
      // TR also counts to the value on the way down.
      ticks = Math.min(ticks, ticksBetween(from, period - value, period));
    }
    return ticks;
  }

  /** The cycle on which the timer clock tick (since counterStart) happens. */
  private long cycleOfTick(long tick) {
    return counterStart + (long) Math.ceil(tick * divider);
  }

  /** The ACLK half period after cycles on which a capture in capMode happens. */
  private long nextAclkEdge(long cycles, int capMode) {
    long edge = (long) Math.floor((cycles - aclkStart) / (aclkPeriod / 2) + TICK_EPSILON) + 1;
    if (capMode == CM_RISING && (edge & 1) != 0 || capMode == CM_FALLING && (edge & 1) == 0) {
      edge++;
    }
    return edge;
  }

  private long cycleOfAclkEdge(long edge) {
    return aclkStart + (long) Math.ceil(edge * aclkPeriod / 2);
  }

  private boolean aclkLevel(long cycles) {
    double periods = (cycles - aclkStart) / aclkPeriod;
    return periods - Math.floor(periods) < 0.5;
  }

  private int updateCounter(long cycles) {
    int period = period();
    if (period == 0) {
      tickFraction = 0;
      return counter;
    }
    double ticks = Math.max(0, (cycles - counterStart) / divider);
    tickIndex = (long) (ticks + TICK_EPSILON);
    tickFraction = Math.max(0, ticks - tickIndex);
    phase = (int) ((tickIndex + counterAcc) % period);
    counter = counterAt(phase);
    if (DEBUG) {
      log("Updating counter: ticks " + ticks + " mode " + modeNames[mode] + " => " + counter);
    }
    return counter;
  }

  /**
   * Restarts the count at a phase of the period, with a fraction of the
   * current tick passed, and schedules the compares and the overflow.
   */
  private void restart(long cycles, int startPhase, double fraction) {
    divider = clockDivider();
    clockSpeed = (int) (cpu.dcoFrq / divider);
    int period = period();
    if (period > 0 && startPhase >= period) {
      startPhase = 0;
    }
    counterStart = cycles - (long) (fraction * divider);
    counterAcc = startPhase;
    tickIndex = 0;
    tickFraction = fraction;
    phase = startPhase;
    if (period > 0) {
      counter = counterAt(phase);
      overflowTick = ticksBetween(phase, 0, period);
      cpu.scheduleCycleEvent(counterTrigger, cycleOfTick(overflowTick));
    } else {
      counterTrigger.remove();
    }
    for (CCR reg : ccr) {
      reg.schedule(cycles);
    }
  }

  /**
   * Called by the clock system when a clock frequency has changed: continues
   * the count with the new timer clock speed.
   */
  void resetCounter(long cycles) {
    // The count so far is at the old speed.
    updateCounter(cycles);
    boolean running = period() > 0;

    double aclkPeriods = (cycles - aclkStart) / aclkPeriod;
    aclkPeriod = aclkCycles();
    aclkStart = cycles - (long) ((aclkPeriods - Math.floor(aclkPeriods)) * aclkPeriod);

    restart(cycles, running ? phase : counter, tickFraction);
    if (DEBUG) {
      log("Counter reset at " + cycles + " divider: " + divider);
    }
  }

  private void triggerOverflowInterrupt() {
    if (lastTIV == 0 && interruptEnable && interruptPending) {
      lastTIV = memory[tiv] = timerOverflow;
      cpu.flagInterrupt(ccr1Vector, this, true);
    }
  }

  // Should handle read of byte also (currently ignores that...)
  @Override
  public int read(int address, boolean word, long cycles) {
    if (address == tiv) {
      // should clear registers for cause of interrupt (highest value)?
      // but what if a higher value have been triggered since this was
      // triggered??? -> does that matter???
      // But this mess the TIV up too early......
      // Must DELAY the reset of interrupt flags until next read...?
      int val = lastTIV;
      resetTIV(cycles);
      return val;
    }
    int val = 0;
    int index = address - offset;
    switch(index) {
    case TR:
      val = updateCounter(cycles);
      break;
    case TCTL:
      val = tctl;
      if (interruptPending) {
        val |= 1;
      } else {
        val &= 0xfffe;
      }
      if (DEBUG) {
        log("Read: " +
            " CTL: inDiv:" + inputDivider +
            " src: " + getSourceName(clockSource) +
            " IEn:" + interruptEnable + " IFG: " +
            interruptPending + " mode: " + mode);
      }
      break;
    case TCCTL0:
    case TCCTL1:
    case TCCTL2:
    case TCCTL3:
    case TCCTL4:
    case TCCTL5:
    case TCCTL6:
      int i = (index - TCCTL0) / 2;
      updateTCCTL(i, cycles);
      val = ccr[i].tcctl;
      break;
    case TCCR0:
    case TCCR1:
    case TCCR2:
    case TCCR3:
    case TCCR4:
    case TCCR5:
    case TCCR6:
      i = (index - TCCR0) / 2;
      if (i >= noCompare) {
          throw new EmulationException(getName() + " Reading from CCR register that is not available " + i);
      }
      val = ccr[i].tccr;
      break;
    default:
      logw(WarningType.VOID_IO_READ, "Not supported read, returning zero!!! addr: " + index + " addr: $" + Utils.hex(address, 4));
    }

    if (DEBUG) {
      log("Read " + getName(address) + "($" + Utils.hex(address, 4) + ") => $" +
          Utils.hex16(val) + " (" + val + ")");
    }

    // It reads the interrupt flag for capture...
    return val & 0xffff;
  }

  /* here we need to update things such as CCI / Capture/Compare Input value
   * and other dynamic values
   */
  private void updateTCCTL(int cctl, long cycles) {
      if (cctl >= noCompare) {
          throw new EmulationException(getName() + " Trying to write to non-existent CCTL register: " + cctl);
      }
    CCR reg = ccr[cctl];
    boolean input = switch (reg.inputSrc) {
      case SRC_ACLK -> aclkLevel(cycles);
      case SRC_VCC -> true;
      // Port inputs are not read back yet.
      default -> false;
    };
    reg.tcctl = (reg.tcctl & ~CC_I) | (input ? CC_I : 0);
  }

  private void resetTIV(long cycles) {
    if (lastTIV == timerOverflow) {
      interruptPending = false;
      if (DEBUG) {
        log("Clearing TIV - overflow ");
      }
    } else if (lastTIV / 2 < noCompare) {
      if (DEBUG) {
        log(cpu.cycles + ": Clearing IFG for CCR" + (lastTIV/2));
      }
      // Clear interrupt flags!
      ccr[lastTIV / 2].tcctl &= ~CC_IFG;
    }

    /* flag this interrupt off */
    cpu.flagInterrupt(ccr1Vector, this, false);
    lastTIV = 0;

    /* reevaluate interrupts for the ccr1 vector - possibly flag on again... */
    for (int i = 1; i < noCompare; i++) {
        ccr[i].triggerInterrupt(cycles);
    }
    /* if the timer overflow interrupt is triggering - lowest priority => signal! */
    triggerOverflowInterrupt();
  }

  @Override
  public void write(int address, int data, boolean word, long cycles) {
    // This does not handle word/byte difference yet... assumes it gets
    // all 16 bits when called!!!

    if (address == tiv) {
      // should clear registers for cause of interrupt (highest value)?
      // but what if a higher value have been triggered since this was
      // triggered??? -> does that matter???
      // But this mess the TIV up too early......
      // Must DELAY the reset of interrupt flags until next read...?
      resetTIV(cycles);
    }

    int iAddress = address - offset;

    if (DEBUG) log("write to: $" + Utils.hex(address, 4) +
            " => " + iAddress + " = " + data);

    switch (iAddress) {
    case TR: {
      updateCounter(cycles);
      double fraction = tickFraction;
      counter = data & 0xffff;
      restart(cycles, counter, fraction);
      break;
    }
    case TCTL: {
      // Continue from the current count with the new settings.
      updateCounter(cycles);
      boolean running = period() > 0;
      int startPhase = running ? phase : counter;
      double fraction = tickFraction;
      int newMode = (data >> 4) & 3;

      inputDivider = 1 << ((data >> 6) & 3);
      clockSource = srcMap[(data >> 8) & 3];
      if ((data & TCLR) != 0) {
        // Clears TR, the input divider and the count direction.
        counter = 0;
        startPhase = 0;
        fraction = 0;
      } else if (newMode != mode) {
        // A new mode counts up from TR.
        startPhase = counter;
      }
      if (!running) {
        fraction = 0;
      }
      if (DEBUG) {
        log("Write:  CTL: inDiv:" + inputDivider +
                " src: " + getSourceName(clockSource) +
                " IEn:" + ((data & 0x02) != 0) + " mode: " + modeNames[newMode] +
                ((data & TCLR) != 0 ? " CLR" : ""));
      }
      mode = newMode;
      interruptEnable = (data & 0x02) != 0;
      // TCLR always reads as 0.
      tctl = data & ~TCLR;
      // Clear interrupt pending if so requested...
      if ((data & 0x01) == 0) {
        interruptPending = false;
      }
      restart(cycles, startPhase, fraction);
      triggerOverflowInterrupt();
      break;
    }
    case TCCTL0:
    case TCCTL1:
    case TCCTL2:
    case TCCTL3:
    case TCCTL4:
    case TCCTL5:
    case TCCTL6: {
      int index = (iAddress - TCCTL0) / 2;
      if (index >= noCompare) {
        logw(WarningType.VOID_IO_WRITE, getName() + " write to non-existent CCTL" + index);
        break;
      }
      CCR reg = ccr[index];
      int oldSrc = reg.inputSrc;
      reg.tcctl = data;
      reg.outMode = (data >> 5) & 7;
      if (reg.outMode == 0) {
        // Output mode 0: OUTx follows the OUT bit.
        reg.setOut((data & 0x04) != 0);
      }
      reg.captureOn = (data & 0x100) != 0;
      reg.sync = (data & 0x800) != 0;
      reg.inputSel = (data >> 12) & 3;
      int src = srcMap[4 + index * 4 + reg.inputSel];
      reg.inputSrc = src;
      reg.capMode = (data >> 14) & 3;

      /* capture a port state? */
      if (reg.captureOn && (src & SRC_PORT) != 0) {
        int port = (src & 0xff) >> 4;
        int pin = src & 0x0f;
        IOPort ioPort = cpu.getIOUnit(IOPort.class, "P" + port);
        if (DEBUG) log("Assigning Port: " + port + " pin: " + pin +
            " for capture");
        ioPort.setTimerCapture(this, pin, index, reg.inputSel);
      }

      if (DEBUG) {
        log(getName() + "Write: CCTL" + index + ": => " + Utils.hex16(data) +
                " CM: " + capNames[reg.capMode] +
                " CCIS:" + reg.inputSel + " name: " +
                getSourceName(reg.inputSrc) +
                " Capture: " + reg.captureOn +
                " IE: " + ((data & CC_IE) != 0));
      }

      updateCounter(cycles);
      // Software capture: switching the input between GND and VCC is an edge.
      if (reg.captureOn && src != oldSrc && (src == SRC_GND || src == SRC_VCC)
          && (oldSrc == SRC_GND || oldSrc == SRC_VCC)
          && (reg.capMode & (src == SRC_VCC ? CM_RISING : CM_FALLING)) != 0) {
        reg.captureNow(cycles);
      }
      reg.schedule(cycles);
      break;
    }
      // Write to compare register!
    case TCCR0:
    case TCCR1:
    case TCCR2:
    case TCCR3:
    case TCCR4:
    case TCCR5:
    case TCCR6: {
      int index = (iAddress - TCCR0) / 2;
      if (index >= noCompare) {
        logw(WarningType.VOID_IO_WRITE, "Timer write to " + Utils.hex16(address));
        break;
      }
      updateCounter(cycles);
      if (DEBUG) {
        log("Write: Setting compare " + index + " to " +
                Utils.hex16(data) + " TR: " + Utils.hex16(counter));
      }
      if (index == 0 && (mode == UP || mode == UPDWN)) {
        // A new period: continue from the current count.
        boolean running = period() > 0;
        boolean countingDown = running && mode == UPDWN && phase > ccr[0].tccr;
        double fraction = tickFraction;
        int startPhase;
        if (counter > data) {
          // Up mode rolls to zero; up/down mode counts down from the new period.
          startPhase = mode == UP ? 0 : data;
        } else {
          startPhase = countingDown ? 2 * data - counter : counter;
        }
        ccr[0].tccr = data;
        if (data == 0) {
          // The timer halts.
          counter = 0;
        }
        restart(cycles, startPhase, fraction);
      } else {
        ccr[index].tccr = data;
        ccr[index].schedule(cycles);
      }
      break;
    }
    default:
      break;
    }
  }

  private static String getSourceName(int source) {
    switch (source) {
    case SRC_ACLK:
      return "ACLK";
    case SRC_VCC:
      return "VCC";
    case SRC_GND:
      return "GND";
    case SRC_SMCLK:
      return "SMCLK";
    default:
      if ((source & SRC_PORT) == SRC_PORT) {
        return "Port " + ((source & 0xf0) >> 4) + "." +
          (source & 0xf);
      }
    }
    return "";
  }

  /**
   * capture - perform a capture if the timer CCRx is configured for captures
   * Note: capture may only be called when value has changed
   * @param ccrIndex - the capture register
   * @param source - the capture source (0/1)
   */
  public void capture(int ccrIndex, int source, IOPort.PinState value) {
      if (ccrIndex >= noCompare) {
          return;
      }
      CCR reg = ccr[ccrIndex];
      if (reg.captureOn && reg.inputSel == source) {
          boolean rise = (reg.capMode & CM_RISING) != 0;
          boolean fall = (reg.capMode & CM_FALLING) != 0;
          if ((value == IOPort.PinState.HI && rise) ||
                  (value == IOPort.PinState.LOW && fall)) {
              reg.captureNow(cpu.cycles);
          }
    }
  }

  // The interrupt has been serviced...
  // Some flags should be cleared (the highest priority flags)?
  @Override
  public void interruptServiced(int vector) {
    if (vector == ccr0Vector) {
      // Reset the interrupt trigger in "core".
      cpu.flagInterrupt(ccr0Vector, this, false);
      // Remove the flag also - but only for the dedicated vector (CCR0)
      ccr[0].tcctl &= ~CC_IFG;
    }
    if (MSP430Core.debugInterrupts) {
      System.out.println(getName() + " >>>> interrupt Serviced " + lastTIV +
          " at cycles: " + cpu.cycles);
    }
  }

  private String getName(int address) {
    int reg = address - offset;
    if (reg == 0) return "TCTL";
    if (reg < 0x10) return "TCTL" + (reg - 2) / 2;
    if (reg == 0x10) return "TR";
    if (reg < 0x20) return "TCCR" + (reg - 0x12) / 2;
    return " UNDEF(" + Utils.hex(address, 4) + ")";
  }

  @Override
  public String info() {
      StringBuilder sb = new StringBuilder();
      sb.append("  Source: ").append(getSourceName(clockSource)).append("  Speed: ").append(clockSpeed)
        .append(" Hz  inDiv: ").append(inputDivider).append("  Cycles/tick: ").append(divider).append('\n')
        .append("  Mode: ").append(modeNames[mode]).append("  IEn: ").append(interruptEnable)
        .append("  IFG: ").append(interruptPending).append("  TR: ").append(updateCounter(cpu.cycles)).append('\n');
      for (CCR reg : ccr) {
          sb.append("  ").append(reg.info()).append('\n');
      }
      return sb.toString();
  }
}
