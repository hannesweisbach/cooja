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
 * IOPort
 *
 * Author  : Joakim Eriksson
 * Created : Sun Oct 21 22:00:00 2007
 */

package  se.sics.mspsim.core;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import se.sics.mspsim.core.EmulationLogger.WarningType;
import se.sics.mspsim.util.Utils;

public class IOPort extends IOUnit {

    public enum PinState { LOW, HI }

    public enum PortReg {IN, OUT, DIR, SEL, SEL0, SEL1, SEL2, SELC, IFG, IES, IE, REN, DS, IV_L, IV_H}

    /* portmaps for 1611 */
    private static final PortReg[] PORTMAP_INTERRUPT =
        {PortReg.IN, PortReg.OUT, PortReg.DIR, PortReg.IFG, PortReg.IES, PortReg.IE, PortReg.SEL};
    private static final PortReg[] PORTMAP_NO_INTERRUPT =
        {PortReg.IN, PortReg.OUT, PortReg.DIR, PortReg.SEL};

    private final int port;
    private final int interrupt;

    // External pin state!
    private final PinState[] pinState = new PinState[8];

    private final PortReg[] portMap;

    private PortListener portListener;

    /* Registers for Digital I/O */

    private int in;
    private int out;
    private int dir;
    private int sel;
    private int sel2;
    private int ie;
    private int ifg;
    private int ies; /* edge select */
    private int ren;
    private int ds;

    private int iv; /* low / high */

    /* A timer capture/compare input that is fed by one of this port's pins. */
    private record CaptureInput(Timer timer, int ccrIndex, int input) {}

    @SuppressWarnings("unchecked")
    private final List<CaptureInput>[] timerCapture = new List[8];

    /**
     * A module function of a pin, such as a timer output or a USI signal.
     * The first function of a pin, in the order they were added, that is
     * selected owns the pin.
     */
    public interface PinFunction {
        /** True if the function owns the pin, given the pin's PxSEL and PxDIR bits. */
        boolean isSelected(boolean sel, boolean dir);

        /** The level that the module drives on the pin, or null if the pin is an input of the module. */
        PinState output();
    }

    /** Is told about each change of the external level of a pin. */
    public interface PinInputListener {
        void pinChanged(IOPort port, int pin, PinState state);
    }

    @SuppressWarnings("unchecked")
    private final List<PinFunction>[] pinFunctions = new List[8];
    @SuppressWarnings("unchecked")
    private final List<PinInputListener>[] pinInputListeners = new List[8];
    private boolean hasPinFunctions;
    // The pin levels last reported to the port listener.
    private int reportedOutputs = -1;

    private IOPort ioPair;

    /**
     * Creates a new <code>IOPort</code> instance.
     *
     */
    public IOPort(MSP430Core cpu, int port, int interrupt, int[] memory, int offset) {
        this(cpu, port, interrupt, memory, offset,
                interrupt == 0 ? PORTMAP_NO_INTERRUPT : PORTMAP_INTERRUPT);
    }

    /* Create an IOPort with a special PortMap */
    public IOPort(MSP430Core cpu, int port,
            int interrupt, int[] memory, int offset, PortReg[] portMap) {
        super("P" + port, "Port " + port, cpu, memory, offset);
        this.port = port;
        this.interrupt = interrupt;
        this.ie = 0;
        this.ifg = 0;
        this.portMap = portMap;

//        System.out.println("Port " + port + " interrupt vector: " + interrupt);
        /* register all the registers from the port-map */
        for (int i = 0; i < portMap.length; i++) {
            if (portMap[i] != null) {
//                System.out.println("  P" + port + portMap[i] + " at " + Utils.hex16(offset + i));
                cpu.setIORange(offset + i, 1, this);
            }
        }
    }

    public static IOPort parseIOPort(MSP430Core cpu, int interrupt, String specification, IOPort last) {
        /* Specification = Px=Offset,REG Off, ... */
        String[] specs = specification.split(",");
        int port = specs[0].charAt(1) - '0';
        int offset = Integer.parseInt(specs[0].substring(3), 16);

        PortReg[] portMap = new PortReg[0x20]; /* Worst case port-map */
        int highest = -1;
        for (int i = 1; i < specs.length; i++) {
            String[] preg = specs[i].split(" ");
            PortReg pr = PortReg.valueOf(preg[0]);
            int offs = Integer.parseInt(preg[1], 16);
            if (offs >= portMap.length) {
                portMap = Arrays.copyOf(portMap, offs + 1);
            }
            portMap[offs] = pr;
            if (offs > highest) {
                highest = offs;
            }
        }
        if (highest + 1 < portMap.length) {
            portMap = Arrays.copyOf(portMap, highest + 1);
        }
        IOPort newPort = new IOPort(cpu, port, interrupt, cpu.memory, offset, portMap);
        if (last != null && offset == last.offset && offset > 0) {
            // This port is a pair with previous port to allow 16 bits writes
            last.ioPair = newPort;
        }
        return newPort;
    }

    public int getPort() {
        return port;
    }

    public int getIn() {
        return in;
    }

    public int getOut() {
        return out;
    }

    public int getDirection() {
        return dir;
    }

    public int getSelect() {
        return sel;
    }

    public synchronized void addPortListener(PortListener newListener) {
        portListener = PortListenerProxy.addPortListener(portListener, newListener);
    }

    public synchronized void removePortListener(PortListener oldListener) {
        portListener = PortListenerProxy.removePortListener(portListener, oldListener);
    }

    /**
     * Connects a pin of this port to a timer capture/compare input.
     *
     * @param timer    the timer
     * @param pin      the pin number (0-7)
     * @param ccrIndex the capture/compare register fed by the pin
     * @param input    the CCIS input selection (0 = CCIxA, 1 = CCIxB)
     */
    public void setTimerCapture(Timer timer, int pin, int ccrIndex, int input) {
        if (DEBUG) {
            log("Setting timer capture for pin: " + pin + " CCR" + ccrIndex + " input: " + input);
        }
        if (timerCapture[pin] == null) {
            timerCapture[pin] = new ArrayList<>();
        }
        var captureInput = new CaptureInput(timer, ccrIndex, input);
        if (!timerCapture[pin].contains(captureInput)) {
            timerCapture[pin].add(captureInput);
        }
    }

    /** Adds a module function to a pin. Functions added first take precedence. */
    public void addPinFunction(int pin, PinFunction function) {
        if (pinFunctions[pin] == null) {
            pinFunctions[pin] = new ArrayList<>();
        }
        pinFunctions[pin].add(function);
        hasPinFunctions = true;
        pinFunctionChanged();
    }

    /** Adds a listener for changes of the external level of a pin. */
    public void addPinInputListener(int pin, PinInputListener listener) {
        if (pinInputListeners[pin] == null) {
            pinInputListeners[pin] = new ArrayList<>();
        }
        pinInputListeners[pin].add(listener);
    }

    /** The external level of a pin, as set with {@link #setPinState}. */
    public PinState getPinState(int pin) {
        return pinState[pin] == null ? PinState.LOW : pinState[pin];
    }

    /**
     * The level that the MCU drives on a pin: the output of the pin's selected
     * module function, else PxOUT if the pin is an output. Null if the MCU
     * does not drive the pin.
     */
    public PinState getOutput(int pin) {
        int bit = 1 << pin;
        boolean dirBit = (dir & bit) != 0;
        if (pinFunctions[pin] != null) {
            boolean selBit = (sel & bit) != 0;
            for (PinFunction function : pinFunctions[pin]) {
                if (function.isSelected(selBit, dirBit)) {
                    return function.output();
                }
            }
        }
        if (dirBit) {
            return (out & bit) != 0 ? PinState.HI : PinState.LOW;
        }
        return null;
    }

    /** The value for port listeners: the driven level of each pin, 1 for a pin that the MCU does not drive. */
    private int outputs() {
        if (!hasPinFunctions) {
            return out | ~dir & 0xff;
        }
        int value = 0;
        for (int pin = 0; pin < 8; pin++) {
            if (getOutput(pin) != PinState.LOW) {
                value |= 1 << pin;
            }
        }
        return value;
    }

    /** Tells the port listener the pin levels; if always is false, only if they changed. */
    private void reportOutputs(boolean always) {
        int value = outputs();
        PortListener listener = portListener;
        if (listener != null && (always || value != reportedOutputs)) {
            listener.portWrite(this, value);
        }
        reportedOutputs = value;
    }

    /** Called by a module when the selection or the output of one of its pin functions changed. */
    public void pinFunctionChanged() {
        reportOutputs(false);
    }

    private void updateIV() {
        int bitval = 0x01;
        iv = 0;
        int ie_ifg = ifg & ie;
        for (int i = 0; i < 8; i++) {
            if ((bitval & ie_ifg) > 0) {
                iv = 2 + i * 2;
                break;
            }
            bitval = bitval << 1;
        }
        //System.out.println("*** Setting IV to: " + iv + " ifg: " + ifg);
        cpu.flagInterrupt(interrupt, this, (ifg & ie) > 0);
    }

    public int getRegister(PortReg register) {
        return switch (register) {
            case DIR -> dir;
            case IE -> ie;
            case IES -> ies;
            case IFG -> ifg;
            /*
             * PxIN reflects the level on the pad. A pin configured as an
             * output is driven by PxOUT, so those bits read back what was
             * written; input bits keep the externally driven level.
             */
            case IN -> (in & ~dir) | (out & dir);
            case IV_H -> (iv >> 8) & 0xff;
            case IV_L -> iv & 0xff;
            case OUT -> out;
            case REN -> ren;
            case DS -> ds;
            case SEL -> sel;
            case SEL0 -> sel;   // SEL0 maps to sel for FR5xxx
            case SEL1 -> sel2;  // SEL1 maps to sel2 for FR5xxx
            case SEL2 -> sel2;
            case SELC -> sel | sel2;  // SELC is complement register
        };
    }

    /* only byte access!!! */
    private int readPort(PortReg function, long cycles) {
        switch(function) {
        case OUT:
            return out;
        case IN:
            return (in & ~dir) | (out & dir);
        case DIR:
            return dir;
        case REN:
            return ren;
        case IFG:
            return ifg;
        case IE:
            return ie;
        case IES:
            return ies;
        case SEL:
            return sel;
        case SEL2:
            return sel2;
        case DS:
            return ds;
        case IV_L: {
            int v = iv & 0xff;
            // Clear highest interrupt
            if (iv != 0) {
                if (iv > 1 && iv < 17) {
                    ifg &= ~(1 << ((iv - 2) / 2));
                }
                updateIV();
            }
            return v;
        }
        case IV_H: {
            return iv >> 8;
        }
        }
        /* default is zero ??? */
        return 0;
    }

    private void writePort(PortReg function, int data, long cycles) {
        switch(function) {
        case OUT: {
            out = data;
            reportOutputs(true);
            break;
        }
        case IN:
            logw(WarningType.ILLEGAL_IO_WRITE, "WARNING: writing to read-only " + getID() + "IN");
            throw new EmulationException("Writing to read-only " + getID() + "IN");
            //          in = data;
        case DIR: {
            dir = data;
            reportOutputs(true);
            break;
        }
        case REN:
            ren = data;
            break;
        case IFG:
            if (DEBUG) {
                log("Setting IFlag: " + data);
            }
            ifg = data;
            updateIV();
            break;
        case IE:
            ie = data;
            if (DEBUG) {
                log("Setting IE: " + data);
            }
            cpu.flagInterrupt(interrupt, this, (ifg & ie) > 0);
            break;
        case IES:
            ies = data;
            break;
        case SEL:
            sel = data;
            reportOutputs(false);
            break;
        case SEL2:
            sel2 = data;
            break;
        case DS:
            ds = data;
            break;
        case IV_L:
            // IV can not be written but highest interrupt should be cleared
            // on access.
            if (iv != 0) {
                if (iv > 1 && iv < 17) {
                    ifg &= ~(1 << ((iv - 2) / 2));
                }
                updateIV();
            }
            break;
        case IV_H:
            // IV_H can not be written
            break;
        }
    }


    @Override
    public int read(int address, boolean word, long cycles) {
        PortReg reg = portMap[address - offset];
        /* only byte read allowed if not having an ioPair */
        if (word && reg == PortReg.IV_L) {
            /* Read hi first then low => update on low!!! */
            return (readPort(PortReg.IV_H, cycles) << 8) | readPort(reg, cycles);
        } else if (word && ioPair != null) {
            /* read same function from both */
            return readPort(reg, cycles) | (ioPair.readPort(reg, cycles) << 8);
        }
        /* NOTE: read of PIV might be wrong here - might be word access on IV? */
        return readPort(reg, cycles);
    }


    @Override
    public void write(int address, int data, boolean word, long cycles) {
        int iAddress = address - offset;
        PortReg fun = portMap[iAddress];
        if (DEBUG) {
            log("Writing to " + getID() + fun +
                    " ($" + Utils.hex(address, 2) +
                    ") => $" + Utils.hex(data, 2) + "=#" +
                    Utils.binary8(data) + (word ? " (word)" : ""));
        }

        /* only byte write - need to convert any word write here... */
        if (word && ioPair != null) {
            writePort(fun, data & 0xff, cycles);
            ioPair.writePort(fun, data >> 8, cycles);
        } else {
            writePort(fun, data, cycles);
        }
    }

    @Override
    public void interruptServiced(int vector) {
    }

    // for HW to set hi/low on the pins...
    public void setPinState(int pin, PinState state) {
        if (pinState[pin] != state) {
            pinState[pin] = state;
            int bit = 1 << pin;
            if (state == PinState.HI) {
                in |= bit;
            } else {
                in &= ~bit;
            }
            if (interrupt > 0) {
                if ((ies & bit) == 0) {
                    // LO/HI transition
                    if (state == PinState.HI) {
                        ifg |= bit;
                        if (DEBUG) {
                            log("Flagging interrupt (HI): " + bit);
                        }
                        updateIV();
                    }
                } else {
                    // HI/LO transition
                    if (state == PinState.LOW) {
                        ifg |= bit;
                        if (DEBUG) {
                            log("Flagging interrupt (LOW): " + bit);
                        }
                        updateIV();
                    }
                }
            }

            if (timerCapture[pin] != null) {
                for (var captureInput : timerCapture[pin]) {
                    captureInput.timer().capture(captureInput.ccrIndex(), captureInput.input(), state);
                }
            }
            if (pinInputListeners[pin] != null) {
                for (PinInputListener listener : pinInputListeners[pin]) {
                    listener.pinChanged(this, pin, state);
                }
            }

        }
    }

    @Override
    public void reset(int type) {
        int oldValue = outputs();

        // External pin levels (driven by chips such as Button) survive POR.
        // Initialise null entries to LOW on first reset; rebuild IN so it
        // matches the current pin levels rather than zeroing it out.
        in = 0;
        for (int i = 0; i < pinState.length; i++) {
            if (pinState[i] == null) {
                pinState[i] = PinState.LOW;
            }
            if (pinState[i] == PinState.HI) {
                in |= 1 << i;
            }
        }
        dir = 0;
        sel = 0;
        sel2 = 0;
        ren = 0;
        ifg = 0;
        ie = 0;
        iv = 0;
        cpu.flagInterrupt(interrupt, this, (ifg & ie) > 0);

        PortListener listener = portListener;
        int newValue = outputs();
        if (oldValue != newValue && listener != null) {
            listener.portWrite(this, newValue);
        }
        reportedOutputs = newValue;
    }

    @Override
    public String info() {
        StringBuilder sb = new StringBuilder();
        sb.append(" $").append(Utils.hex(offset, 2)).append(':');
        for (int i = 0, n = portMap.length; i < n; i++) {
            PortReg reg = portMap[i];
            if (reg != null) {
                sb.append(' ').append(reg).append("($").append(Utils.hex(i, 2)).append("):$")
                .append(Utils.hex(0, 2));
            }
        }
        return sb.toString();
    }

}
