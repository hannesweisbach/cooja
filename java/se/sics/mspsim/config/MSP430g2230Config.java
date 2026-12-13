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

package se.sics.mspsim.config;

import java.util.ArrayList;
import se.sics.mspsim.core.BasicClockModulePlus;
import se.sics.mspsim.core.ClockSystem;
import se.sics.mspsim.core.IOPort;
import se.sics.mspsim.core.IOUnit;
import se.sics.mspsim.core.MSP430Config;
import se.sics.mspsim.core.MSP430Core;
import se.sics.mspsim.core.Timer;

/**
 * MSP430G2230: 8-pin MSP430 with 2 KB flash, 128 B RAM, Basic Clock Module+
 * without LFXT1 pins, Timer_A2, WDT+, ADC10 and USI (MSP430G22x0 datasheet,
 * SLAS753E).
 *
 * <p>Only P1.2, P1.5, P1.6 and P1.7 are bonded out; P1.0, P1.1, P1.3, P1.4,
 * P2.6 and P2.7 exist but have no pins. ADC10 and USI are not emulated yet.
 * The vectors below 0xFFE0 are unused, so the device is configured with 16
 * vectors, as in TI's msp430g2230.h.
 */
public class MSP430g2230Config extends MSP430Config {

    private static final String[] portConfig = {
        "P1=0,IN 20,OUT 21,DIR 22,IFG 23,IES 24,IE 25,SEL 26,REN 27",
        "P2=0,IN 28,OUT 29,DIR 2A,IFG 2B,IES 2C,IE 2D,SEL 2E,REN 2F"
    };

    /*
     * Timer_A2 signal connections (SLAS753E, table 12). TACLK/INCLK and CCI0A
     * are connected to P1.0 and P1.1, which are not bonded out.
     */
    private static final int[] TIMER_A2_G2230 = {
        Timer.SRC_PORT + 0x10, Timer.SRC_ACLK, Timer.SRC_SMCLK, Timer.SRC_PORT + 0x10, // Timer
        Timer.SRC_PORT + 0x11, Timer.SRC_ACLK, Timer.SRC_GND, Timer.SRC_VCC,           // CCR0
        Timer.SRC_PORT + 0x12, Timer.SRC_PORT + 0x16, Timer.SRC_GND, Timer.SRC_VCC     // CCR1
    };

    /* Vector numbers: vector v is fetched from 0xFFFE - (15 - v) * 2. */
    private static final int PORT1_VECTOR = 2;  // 0xFFE4
    private static final int PORT2_VECTOR = 3;  // 0xFFE6
    private static final int TIMERA1_VECTOR = 8;  // 0xFFF0
    private static final int TIMERA0_VECTOR = 9;  // 0xFFF2

    public MSP430g2230Config() {
        maxInterruptVector = 15;
        MSP430XArch = false;
        // WDT+ at 0x120 with the default vector 10 (0xFFF4).

        TimerConfig timerA = new TimerConfig(TIMERA0_VECTOR, TIMERA1_VECTOR, 2, 0x160,
                TIMER_A2_G2230, "TimerA", Timer.TAIV, 0x0a);
        timerConfig = new TimerConfig[] { timerA };
        uartConfig = new UARTConfig[0];

        infoMemConfig(0x1000, 256);
        mainFlashConfig(0xf800, 2 * 1024);
        ramConfig(0x200, 128);
    }

    @Override
    public int setup(MSP430Core cpu, ArrayList<IOUnit> ioUnits) {
        IOPort port1 = IOPort.parseIOPort(cpu, PORT1_VECTOR, portConfig[0], null);
        ioUnits.add(port1);
        ioUnits.add(IOPort.parseIOPort(cpu, PORT2_VECTOR, portConfig[1], port1));
        return 2;
    }

    @Override
    public ClockSystem createClockSystem(MSP430Core cpu, int[] memory, Timer[] timers) {
        return new BasicClockModulePlus(cpu, memory, timers, BasicClockModulePlus.G2XX_DCO_FREQUENCIES,
                false, false);
    }
}
