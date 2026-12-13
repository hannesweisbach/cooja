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

package se.sics.mspsim.platform.sky;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import org.junit.jupiter.api.Test;
import se.sics.mspsim.chip.M25P80;
import se.sics.mspsim.core.MSP430;
import se.sics.mspsim.core.USART;

/**
 * Runs the self-checking test firmware in firmware/sky (built from the
 * sources in tests/) and checks the serial output.
 */
class SkyFirmwareTest {
  private static final double TIMEOUT_MILLIS = 10_000;

  private static String run(String firmware) throws IOException {
    MSP430 cpu = SkyNode.makeCPU(SkyNode.makeChipConfig(), firmware);
    new SkyNode(cpu, new M25P80(cpu));
    var output = new StringBuilder();
    cpu.getIOUnit(USART.class, "USART1").addUSARTListener((source, data) -> output.append((char) data));
    cpu.reset();
    while (output.indexOf("EXIT") < 0 && cpu.getTimeMillis() < TIMEOUT_MILLIS) {
      cpu.emulateOP(-1);
    }
    return output.toString();
  }

  private static void assertPasses(String firmware) throws IOException {
    String output = run(firmware);
    assertTrue(output.contains("EXIT"), "no EXIT in output:\n" + output);
    assertTrue(output.contains("OK:"), "no OK in output:\n" + output);
    assertFalse(output.contains("FAIL"), output);
  }

  @Test
  void cpuTest() throws IOException {
    assertPasses("firmware/sky/cputest.sky");
  }

  @Test
  void timerTest() throws IOException {
    assertPasses("firmware/sky/timertest.sky");
  }
}
