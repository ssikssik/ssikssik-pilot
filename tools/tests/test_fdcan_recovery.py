"""Run H7 interrupt acknowledgements and reset policy against mock registers."""
import os
from pathlib import Path
import shlex
import subprocess

import pytest

BOARD = Path(__file__).resolve().parents[2] / "panda/board"


@pytest.mark.parametrize("jungle", [False, True])
def test_fdcan_recovery(tmp_path, jungle):
  driver = (BOARD / "drivers/fdcan.h").read_text()
  uart = (BOARD / "drivers/uart.h").read_text()
  formatting = uart[uart.index("void print(const char"):uart.index("#if defined(ENABLE_SPI)", uart.index("void puth2("))]
  chip = (BOARD / "stm32h7/inc/stm32h725xx.h").read_text()
  constants = "\n".join(line for line in chip.splitlines() if line.startswith(
    ("#define FDCAN_IR_", "#define FDCAN_PSR_", "#define FDCAN_ECR_", "#define FDCAN_TXFQS_")))
  recovery = driver[driver.index("#define CAN_CORE_RESET_INTERVAL_US"):driver.index("void process_can(")]
  # Stop at the FIFO operations. IR on the mock contains the mask written by the handler.
  tx = driver[driver.index("void process_can("):driver.index("    if ((FDCANx->TXFQS & FDCAN_TXFQS_TFQF)")]
  rx = driver[driver.index("void can_rx("):driver.index("  while((FDCANx->RXF0S")]
  source = tmp_path / "fdcan.c"
  source.write_text(constants + r"""
#include <stdbool.h>
#include <stdint.h>
#include <assert.h>
#include <string.h>
#include "health.h"
typedef struct { volatile uint32_t IR, PSR, ECR, TXFQS, TXBRP; } FDCAN_GlobalTypeDef;
#define CANPACKET_DATA_SIZE_MAX 64
#include "drivers/fdcan_declarations.h"
enum { FDCAN1_IT0_IRQn, FDCAN1_IT1_IRQn, FDCAN2_IT0_IRQn, FDCAN2_IT1_IRQn, FDCAN3_IT0_IRQn, FDCAN3_IT1_IRQn };
struct { uint32_t call_rate; } interrupts[6];
can_health_t can_health[3];
FDCAN_GlobalTypeDef regs[3];
canfd_fifo ram[3][47];
#define FDCAN_START_ADDRESS ((uintptr_t)ram)
#define FDCAN_OFFSET sizeof(ram[0])
#define FDCAN_RX_FIFO_0_EL_CNT 46U
#define FDCAN_RX_FIFO_0_EL_SIZE sizeof(canfd_fifo)
#define FDCAN_TX_FIFO_EL_CNT 1U
#define CANIF_FROM_CAN_NUM(n) (&regs[n])
#define BUS_NUM_FROM_CAN_NUM(n) (n)
#define UNUSED(x) ((void)(x))
#define MIN(a,b) ((a)<(b)?(a):(b))
enum { SAFETY_SILENT, SAFETY_NOOUTPUT, SAFETY_ELM327, ACTIVE };
int current_safety_mode = ACTIVE;
bool controls_allowed = true;
unsigned now = 200000U, resets, lines, locked;
#define ENTER_CRITICAL() (++locked)
#define EXIT_CRITICAL() (--locked)
unsigned microsecond_timer_get(void) { return now; }
unsigned get_ts_elapsed(unsigned a, unsigned b) { return a-b; }
void llcan_clear_send(FDCAN_GlobalTypeDef *can) { (void)can; resets++; }
char reports[12][65];
unsigned pos;
void putch(char c) {
  assert(!locked && lines < 12 && pos < 64);
  reports[lines][pos++] = c;
  if (c == '\n') { ++lines; pos = 0; }
}
""" + formatting + recovery + tx + " (void)bus_number; EXIT_CRITICAL(); }}\n" + rx + r"""
  (void)bus_number;
}
int main(void) {
  const unsigned flags[] = {FDCAN_IR_RF0N,FDCAN_IR_PED,FDCAN_IR_PEA,FDCAN_IR_EP,FDCAN_IR_BO,FDCAN_IR_RF0L,FDCAN_IR_TFE};
  for (unsigned i=0; i<128; i++) {
    unsigned pending = FDCAN_IR_TC;
    for (unsigned j=0; j<7; j++) if (i & (1U<<j)) pending |= flags[j];
    regs[0].IR = pending;
    process_can(0);
    assert((pending & ~regs[0].IR) == (pending & ~FDCAN_IR_TFE));
    regs[0].IR = pending;
    can_rx(0);
    assert(regs[0].IR == (pending & ~(FDCAN_IR_TC | FDCAN_IR_TFE)));
  }
  regs[0].IR = FDCAN_IR_TFE | FDCAN_IR_BO; // New events after the RX snapshot
  regs[0].PSR = CAN_ACK_ERROR;
  regs[0].ECR = 127;
  update_can_health_pkt(0, FDCAN_IR_PEA);
  assert(!resets && regs[0].IR == (FDCAN_IR_TFE | FDCAN_IR_BO));
  regs[0].ECR = 128;
  regs[0].TXBRP = 1;
  ram[0][46].header[0] = 0x345U << 18;
  update_can_health_pkt(0, 0);
  assert(!resets);
#ifndef PANDA_JUNGLE
  for (current_safety_mode=SAFETY_SILENT; current_safety_mode<=SAFETY_NOOUTPUT; current_safety_mode++) {
    update_can_health_pkt(0, FDCAN_IR_BO);
    update_can_health_pkt(0, FDCAN_IR_PEA);
    assert(!resets);
  }
  current_safety_mode = ACTIVE;
#endif
  update_can_health_pkt(0, FDCAN_IR_PEA);
  assert(resets==1 && can_health[0].total_tx_lost_cnt==1 && !lines);
#ifndef PANDA_JUNGLE
  assert(fdcan_resets[0].id==0x345 && fdcan_resets[0].tec==128 && !fdcan_resets[0].bus_off_irq);
#endif
  now += 100000;
  update_can_health_pkt(0, FDCAN_IR_BO);
  assert(resets==1);
  now++;
  regs[0].PSR = CAN_ACK_ERROR << FDCAN_PSR_DLEC_Pos;
  ram[0][46].header[0] = (1U<<30) | 0x1234567U;
  update_can_health_pkt(0, FDCAN_IR_PED);
  regs[1].TXFQS = 1;
  update_can_health_pkt(1, FDCAN_IR_BO | FDCAN_IR_RF0L);
  assert(resets==3 && can_health[1].total_tx_lost_cnt==0 && can_health[1].total_rx_lost_cnt==1);
#ifndef PANDA_JUNGLE
  assert(fdcan_resets[0].id==0x1234567 && fdcan_resets[0].count==2 && fdcan_resets[0].dlec==3);
  assert(fdcan_resets[1].id==0xffffffffU && fdcan_resets[1].bus_off_irq);
  fdcan_log_resets();
  assert(!lines);
  now = 1000000;
  fdcan_log_resets();
  assert(lines==2);
  assert(!strcmp(reports[0], "fdcan 00 ACK n=00000002 id=01234567 tec=80 lec=00 dlec=03 h001\r\n"));
  assert(!strcmp(reports[1], "fdcan 01 BO n=00000001 id=ffffffff tec=00 lec=00 dlec=00\r\n"));
  controls_allowed = false;
  regs[0].TXBRP = 0;
  update_can_health_pkt(0, FDCAN_IR_PED);
  assert(fdcan_resets[0].id==0xffffffffU && resets==4);
  now += 199999;
  update_can_health_pkt(0, FDCAN_IR_PED);
  assert(resets==4);
  now++;
  update_can_health_pkt(0, FDCAN_IR_PED);
  assert(resets==5);
  fdcan_log_resets();
  assert(lines==2);
  now = 2000000;
  fdcan_log_resets();
  assert(lines==3 && !fdcan_resets[0].pending);
  can_clear_send(&regs[1], 1);
  assert(resets==6 && !fdcan_resets[1].pending);
  controls_allowed = true;
  // The reset counter includes manual clears, but their cause is not an IRQ.
  now += 100001;
  update_can_health_pkt(1, FDCAN_IR_BO);
  assert(fdcan_resets[1].count==3 && !fdcan_resets[1].history);
  // Six preceding causes fit in a single unchanged report interval.
  regs[2].PSR = CAN_ACK_ERROR;
  regs[2].ECR = 128;
  for (unsigned i=0; i<8; i++) {
    now += 100001;
    update_can_health_pkt(2, (i % 2) ? FDCAN_IR_PEA : FDCAN_IR_BO);
  }
  assert(fdcan_resets[2].count==8 && fdcan_resets[2].history==0x666 && lines==3);
  now = 3000000;
  fdcan_log_resets();
  assert(lines==5 && strlen(reports[4])==64);
  assert(!strcmp(reports[4], "fdcan 02 ACK n=00000008 id=ffffffff tec=80 lec=03 dlec=00 h666\r\n"));
  // No history may bridge a reset counter rollover.
  can_health[2].can_core_reset_cnt = UINT32_MAX;
  now += 100001;
  update_can_health_pkt(2, FDCAN_IR_BO);
  assert(!fdcan_resets[2].count && !fdcan_resets[2].history);
  now += 100001;
  update_can_health_pkt(2, FDCAN_IR_PEA);
  assert(fdcan_resets[2].count==1 && !fdcan_resets[2].history);
#endif
}
""")
  exe = tmp_path / "fdcan"
  flags = ["-DPANDA_JUNGLE"] if jungle else []
  subprocess.run([*shlex.split(os.getenv("CC", "cc")), "-std=c11", "-Werror", "-I", BOARD, *flags, source, "-o", exe], check=True)
  subprocess.run([exe], check=True, cwd=tmp_path)


def test_llfdcan_fine_init_polling(tmp_path):
  llfdcan = (BOARD / "stm32h7/llfdcan.h").read_text()
  chip = (BOARD / "stm32h7/inc/stm32h725xx.h").read_text()
  constants = "\n".join(line for line in chip.splitlines() if line.startswith(
    ("#define FDCAN_CCCR_CSR", "#define FDCAN_CCCR_CSA", "#define FDCAN_CCCR_INIT")))
  funcs = llfdcan[llfdcan.index("static bool fdcan_request_init("):llfdcan.index("bool llcan_set_speed(")]
  assert "delay(10000)" not in funcs
  source = tmp_path / "llfdcan_poll.c"
  source.write_text(constants + r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#define CAN_INIT_TIMEOUT_MS 500U
typedef struct { volatile uint32_t CCCR; } FDCAN_GlobalTypeDef;
unsigned delay_calls, delay_cycles, settle_after, stuck_mask, target_set, target_clear;
FDCAN_GlobalTypeDef can;
void delay(uint32_t a) {
  delay_calls++;
  delay_cycles += a;
  if (stuck_mask != 0U) {
    can.CCCR |= stuck_mask;
  } else if (delay_calls >= settle_after) {
    can.CCCR = (can.CCCR & ~target_clear) | target_set;
  }
}
""" + funcs + r"""
int main(void) {
  // Verify fine polling step & unchanged total timeout budget when stuck in sleep.
  can.CCCR = FDCAN_CCCR_CSA;
  delay_calls = delay_cycles = target_set = target_clear = 0U;
  stuck_mask = FDCAN_CCCR_CSA;
  assert(!fdcan_request_init(&can));
  assert(delay_calls == 50000U);
  assert(delay_cycles == 500U * 10000U);

  // Verify settling after 1 poll in request_init exits in 100 cycles (not 10000).
  can.CCCR = FDCAN_CCCR_CSA;
  delay_calls = delay_cycles = target_set = 0U;
  stuck_mask = 0U;
  settle_after = 1U;
  target_clear = FDCAN_CCCR_CSA;
  assert(fdcan_request_init(&can));
  assert(delay_calls == 1U && delay_cycles == 100U);
  assert((can.CCCR & FDCAN_CCCR_INIT) != 0U);

  // Verify exit_init clears INIT cleanly when hardware responds immediately.
  can.CCCR = FDCAN_CCCR_INIT;
  delay_calls = delay_cycles = 0U;
  assert(fdcan_exit_init(&can));
  assert(delay_calls == 0U && (can.CCCR & FDCAN_CCCR_INIT) == 0U);
  return 0;
}
""")
  exe = tmp_path / "llfdcan_poll"
  subprocess.run([*shlex.split(os.getenv("CC", "cc")), "-std=c11", "-Werror", source, "-o", exe], check=True)
  subprocess.run([exe], check=True, cwd=tmp_path, timeout=5)
