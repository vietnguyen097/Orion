// Harness mô phỏng theo lô (giống template lab): lái đầu vào ngẫu nhiên bằng driver.cpp,
// ghi dạng sóng waveform.vcd, thoát mã 1 nếu assertion fail.
#include <cstdlib>
#include <cstdio>
#include <csignal>
#include <unistd.h>
#include "Vtop.h"
#include "verilated.h"
#include "verilated_vcd_c.h"
#include "driver.cpp"   // định nghĩa MAX_SIM và set_random()

static vluint64_t main_time = 0;
static VerilatedVcdC *g_tfp = nullptr;
// Verilator 4.x: assertion fail gọi $stop -> abort(). Bắt SIGABRT để vẫn ghi được VCD rồi thoát mã 1.
static void on_abort(int) { if (g_tfp) g_tfp->close(); fprintf(stderr, "Aborting...\n"); _exit(1); }
double sc_time_stamp() { return main_time; }

int main(int argc, char **argv) {
  Verilated::commandArgs(argc, argv);
  signal(SIGABRT, on_abort);
  Verilated::traceEverOn(true);
  Vtop *dut = new Vtop;
  VerilatedVcdC *tfp = new VerilatedVcdC;
  dut->trace(tfp, 99);
  g_tfp = tfp;
  tfp->open("waveform.vcd");
  srand(1);
  int rc = 0;
  for (vluint64_t i = 0; i < MAX_SIM && !Verilated::gotFinish(); i++) {
    dut->clk_i = 0; set_random(dut, i); dut->eval(); tfp->dump(main_time); main_time += 5;
    dut->clk_i = 1; dut->eval();                     tfp->dump(main_time); main_time += 5;
  }
  tfp->close(); dut->final(); delete dut;
  return rc;
}
