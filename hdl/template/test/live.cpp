// Harness tương tác (thay FPGA): đọc lệnh dòng từ stdin, in kết quả ra stdout.
//   set <port> <hex>        đặt ngõ vào
//   eval                    tính lại mạch tổ hợp (không có xung clock)
//   tick <clk> <n> [every]  n chu kỳ đầy đủ trên ngõ vào clock, ghi VCD mỗi 'every' chu kỳ
//   get                     in "<port>=<hex>" cho mọi ngõ ra, kết thúc bằng "END"
//   flush | quit
// live_ports.h do Rust sinh từ module wrapper (Top, set_in, get_out, kOuts).
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <iostream>
#include <sstream>
#include <vector>
#include "live_ports.h"
#include "verilated.h"
#include "verilated_vcd_c.h"

static vluint64_t main_time = 0;
static vluint64_t last_dump = ~0ULL;
// Chỉ ghi VCD khi thời gian đã tiến (Verilator cảnh báo và in ra nếu ghi hai lần cùng một thời điểm).
static void dump_at(VerilatedVcdC *t) { if (last_dump == ~0ULL || main_time > last_dump) { t->dump(main_time); last_dump = main_time; } }
double sc_time_stamp() { return main_time; }

// Ghi lại mọi thay đổi của ngõ ra (để mô phỏng mạch ngoài chính xác theo từng cạnh): lệnh `watch on`, đọc bằng `events`.
static bool watch = false;
static unsigned long long half_cnt = 0;  // số nửa chu kỳ clock đã chạy
static std::vector<unsigned long long> prev_out;
struct Ev { unsigned long long half; int port; unsigned long long val; };
static std::vector<Ev> evs;
static bool ev_overflow = false;
static void check_events(Top *dut, bool record) {
  size_t n = sizeof(kOuts) / sizeof(kOuts[0]);
  if (prev_out.size() != n) prev_out.assign(n, ~0ULL);
  for (size_t i = 0; i < n; i++) {
    unsigned long long v = get_out(dut, kOuts[i]);
    if (v != prev_out[i]) {
      prev_out[i] = v;
      if (record) { if (evs.size() < 400000) evs.push_back({half_cnt, (int)i, v}); else ev_overflow = true; }
    }
  }
}

int main(int argc, char **argv) {
  Verilated::commandArgs(argc, argv);
  Verilated::traceEverOn(true);
  Top *dut = new Top;
  VerilatedVcdC *tfp = new VerilatedVcdC;
  dut->trace(tfp, 99);
  tfp->open("live.vcd");
  dut->eval(); dump_at(tfp);
  setvbuf(stdout, nullptr, _IOLBF, 0);
  printf("READY\n");
  std::string line;
  while (std::getline(std::cin, line)) {
    std::istringstream is(line); std::string cmd; is >> cmd;
    if (cmd == "set") {
      std::string n, v; is >> n >> v;
      if (!set_in(dut, n, strtoull(v.c_str(), nullptr, 16))) printf("ERR unknown input %s\n", n.c_str());
    } else if (cmd == "eval") {
      dut->eval(); main_time += 1; dump_at(tfp);
      if (watch) check_events(dut, true);
    } else if (cmd == "tick") {
      std::string clk; unsigned long long n = 1, every = 1; is >> clk >> n >> every;
      if (every == 0) every = 1;
      for (unsigned long long i = 0; i < n; i++) {
        set_in(dut, clk, 0); dut->eval(); half_cnt++; if (watch) check_events(dut, true);
        if (i % every == 0) dump_at(tfp);
        main_time += 5;
        set_in(dut, clk, 1); dut->eval(); half_cnt++; if (watch) check_events(dut, true);
        if (i % every == 0) dump_at(tfp);
        main_time += 5;
      }
    } else if (cmd == "get") {
      for (const char *o : kOuts) printf("%s=%llx\n", o, (unsigned long long)get_out(dut, o));
      printf("END\n"); continue;
    } else if (cmd == "watch") {
      std::string m; is >> m; watch = (m == "on");
      if (watch) { dut->eval(); check_events(dut, false); evs.clear(); ev_overflow = false; }
    } else if (cmd == "events") {
      for (const Ev &e : evs) printf("EV %llu %s %llx\n", e.half, kOuts[e.port], e.val);
      if (ev_overflow) printf("OVERFLOW\n");
      evs.clear(); ev_overflow = false;
      printf("END\n"); continue;
    } else if (cmd == "flush") { tfp->flush();
    } else if (cmd == "quit") { break;
    } else if (!cmd.empty()) { printf("ERR unknown command %s\n", cmd.c_str()); }
    printf("ok\n");
  }
  tfp->close(); dut->final(); delete dut;
  return 0;
}
