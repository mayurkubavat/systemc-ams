// IEEE 1666.1 conformance test: AMS1666_1-09 SystemVerilog <-> SystemC-AMS Co-Simulation
// Covers M9 corners:
//   - m=0 (tdf), c=3 (sv_ams_cosim), a=0 (transient) & a=3 (tracing)
//   - m=1 (lsf), c=3 (sv_ams_cosim), a=0 (transient) & a=3 (tracing)
//   - m=2 (eln), c=3 (sv_ams_cosim), a=0 (transient) & a=3 (tracing)
//
// Instantiates Verilated SystemVerilog RTL (`Vpwm_dac_ctrl`) in the SystemC kernel
// and couples it simultaneously in closed loop to:
//   1. ELN RC low-pass filter + closed-loop ELN PWM voltage regulator
//   2. LSF continuous-time 1st-order filter + comparator feedback
//   3. TDF DAC -> sca_ltf_nd analog plant -> 8-bit ADC feedback loop
// with both VCD and Tabular AMS tracing enabled and analytically verified.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include <systemc-ams>
#include "verilated.h"
#include "Vpwm_dac_ctrl.h"

namespace {

constexpr double kVdd = 3.2;               // Analog rail voltage (V)
constexpr double kVref = 1.6;              // Comparator threshold (V)
constexpr uint32_t kTargetDuty = 10;       // 10 / 16 = 0.625 => analytical V = 2.000 V
constexpr uint32_t kTargetAdc = 160;       // 160 / 255 * 3.2 V = 2.00784 V
constexpr double kFilterTau = 200.0e-6;    // 200 us RC/LSF time constant (fc ~ 796 Hz << 62.5 kHz PWM)
constexpr double kRegTau = 100.0e-6;       // 100 us closed-loop regulator RC time constant
constexpr double kTdfPlantTau = 40.0e-6;   // 40 us TDF analog plant time constant

// Digital interface glue: converts 1-bit SV PWM booleans to analog voltage levels
// and compares analog feedback voltages against kVref to drive SV comparator inputs.
SC_MODULE(MixedSignalBridge) {
    sc_core::sc_in<bool> pwm_in;
    sc_core::sc_in<bool> reg_pwm_in;
    sc_core::sc_in<double> v_eln_in;
    sc_core::sc_in<double> v_lsf_in;
    sc_core::sc_in<double> v_reg_in;

    sc_core::sc_out<double> v_pwm_out;
    sc_core::sc_out<double> v_reg_pwm_out;
    sc_core::sc_out<bool> cmp_eln_out;
    sc_core::sc_out<bool> cmp_lsf_out;
    sc_core::sc_out<bool> cmp_reg_out;

    SC_CTOR(MixedSignalBridge)
        : pwm_in("pwm_in"),
          reg_pwm_in("reg_pwm_in"),
          v_eln_in("v_eln_in"),
          v_lsf_in("v_lsf_in"),
          v_reg_in("v_reg_in"),
          v_pwm_out("v_pwm_out"),
          v_reg_pwm_out("v_reg_pwm_out"),
          cmp_eln_out("cmp_eln_out"),
          cmp_lsf_out("cmp_lsf_out"),
          cmp_reg_out("cmp_reg_out") {
        SC_METHOD(update_bridge);
        sensitive << pwm_in << reg_pwm_in << v_eln_in << v_lsf_in << v_reg_in;
    }

    void update_bridge() {
        v_pwm_out.write(pwm_in.read() ? kVdd : 0.0);
        v_reg_pwm_out.write(reg_pwm_in.read() ? kVdd : 0.0);
        cmp_eln_out.write(v_eln_in.read() >= kVref);
        cmp_lsf_out.write(v_lsf_in.read() >= kVref);
        cmp_reg_out.write(v_reg_in.read() >= kVref);
    }
};

// TDF DAC + continuous-time analog plant (sca_ltf_nd) + 8-bit ADC loop coupled to SV.
SCA_TDF_MODULE(TdfDacPlantAdc) {
    sca_tdf::sca_de::sca_in<uint32_t> dac_code_in;
    sca_tdf::sca_de::sca_out<uint32_t> adc_code_out;
    sca_tdf::sca_out<double> dac_v_obs;
    sca_tdf::sca_out<double> plant_v_obs;

    sca_tdf::sca_ltf_nd plant_ltf;
    sca_util::sca_vector<double> num;
    sca_util::sca_vector<double> den;
    sca_util::sca_vector<double> state;

    double last_plant_v = 0.0;
    uint32_t last_adc_code = 0;

    SCA_CTOR(TdfDacPlantAdc)
        : dac_code_in("dac_code_in"),
          adc_code_out("adc_code_out"),
          dac_v_obs("dac_v_obs"),
          plant_v_obs("plant_v_obs"),
          plant_ltf("plant_ltf") {}

    void set_attributes() override {
        set_timestep(2.0, sc_core::SC_US);
    }

    void initialize() override {
        num.resize(1);
        num(0) = 1.0;
        den.resize(2);
        den(0) = 1.0;
        den(1) = kTdfPlantTau;
        state.resize(1);
        state(0) = 0.0;
    }

    void processing() override {
        const uint32_t code = dac_code_in.read() & 0xFFu;
        const double v_dac = kVdd * static_cast<double>(code) / 255.0;
        const double v_plant = plant_ltf(num, den, state, v_dac, 1.0);
        const double norm = std::clamp(v_plant / kVdd, 0.0, 1.0);
        const uint32_t adc = static_cast<uint32_t>(std::llround(norm * 255.0));

        dac_v_obs.write(v_dac);
        plant_v_obs.write(v_plant);
        adc_code_out.write(adc);

        last_plant_v = v_plant;
        last_adc_code = adc;
    }
};

SCA_TDF_MODULE(TdfProbeSink) {
    sca_tdf::sca_in<double> a;
    sca_tdf::sca_in<double> b;
    SCA_CTOR(TdfProbeSink) : a("a"), b("b") {}
    void processing() override { (void)a.read(); (void)b.read(); }
};

// Reset & steady-state monitor running inside the SystemC kernel.
SC_MODULE(CosimMonitor) {
    sc_core::sc_in<bool> clk;
    sc_core::sc_out<bool> rst_n;
    sc_core::sc_out<uint32_t> target_duty;
    sc_core::sc_out<uint32_t> target_adc;

    sc_core::sc_in<double> v_eln;
    sc_core::sc_in<double> v_lsf;
    sc_core::sc_in<double> v_reg;
    sc_core::sc_in<uint32_t> reg_duty;
    sc_core::sc_in<uint32_t> dac_code;
    sc_core::sc_in<uint32_t> adc_code;
    sc_core::sc_in<uint32_t> eln_high_cnt;
    sc_core::sc_in<uint32_t> lsf_high_cnt;

    double eln_sum = 0.0;
    double lsf_sum = 0.0;
    double reg_sum = 0.0;
    double duty_sum = 0.0;
    std::size_t ss_samples = 0;

    SC_CTOR(CosimMonitor)
        : clk("clk"),
          rst_n("rst_n"),
          target_duty("target_duty"),
          target_adc("target_adc"),
          v_eln("v_eln"),
          v_lsf("v_lsf"),
          v_reg("v_reg"),
          reg_duty("reg_duty"),
          dac_code("dac_code"),
          adc_code("adc_code"),
          eln_high_cnt("eln_high_cnt"),
          lsf_high_cnt("lsf_high_cnt") {
        SC_THREAD(run_reset);
        SC_METHOD(sample_steady_state);
        sensitive << clk.pos();
        dont_initialize();
    }

    void run_reset() {
        target_duty.write(kTargetDuty);
        target_adc.write(kTargetAdc);
        rst_n.write(false);
        wait(5.0, sc_core::SC_US);
        rst_n.write(true);
    }

    void sample_steady_state() {
        // Average over the last 500 us [2500 us, 3000 us] to cancel PWM ripple cleanly
        const double t_us = sc_core::sc_time_stamp().to_seconds() * 1e6;
        if (t_us >= 2500.0) {
            eln_sum += v_eln.read();
            lsf_sum += v_lsf.read();
            reg_sum += v_reg.read();
            duty_sum += static_cast<double>(reg_duty.read());
            ++ss_samples;
        }
    }
};

std::string read_file(const std::string& path) {
    std::ifstream ifs(path);
    if (!ifs.is_open()) return "";
    std::ostringstream oss;
    oss << ifs.rdbuf();
    return oss.str();
}

bool verify_cosim_traces(const std::string& vcd_path, const std::string& tab_path) {
    const std::string vcd = read_file(vcd_path);
    if (vcd.empty()) {
        std::cerr << "FAIL [c=3,a=3]: Co-sim VCD trace missing or empty: " << vcd_path << "\n";
        return false;
    }
    const std::vector<std::string> vcd_tokens = {
        "$timescale", "$enddefinitions",
        "sv_pwm_out", "sv_reg_pwm", "sv_cmp_eln", "sv_cmp_lsf", "sv_cmp_reg",
        "eln_vout", "eln_reg_vout", "lsf_vout", "tdf_dac_v", "tdf_plant_v"
    };
    for (const auto& tok : vcd_tokens) {
        if (vcd.find(tok) == std::string::npos) {
            std::cerr << "FAIL [c=3,a=3]: Co-sim VCD missing token '" << tok << "'\n";
            return false;
        }
    }

    std::ifstream ifs(tab_path);
    if (!ifs.is_open()) {
        std::cerr << "FAIL [c=3,a=3]: Co-sim tabular trace missing: " << tab_path << "\n";
        return false;
    }
    std::string header;
    std::string line;
    double last_t = 0.0;
    double last_eln = 0.0, last_reg = 0.0, last_lsf = 0.0, last_dac = 0.0, last_plant = 0.0;
    std::size_t rows = 0;
    while (std::getline(ifs, line)) {
        if (line.empty()) continue;
        if (line[0] == '%') {
            header += line;
            continue;
        }
        std::istringstream iss(line);
        double t, e, r, l, d, p;
        if (iss >> t >> e >> r >> l >> d >> p) {
            last_t = t;
            last_eln = e;
            last_reg = r;
            last_lsf = l;
            last_dac = d;
            last_plant = p;
            ++rows;
        }
    }
    if (rows < 100 || last_t < 2.9e-3) {
        std::cerr << "FAIL [c=3,a=3]: Co-sim tabular trace incomplete (rows=" << rows
                  << ", last_t=" << last_t << ")\n";
        return false;
    }
    if (std::fabs(last_eln - 2.0) > 0.12 ||
        std::fabs(last_lsf - 2.0) > 0.12 ||
        std::fabs(last_reg - kVref) > 0.20 ||
        std::fabs(last_plant - (kVdd * kTargetAdc / 255.0)) > 0.05) {
        std::cerr << "FAIL [c=3,a=3]: Co-sim tabular final row out of range: eln=" << last_eln
                  << " reg=" << last_reg << " lsf=" << last_lsf
                  << " dac=" << last_dac << " plant=" << last_plant << "\n";
        return false;
    }
    return true;
}

} // namespace

int sc_main(int argc, char* argv[]) {
    Verilated::commandArgs(argc, argv);

    // 1 MHz clock (1 us period)
    sc_core::sc_clock clk("clk", 1.0, sc_core::SC_US, 0.5, 0.0, sc_core::SC_US, true);

    sc_core::sc_signal<bool> sig_rst_n("sig_rst_n");
    sc_core::sc_signal<uint32_t> sig_target_duty("sig_target_duty");
    sc_core::sc_signal<uint32_t> sig_target_adc("sig_target_adc");
    sc_core::sc_signal<bool> sig_pwm_out("sig_pwm_out");
    sc_core::sc_signal<bool> sig_reg_pwm_out("sig_reg_pwm_out");
    sc_core::sc_signal<uint32_t> sig_reg_duty("sig_reg_duty");
    sc_core::sc_signal<uint32_t> sig_dac_code("sig_dac_code");
    sc_core::sc_signal<uint32_t> sig_adc_code("sig_adc_code");
    sc_core::sc_signal<bool> sig_cmp_eln("sig_cmp_eln");
    sc_core::sc_signal<bool> sig_cmp_lsf("sig_cmp_lsf");
    sc_core::sc_signal<bool> sig_cmp_reg("sig_cmp_reg");
    sc_core::sc_signal<uint32_t> sig_eln_high_cnt("sig_eln_high_cnt");
    sc_core::sc_signal<uint32_t> sig_lsf_high_cnt("sig_lsf_high_cnt");

    sc_core::sc_signal<double> sig_v_pwm("sig_v_pwm");
    sc_core::sc_signal<double> sig_v_reg_pwm("sig_v_reg_pwm");
    sc_core::sc_signal<double> sig_v_eln("sig_v_eln");
    sc_core::sc_signal<double> sig_v_lsf("sig_v_lsf");
    sc_core::sc_signal<double> sig_v_reg("sig_v_reg");

    // Verilated SystemVerilog RTL module
    Vpwm_dac_ctrl sv_ctrl("sv_ctrl");
    sv_ctrl.clk(clk);
    sv_ctrl.rst_n(sig_rst_n);
    sv_ctrl.target_duty(sig_target_duty);
    sv_ctrl.cmp_eln_high(sig_cmp_eln);
    sv_ctrl.cmp_lsf_high(sig_cmp_lsf);
    sv_ctrl.cmp_reg_high(sig_cmp_reg);
    sv_ctrl.target_adc(sig_target_adc);
    sv_ctrl.adc_code(sig_adc_code);
    sv_ctrl.pwm_out(sig_pwm_out);
    sv_ctrl.reg_pwm_out(sig_reg_pwm_out);
    sv_ctrl.reg_duty(sig_reg_duty);
    sv_ctrl.dac_code(sig_dac_code);
    sv_ctrl.eln_high_cnt(sig_eln_high_cnt);
    sv_ctrl.lsf_high_cnt(sig_lsf_high_cnt);

    // Mixed-signal voltage/comparator bridge
    MixedSignalBridge bridge("bridge");
    bridge.pwm_in(sig_pwm_out);
    bridge.reg_pwm_in(sig_reg_pwm_out);
    bridge.v_eln_in(sig_v_eln);
    bridge.v_lsf_in(sig_v_lsf);
    bridge.v_reg_in(sig_v_reg);
    bridge.v_pwm_out(sig_v_pwm);
    bridge.v_reg_pwm_out(sig_v_reg_pwm);
    bridge.cmp_eln_out(sig_cmp_eln);
    bridge.cmp_lsf_out(sig_cmp_lsf);
    bridge.cmp_reg_out(sig_cmp_reg);

    // 1a. ELN RC Low-Pass Filter driven by SV `pwm_out` (m=2, c=3)
    //     R = 10 kOhm, C = 20 nF => tau = 200 us
    sca_eln::sca_node n_eln_in("n_eln_in");
    sca_eln::sca_node n_eln_out("n_eln_out");
    sca_eln::sca_node_ref gnd_eln("gnd_eln");

    sca_eln::sca_de::sca_vsource eln_vsrc("eln_vsrc", 1.0);
    sca_eln::sca_r eln_r("eln_r", 10000.0);
    sca_eln::sca_c eln_c("eln_c", 20.0e-9, 0.0);
    sca_eln::sca_de::sca_vsink eln_vsink("eln_vsink", 1.0);

    eln_vsrc.set_timestep(1.0, sc_core::SC_US);
    eln_vsrc.inp(sig_v_pwm);
    eln_vsrc.p(n_eln_in);
    eln_vsrc.n(gnd_eln);
    eln_r.p(n_eln_in);
    eln_r.n(n_eln_out);
    eln_c.p(n_eln_out);
    eln_c.n(gnd_eln);
    eln_vsink.p(n_eln_out);
    eln_vsink.n(gnd_eln);
    eln_vsink.outp(sig_v_eln);

    // 1b. Closed-Loop ELN PWM Regulator driven by SV `reg_pwm_out` -> `cmp_reg_high` (m=2, c=3)
    //     R = 10 kOhm, C = 10 nF => tau = 100 us
    sca_eln::sca_node n_reg_in("n_reg_in");
    sca_eln::sca_node n_reg_out("n_reg_out");
    sca_eln::sca_node_ref gnd_reg("gnd_reg");

    sca_eln::sca_de::sca_vsource reg_vsrc("reg_vsrc", 1.0);
    sca_eln::sca_r reg_r("reg_r", 10000.0);
    sca_eln::sca_c reg_c("reg_c", 10.0e-9, 0.0);
    sca_eln::sca_de::sca_vsink reg_vsink("reg_vsink", 1.0);

    reg_vsrc.set_timestep(1.0, sc_core::SC_US);
    reg_vsrc.inp(sig_v_reg_pwm);
    reg_vsrc.p(n_reg_in);
    reg_vsrc.n(gnd_reg);
    reg_r.p(n_reg_in);
    reg_r.n(n_reg_out);
    reg_c.p(n_reg_out);
    reg_c.n(gnd_reg);
    reg_vsink.p(n_reg_out);
    reg_vsink.n(gnd_reg);
    reg_vsink.outp(sig_v_reg);

    // 2. LSF Continuous-Time 1st-Order Filter driven by SV `pwm_out` (m=1, c=3)
    sca_lsf::sca_signal lsf_u("lsf_u");
    sca_lsf::sca_signal lsf_err("lsf_err");
    sca_lsf::sca_signal lsf_y("lsf_y");

    sca_lsf::sca_de::sca_source lsf_src("lsf_src", 1.0);
    sca_lsf::sca_add lsf_sub("lsf_sub", 1.0, -1.0);
    sca_lsf::sca_integ lsf_integ("lsf_integ", 1.0 / kFilterTau, 0.0);
    sca_lsf::sca_de::sca_sink lsf_snk("lsf_snk", 1.0);

    lsf_src.set_timestep(1.0, sc_core::SC_US);
    lsf_src.inp(sig_v_pwm);
    lsf_src.y(lsf_u);
    lsf_sub.x1(lsf_u);
    lsf_sub.x2(lsf_y);
    lsf_sub.y(lsf_err);
    lsf_integ.x(lsf_err);
    lsf_integ.y(lsf_y);
    lsf_snk.x(lsf_y);
    lsf_snk.outp(sig_v_lsf);

    // 3. TDF Closed-Loop DAC -> Analog Plant -> 8-bit ADC coupled to SV (m=0, c=3)
    sca_tdf::sca_signal<double> sig_tdf_dac_v("sig_tdf_dac_v");
    sca_tdf::sca_signal<double> sig_tdf_plant_v("sig_tdf_plant_v");

    TdfDacPlantAdc tdf_loop("tdf_loop");
    tdf_loop.dac_code_in(sig_dac_code);
    tdf_loop.adc_code_out(sig_adc_code);
    tdf_loop.dac_v_obs(sig_tdf_dac_v);
    tdf_loop.plant_v_obs(sig_tdf_plant_v);

    TdfProbeSink tdf_probe("tdf_probe");
    tdf_probe.a(sig_tdf_dac_v);
    tdf_probe.b(sig_tdf_plant_v);

    // Monitor & reset driver
    CosimMonitor mon("mon");
    mon.clk(clk);
    mon.rst_n(sig_rst_n);
    mon.target_duty(sig_target_duty);
    mon.target_adc(sig_target_adc);
    mon.v_eln(sig_v_eln);
    mon.v_lsf(sig_v_lsf);
    mon.v_reg(sig_v_reg);
    mon.reg_duty(sig_reg_duty);
    mon.dac_code(sig_dac_code);
    mon.adc_code(sig_adc_code);
    mon.eln_high_cnt(sig_eln_high_cnt);
    mon.lsf_high_cnt(sig_lsf_high_cnt);

    // 4. AMS VCD & Tabular Tracing covering SV + ELN + LSF + TDF (m in {0,1,2}, c=3, a=3)
    const std::string vcd_base = "ams_sv_ams_cosim";
    const std::string vcd_path = vcd_base + ".vcd";
    const std::string tab_path = "ams_sv_ams_cosim.dat";

    sca_util::sca_trace_file* tf_vcd = sca_util::sca_create_vcd_trace_file(vcd_base.c_str());
    sca_util::sca_trace(tf_vcd, sig_pwm_out, "sv_pwm_out");
    sca_util::sca_trace(tf_vcd, sig_reg_pwm_out, "sv_reg_pwm");
    sca_util::sca_trace(tf_vcd, sig_cmp_eln, "sv_cmp_eln");
    sca_util::sca_trace(tf_vcd, sig_cmp_lsf, "sv_cmp_lsf");
    sca_util::sca_trace(tf_vcd, sig_cmp_reg, "sv_cmp_reg");
    sca_util::sca_trace(tf_vcd, n_eln_out, "eln_vout");
    sca_util::sca_trace(tf_vcd, n_reg_out, "eln_reg_vout");
    sca_util::sca_trace(tf_vcd, lsf_y, "lsf_vout");
    sca_util::sca_trace(tf_vcd, sig_tdf_dac_v, "tdf_dac_v");
    sca_util::sca_trace(tf_vcd, sig_tdf_plant_v, "tdf_plant_v");

    sca_util::sca_trace_file* tf_tab = sca_util::sca_create_tabular_trace_file(tab_path.c_str());
    sca_util::sca_trace(tf_tab, n_eln_out, "eln_vout");
    sca_util::sca_trace(tf_tab, n_reg_out, "eln_reg_vout");
    sca_util::sca_trace(tf_tab, lsf_y, "lsf_vout");
    sca_util::sca_trace(tf_tab, sig_tdf_dac_v, "tdf_dac_v");
    sca_util::sca_trace(tf_tab, sig_tdf_plant_v, "tdf_plant_v");

    sc_core::sc_start(3.0, sc_core::SC_MS);

    sca_util::sca_close_vcd_trace_file(tf_vcd);
    sca_util::sca_close_tabular_trace_file(tf_tab);

    bool ok = true;

    if (mon.ss_samples < 400) {
        std::cerr << "FAIL: Insufficient steady-state samples: " << mon.ss_samples << "\n";
        return EXIT_FAILURE;
    }

    const double expected_pwm_v = kVdd * (static_cast<double>(kTargetDuty) / 16.0); // 2.000 V
    const double avg_eln = mon.eln_sum / static_cast<double>(mon.ss_samples);
    const double avg_lsf = mon.lsf_sum / static_cast<double>(mon.ss_samples);
    const double avg_reg = mon.reg_sum / static_cast<double>(mon.ss_samples);
    const double avg_duty = mon.duty_sum / static_cast<double>(mon.ss_samples);
    const double expected_tdf_v = kVdd * (static_cast<double>(kTargetAdc) / 255.0);

    // Check 1: ELN PWM RC filter steady-state average == Vdd * D (2.000 V)
    if (std::fabs(avg_eln - expected_pwm_v) > 0.03) {
        std::cerr << "FAIL [m=2,c=3]: ELN PWM steady-state avg=" << avg_eln
                  << " V, expected " << expected_pwm_v << " V\n";
        ok = false;
    }

    // Check 2: LSF PWM CT filter steady-state average == Vdd * D (2.000 V)
    if (std::fabs(avg_lsf - expected_pwm_v) > 0.03) {
        std::cerr << "FAIL [m=1,c=3]: LSF PWM steady-state avg=" << avg_lsf
                  << " V, expected " << expected_pwm_v << " V\n";
        ok = false;
    }

    // Check 3: Closed-loop comparator feedback actually incremented SV counters
    if (sig_eln_high_cnt.read() < 2000 || sig_lsf_high_cnt.read() < 2000) {
        std::cerr << "FAIL [c=3 feedback]: SV comparator counters too low (eln="
                  << sig_eln_high_cnt.read() << ", lsf=" << sig_lsf_high_cnt.read() << ")\n";
        ok = false;
    }

    // Check 4: Closed-loop ELN regulator converged to Vref (1.6 V) and duty ~ 8/16 (0.50)
    if (std::fabs(avg_reg - kVref) > 0.12 || std::fabs(avg_duty - 8.0) > 1.0) {
        std::cerr << "FAIL [m=2,c=3 closed-loop]: Regulator avg_v=" << avg_reg
                  << " V (exp " << kVref << "), avg_duty=" << avg_duty << " (exp 8.0)\n";
        ok = false;
    }

    // Check 5: Closed-loop SV <-> TDF DAC/Plant/ADC tracking converged to target_adc (160)
    const int adc_err = std::abs(static_cast<int>(tdf_loop.last_adc_code) - static_cast<int>(kTargetAdc));
    const int dac_err = std::abs(static_cast<int>(sig_dac_code.read()) - static_cast<int>(kTargetAdc));
    if (adc_err > 1 || dac_err > 1 || std::fabs(tdf_loop.last_plant_v - expected_tdf_v) > 0.03) {
        std::cerr << "FAIL [m=0,c=3]: SV-TDF loop mismatch: dac_code=" << sig_dac_code.read()
                  << " adc_code=" << tdf_loop.last_adc_code << " (exp " << kTargetAdc
                  << "), plant_v=" << tdf_loop.last_plant_v << " V (exp " << expected_tdf_v << " V)\n";
        ok = false;
    }

    // Check 6: Co-simulation VCD + Tabular trace verification
    ok &= verify_cosim_traces(vcd_path, tab_path);

    if (ok) {
        std::cout << "PASS: ams_sv_ams_cosim (SV<->ELN avg=" << avg_eln
                  << " V, SV<->ELN reg=" << avg_reg << " V [duty=" << avg_duty << "/16], "
                  << "SV<->LSF avg=" << avg_lsf << " V, SV<->TDF plant=" << tdf_loop.last_plant_v
                  << " V [dac=" << sig_dac_code.read() << ", adc=" << tdf_loop.last_adc_code
                  << "], VCD+Tabular traces valid)\n";
    }
    return ok ? EXIT_SUCCESS : EXIT_FAILURE;
}
