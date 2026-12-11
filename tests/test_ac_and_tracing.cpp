// IEEE 1666.1 conformance test: Small-Signal AC Analysis & Tracing (VCD + Tabular)
// Verifies sca_ac_start on an RC low-pass filter at near-DC, -3 dB corner frequency
// fc = 1 / (2*pi*R*C), and high frequency (plus TDF ac_processing coupling),
// and validates VCD and tabular trace file generation on SystemC 3.0.

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include <systemc-ams>

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kR = 1000.0;                              // 1 kOhm
constexpr double kFc = 1000.0;                             // 1 kHz exact -3 dB corner
constexpr double kC = 1.0 / (2.0 * kPi * kR * kFc);        // ~159.155 nF
constexpr double kObsAcGain = 2.0;                         // TDF AC stage gain

struct AcTraceRow {
    double freq_hz;
    double vout_mag;
    double vout_rad;
    double tdf_mag;
    double tdf_rad;
    double obs_mag;
    double obs_rad;
};

// TDF module participating in both transient and AC small-signal analysis.
SCA_TDF_MODULE(AcGainStage) {
    sca_tdf::sca_in<double> in;
    sca_tdf::sca_out<double> out;

    std::size_t transient_samples = 0;
    std::size_t ac_invocations = 0;

    SCA_CTOR(AcGainStage) : in("in"), out("out") {}

    void set_attributes() override {
        set_timestep(10.0, sc_core::SC_US);
    }

    void processing() override {
        out.write(kObsAcGain * in.read());
        ++transient_samples;
    }

    void ac_processing() override {
        sca_ac_analysis::sca_ac(out) = kObsAcGain * sca_ac_analysis::sca_ac(in);
        ++ac_invocations;
    }
};

SCA_TDF_MODULE(AcDummySink) {
    sca_tdf::sca_in<double> in;
    SCA_CTOR(AcDummySink) : in("in") {}
    void processing() override { (void)in.read(); }
};

std::string read_entire_file(const std::string& path) {
    std::ifstream ifs(path);
    if (!ifs.is_open()) {
        return "";
    }
    std::ostringstream oss;
    oss << ifs.rdbuf();
    return oss.str();
}

bool verify_ac_rc_frequency_response(const AcGainStage& stage,
                                     const std::string& tab_ac_path) {
    if (stage.ac_invocations == 0) {
        std::cerr << "FAIL: AcGainStage::ac_processing() was never invoked\n";
        return false;
    }

    std::ifstream ifs(tab_ac_path);
    if (!ifs.is_open()) {
        std::cerr << "FAIL: Could not open tabular AC trace: " << tab_ac_path << "\n";
        return false;
    }

    std::vector<AcTraceRow> rows;
    std::string line;
    while (std::getline(ifs, line)) {
        if (line.empty() || line[0] == '%') continue;
        std::istringstream iss(line);
        AcTraceRow r{};
        if (iss >> r.freq_hz >> r.vout_mag >> r.vout_rad
                >> r.tdf_mag >> r.tdf_rad >> r.obs_mag >> r.obs_rad) {
            rows.push_back(r);
        }
    }

    if (rows.size() != 4) {
        std::cerr << "FAIL: Expected 4 AC frequency rows in " << tab_ac_path
                  << ", got " << rows.size() << "\n";
        return false;
    }

    // Analytical transfer function: H(jf) = 1 / (1 + j * (f / fc))
    for (const auto& r : rows) {
        const double ratio = r.freq_hz / kFc;
        const double expected_mag = 1.0 / std::sqrt(1.0 + ratio * ratio);
        const double expected_rad = -std::atan(ratio);

        if (std::fabs(r.vout_mag - expected_mag) > 1e-6 ||
            std::fabs(r.vout_rad - expected_rad) > 1e-6) {
            std::cerr << "FAIL: ELN AC response mismatch at f=" << r.freq_hz
                      << " Hz: got (" << r.vout_mag << ", " << r.vout_rad
                      << ") expected (" << expected_mag << ", " << expected_rad << ")\n";
            return false;
        }
        if (std::fabs(r.tdf_mag - expected_mag) > 1e-6 ||
            std::fabs(r.tdf_rad - expected_rad) > 1e-6) {
            std::cerr << "FAIL: ELN->TDF AC response mismatch at f=" << r.freq_hz << " Hz\n";
            return false;
        }
        if (std::fabs(r.obs_mag - kObsAcGain * expected_mag) > 1e-6 ||
            std::fabs(r.obs_rad - expected_rad) > 1e-6) {
            std::cerr << "FAIL: TDF ac_processing gain mismatch at f=" << r.freq_hz
                      << " Hz: got mag=" << r.obs_mag << " expected "
                      << (kObsAcGain * expected_mag) << "\n";
            return false;
        }
    }

    // 1. Near-DC check (f = 0.01 Hz = 1e-5 * fc): |H| = 1.0, phase ~ 0 rad.
    if (std::fabs(rows[0].vout_mag - 1.0) > 1e-6 ||
        std::fabs(rows[0].vout_rad) > 1e-4) {
        std::cerr << "FAIL: Near-DC check failed: mag=" << rows[0].vout_mag
                  << ", rad=" << rows[0].vout_rad << "\n";
        return false;
    }

    // 2. Corner frequency check (f = fc): |H| = 1/sqrt(2) (-3.0103 dB), phase = -45 deg.
    const double fc_mag_db = 20.0 * std::log10(rows[2].vout_mag);
    const double fc_phase_deg = rows[2].vout_rad * (180.0 / kPi);
    if (std::fabs(fc_mag_db - (-3.0102999566)) > 1e-4 ||
        std::fabs(fc_phase_deg - (-45.0)) > 1e-4) {
        std::cerr << "FAIL: Corner frequency check failed: mag_db=" << fc_mag_db
                  << " dB, phase=" << fc_phase_deg << " deg\n";
        return false;
    }

    // 3. High-frequency roll-off check (f = 100 * fc): |H| ~ -40 dB, phase ~ -89.427 deg.
    const double hf_mag_db = 20.0 * std::log10(rows[3].vout_mag);
    const double hf_phase_deg = rows[3].vout_rad * (180.0 / kPi);
    if (std::fabs(hf_mag_db - (-40.000434)) > 1e-3 ||
        std::fabs(hf_phase_deg - (-89.427061)) > 1e-3) {
        std::cerr << "FAIL: High-frequency check failed: mag_db=" << hf_mag_db
                  << " dB, phase=" << hf_phase_deg << " deg\n";
        return false;
    }

    return true;
}

bool verify_trace_files(const std::string& vcd_path,
                        const std::string& tab_tr_path) {
    // 1. VCD trace verification
    const std::string vcd_content = read_entire_file(vcd_path);
    if (vcd_content.empty()) {
        std::cerr << "FAIL: VCD trace file empty or missing: " << vcd_path << "\n";
        return false;
    }
    if (vcd_content.find("$timescale") == std::string::npos ||
        vcd_content.find("$var") == std::string::npos ||
        vcd_content.find("$enddefinitions") == std::string::npos ||
        vcd_content.find("v_out") == std::string::npos ||
        vcd_content.find("#0") == std::string::npos ||
        vcd_content.find("#10000000") == std::string::npos) {
        std::cerr << "FAIL: VCD trace file missing required VCD headers/data: "
                  << vcd_path << "\n";
        return false;
    }

    // 2. Tabular transient trace verification
    const std::string tab_tr = read_entire_file(tab_tr_path);
    if (tab_tr.empty()) {
        std::cerr << "FAIL: Tabular transient trace file empty or missing: "
                  << tab_tr_path << "\n";
        return false;
    }
    if (tab_tr.find("%time") == std::string::npos ||
        tab_tr.find("v_out") == std::string::npos) {
        std::cerr << "FAIL: Tabular transient trace missing expected headers\n";
        return false;
    }
    std::size_t tr_data_rows = 0;
    {
        std::istringstream iss(tab_tr);
        std::string line;
        while (std::getline(iss, line)) {
            if (!line.empty() && line[0] != '%') ++tr_data_rows;
        }
    }
    if (tr_data_rows < 20) {
        std::cerr << "FAIL: Tabular transient trace has too few data rows ("
                  << tr_data_rows << ")\n";
        return false;
    }

    return true;
}

} // namespace

int sc_main(int, char*[]) {
    sca_eln::sca_node n_in("n_in");
    sca_eln::sca_node n_out("n_out");
    sca_eln::sca_node_ref gnd("gnd");

    // Voltage source with transient step (1.0 V) AND AC excitation (1.0 V, 0 rad).
    sca_eln::sca_vsource vin("vin",
                             /*init_value=*/1.0,
                             /*offset=*/1.0,
                             /*amplitude=*/0.0,
                             /*frequency=*/0.0,
                             /*phase=*/0.0,
                             /*delay=*/sc_core::SC_ZERO_TIME,
                             /*ac_amplitude=*/1.0,
                             /*ac_phase=*/0.0);
    sca_eln::sca_r r1("r1", kR);
    sca_eln::sca_c c1("c1", kC, /*q0=*/0.0);

    vin.p(n_in);
    vin.n(gnd);
    r1.p(n_in);
    r1.n(n_out);
    c1.p(n_out);
    c1.n(gnd);

    sca_tdf::sca_signal<double> sig_vout("sig_vout");
    sca_tdf::sca_signal<double> sig_obs_out("sig_obs_out");

    sca_eln::sca_tdf::sca_vsink vsink("vsink", 1.0);
    vsink.p(n_out);
    vsink.n(gnd);
    vsink.outp(sig_vout);

    AcGainStage stage("stage");
    stage.in(sig_vout);
    stage.out(sig_obs_out);

    AcDummySink sink("sink");
    sink.in(sig_obs_out);

    const std::string tab_tr_name = "ams_transient_rc.dat";
    const std::string tab_ac_name = "ams_ac_rc_response.dat";
    const std::string vcd_base = "ams_transient_rc";
    const std::string vcd_path = vcd_base + ".vcd";

    // 1. Register transient VCD and tabular trace files, then run transient simulation.
    sca_util::sca_trace_file* tf_vcd = sca_util::sca_create_vcd_trace_file(vcd_base.c_str());
    sca_util::sca_trace(tf_vcd, n_out, "v_out");
    sca_util::sca_trace(tf_vcd, sig_vout, "tdf_vout");

    sca_util::sca_trace_file* tf_tr = sca_util::sca_create_tabular_trace_file(tab_tr_name.c_str());
    sca_util::sca_trace(tf_tr, n_out, "v_out");
    sca_util::sca_trace(tf_tr, sig_vout, "tdf_vout");

    sc_core::sc_start(500.0, sc_core::SC_US);

    sca_util::sca_close_vcd_trace_file(tf_vcd);
    sca_util::sca_close_tabular_trace_file(tf_tr);

    // 2. Register tabular AC trace file and run small-signal AC sweep at
    //    near-DC (0.01 Hz), 100 Hz, -3 dB corner fc (1 kHz), and 100 kHz.
    sca_util::sca_trace_file* tf_ac = sca_util::sca_create_tabular_trace_file(tab_ac_name.c_str());
    tf_ac->set_mode(sca_util::sca_ac_format(sca_util::SCA_AC_MAG_RAD));
    sca_util::sca_trace(tf_ac, n_out, "v_out");
    sca_util::sca_trace(tf_ac, sig_vout, "tdf_vout");
    sca_util::sca_trace(tf_ac, sig_obs_out, "obs_vout");

    sca_util::sca_vector<double> freqs;
    freqs.resize(4);
    freqs(0) = 0.01;
    freqs(1) = 100.0;
    freqs(2) = kFc;
    freqs(3) = 100.0 * kFc;
    sca_ac_analysis::sca_ac_start(freqs);
    sca_util::sca_close_tabular_trace_file(tf_ac);

    bool ok = true;
    ok &= verify_ac_rc_frequency_response(stage, tab_ac_name);
    ok &= verify_trace_files(vcd_path, tab_tr_name);

    if (ok) {
        std::cout << "PASS: ams_ac_and_tracing (AC DC/fc/HF + TDF ac_processing exact; VCD & tabular traces valid)\n";
    }
    return ok ? EXIT_SUCCESS : EXIT_FAILURE;
}
