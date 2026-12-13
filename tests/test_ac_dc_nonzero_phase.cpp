// IEEE 1666.1 conformance regression test: AC DC (f = 0 Hz) with non-zero ac_phase
// Verifies that ELN sca_vsource, ELN sca_isource, LSF sca_source with non-zero
// ac_phase, and LSF sca_delay handle w = sca_ac_w() == 0 without divide-by-zero
// (+/-inf or NaN) during AC equation elaboration and linear AC sweeps starting
// at 0.0 Hz, while producing exact phasors at f > 0 Hz.

#include <algorithm>
#include <cctype>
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

constexpr double kVsrcAmp = 2.0;                 // 2.0 V
constexpr double kVsrcPhase = kPi / 4.0;         // +45 deg in radians
constexpr double kIsrcAmp = 1.0e-3;              // 1.0 mA
constexpr double kIsrcPhase = kPi / 6.0;         // +30 deg in radians
constexpr double kLoadR = 1000.0;                // 1 kOhm
constexpr double kLsfAmp = 1.5;                  // 1.5
constexpr double kLsfPhase = kPi / 3.0;          // +60 deg in radians
constexpr double kDelaySec = 50.0e-6;            // 50 us

struct AcRow {
    double freq_hz;
    double v_re, v_im;
    double i_re, i_im;
    double lsf_re, lsf_im;
    double dly_re, dly_im;
};

bool contains_nan_or_inf_token(const std::string& path) {
    std::ifstream ifs(path);
    if (!ifs.is_open()) {
        return true;
    }
    std::string line;
    while (std::getline(ifs, line)) {
        if (line.empty() || line[0] == '%') {
            continue;
        }
        std::string lower = line;
        std::transform(lower.begin(), lower.end(), lower.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (lower.find("nan") != std::string::npos ||
            lower.find("inf") != std::string::npos) {
            std::cerr << "FAIL: Found non-finite token in AC trace line: " << line << "\n";
            return true;
        }
    }
    return false;
}

bool verify_ac_dc_nonzero_phase(const std::string& path) {
    if (contains_nan_or_inf_token(path)) {
        return false;
    }

    std::ifstream ifs(path);
    if (!ifs.is_open()) {
        std::cerr << "FAIL: Could not open AC trace file: " << path << "\n";
        return false;
    }

    std::vector<AcRow> rows;
    std::string line;
    while (std::getline(ifs, line)) {
        if (line.empty() || line[0] == '%') {
            continue;
        }
        std::istringstream iss(line);
        AcRow r{};
        if (iss >> r.freq_hz
                >> r.v_re >> r.v_im
                >> r.i_re >> r.i_im
                >> r.lsf_re >> r.lsf_im
                >> r.dly_re >> r.dly_im) {
            rows.push_back(r);
        } else {
            std::cerr << "FAIL: Malformed AC trace row: " << line << "\n";
            return false;
        }
    }

    if (rows.size() != 5) {
        std::cerr << "FAIL: Expected 5 AC rows (0..1000 Hz linear), got "
                  << rows.size() << "\n";
        return false;
    }

    if (std::fabs(rows[0].freq_hz) > 1e-12) {
        std::cerr << "FAIL: First AC sweep point is not 0.0 Hz (got "
                  << rows[0].freq_hz << " Hz)\n";
        return false;
    }

    for (const auto& r : rows) {
        const double vals[] = {
            r.freq_hz, r.v_re, r.v_im, r.i_re, r.i_im,
            r.lsf_re, r.lsf_im, r.dly_re, r.dly_im
        };
        for (double v : vals) {
            if (!std::isfinite(v)) {
                std::cerr << "FAIL: Non-finite value at f=" << r.freq_hz << " Hz\n";
                return false;
            }
        }

        if (r.freq_hz == 0.0) {
            // At DC (w == 0), j*w*A == 0 so B_real * x = amplitude -> finite real value
            // and delay transfer function e^(-j*0*delay) == 1 -> dly == lsf.
            if (std::fabs(r.v_im) > 1e-9 || std::fabs(r.i_im) > 1e-9 ||
                std::fabs(r.lsf_im) > 1e-9 || std::fabs(r.dly_im) > 1e-9) {
                std::cerr << "FAIL: Expected zero imaginary part at f=0 Hz\n";
                return false;
            }
            if (std::fabs(r.dly_re - r.lsf_re) > 1e-6) {
                std::cerr << "FAIL: LSF delay mismatch at f=0 Hz: dly=" << r.dly_re
                          << " lsf=" << r.lsf_re << "\n";
                return false;
            }
        } else {
            const double exp_v_re = kVsrcAmp * std::cos(kVsrcPhase);
            const double exp_v_im = kVsrcAmp * std::sin(kVsrcPhase);
            if (std::fabs(r.v_re - exp_v_re) > 1e-6 ||
                std::fabs(r.v_im - exp_v_im) > 1e-6) {
                std::cerr << "FAIL: ELN vsource phasor mismatch at f=" << r.freq_hz
                          << " Hz: got (" << r.v_re << ", " << r.v_im
                          << ") expected (" << exp_v_re << ", " << exp_v_im << ")\n";
                return false;
            }

            const double i_v_amp = kIsrcAmp * kLoadR;
            const double exp_i_re = i_v_amp * std::cos(kIsrcPhase);
            const double exp_i_im = i_v_amp * std::sin(kIsrcPhase);
            if (std::fabs(r.i_re - exp_i_re) > 1e-6 ||
                std::fabs(r.i_im - exp_i_im) > 1e-6) {
                std::cerr << "FAIL: ELN isource phasor mismatch at f=" << r.freq_hz
                          << " Hz: got (" << r.i_re << ", " << r.i_im
                          << ") expected (" << exp_i_re << ", " << exp_i_im << ")\n";
                return false;
            }

            const double exp_lsf_re = kLsfAmp * std::cos(kLsfPhase);
            const double exp_lsf_im = kLsfAmp * std::sin(kLsfPhase);
            if (std::fabs(r.lsf_re - exp_lsf_re) > 1e-6 ||
                std::fabs(r.lsf_im - exp_lsf_im) > 1e-6) {
                std::cerr << "FAIL: LSF source phasor mismatch at f=" << r.freq_hz
                          << " Hz: got (" << r.lsf_re << ", " << r.lsf_im
                          << ") expected (" << exp_lsf_re << ", " << exp_lsf_im << ")\n";
                return false;
            }

            const double dly_phase = kLsfPhase - 2.0 * kPi * r.freq_hz * kDelaySec;
            const double exp_dly_re = kLsfAmp * std::cos(dly_phase);
            const double exp_dly_im = kLsfAmp * std::sin(dly_phase);
            if (std::fabs(r.dly_re - exp_dly_re) > 1e-6 ||
                std::fabs(r.dly_im - exp_dly_im) > 1e-6) {
                std::cerr << "FAIL: LSF delay phasor mismatch at f=" << r.freq_hz
                          << " Hz: got (" << r.dly_re << ", " << r.dly_im
                          << ") expected (" << exp_dly_re << ", " << exp_dly_im << ")\n";
                return false;
            }
        }
    }

    return true;
}

} // namespace

int sc_main(int, char*[]) {
    sca_eln::sca_node_ref gnd("gnd");

    // 1. ELN voltage source with non-zero ac_phase across resistive load
    sca_eln::sca_node n_v("n_v");
    sca_eln::sca_vsource vsrc("vsrc",
                              /*init_value=*/0.0, /*offset=*/0.0,
                              /*amplitude=*/0.0, /*frequency=*/0.0, /*phase=*/0.0,
                              /*delay=*/sc_core::SC_ZERO_TIME,
                              /*ac_amplitude=*/kVsrcAmp, /*ac_phase=*/kVsrcPhase,
                              /*ac_noise_amplitude=*/0.0);
    vsrc.set_timestep(10.0, sc_core::SC_US);
    sca_eln::sca_r r_v("r_v", kLoadR);
    vsrc.p(n_v);
    vsrc.n(gnd);
    r_v.p(n_v);
    r_v.n(gnd);

    // 2. ELN current source with non-zero ac_phase driving resistive load
    // Current flows from p -> n inside sca_isource; connecting p->gnd, n->n_i
    // injects +i_src into n_i so V(n_i) = +i_src * R.
    sca_eln::sca_node n_i("n_i");
    sca_eln::sca_isource isrc("isrc",
                              /*init_value=*/0.0, /*offset=*/0.0,
                              /*amplitude=*/0.0, /*frequency=*/0.0, /*phase=*/0.0,
                              /*delay=*/sc_core::SC_ZERO_TIME,
                              /*ac_amplitude=*/kIsrcAmp, /*ac_phase=*/kIsrcPhase,
                              /*ac_noise_amplitude=*/0.0);
    isrc.set_timestep(10.0, sc_core::SC_US);
    sca_eln::sca_r r_i("r_i", kLoadR);
    isrc.p(gnd);
    isrc.n(n_i);
    r_i.p(n_i);
    r_i.n(gnd);

    // 3. LSF source with non-zero ac_phase + LSF delay
    sca_lsf::sca_signal lsf_u("lsf_u");
    sca_lsf::sca_signal lsf_d("lsf_d");
    sca_lsf::sca_source lsf_src("lsf_src",
                                /*init_value=*/0.0, /*offset=*/0.0,
                                /*amplitude=*/0.0, /*frequency=*/0.0, /*phase=*/0.0,
                                /*delay=*/sc_core::SC_ZERO_TIME,
                                /*ac_amplitude=*/kLsfAmp, /*ac_phase=*/kLsfPhase,
                                /*ac_noise_amplitude=*/0.0);
    lsf_src.set_timestep(10.0, sc_core::SC_US);
    sca_lsf::sca_delay lsf_dly("lsf_dly", sca_core::sca_time(kDelaySec, sc_core::SC_SEC), 1.0, 0.0);
    lsf_src.y(lsf_u);
    lsf_dly.x(lsf_u);
    lsf_dly.y(lsf_d);

    const std::string ac_file = "ams_ac_dc_nonzero_phase.dat";
    sca_util::sca_trace_file* tf = sca_util::sca_create_tabular_trace_file(ac_file.c_str());
    tf->set_mode(sca_util::sca_ac_format(sca_util::SCA_AC_REAL_IMAG));
    sca_util::sca_trace(tf, n_v, "n_v");
    sca_util::sca_trace(tf, n_i, "n_i");
    sca_util::sca_trace(tf, lsf_u, "lsf_u");
    sca_util::sca_trace(tf, lsf_d, "lsf_d");

    // Linear AC sweep starting at DC (0.0 Hz): 0, 250, 500, 750, 1000 Hz
    sca_ac_analysis::sca_ac_start(0.0, 1000.0, 5, sca_ac_analysis::SCA_LIN);
    sca_util::sca_close_tabular_trace_file(tf);

    const bool ok = verify_ac_dc_nonzero_phase(ac_file);
    if (ok) {
        std::cout << "PASS: ams_ac_dc_nonzero_phase (ELN vsource/isource + LSF source/delay "
                     "with non-zero ac_phase at f=0 Hz..1 kHz all finite and accurate)\n";
    }
    return ok ? EXIT_SUCCESS : EXIT_FAILURE;
}
