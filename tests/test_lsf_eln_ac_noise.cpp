// IEEE 1666.1 conformance test: LSF AC & AC-Noise + Cross-MoC AC (a = 1)
// Covers M9 corners:
//   1. m=1 (lsf), c=0 (native), a=1:
//      Native LSF 1st-order low-pass filter with sca_ac_start (analytical |H(jw)|
//      and phase including non-zero ac_phase in radians per IEEE 1666.1 clause 4.2.1.11)
//      AND sca_ac_noise_start (analytical output noise spectral density).
//   2. m=1 (lsf), c=2 (tdf_cross), a=1:
//      TDF -> sca_lsf::sca_tdf::sca_source -> LSF LPF -> sca_lsf::sca_tdf::sca_sink -> TDF
//      under sca_ac_start.
//   3. m=2 (eln), c=2 (tdf_cross), a=1:
//      TDF -> sca_eln::sca_tdf::sca_vsource -> ELN RC LPF -> sca_eln::sca_tdf::sca_vsink -> TDF
//      under sca_ac_start.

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
constexpr double kFc = 1000.0;                           // 1 kHz corner
constexpr double kOmegaC = 2.0 * kPi * kFc;              // 2*pi*1000 rad/s
constexpr double kR = 1000.0;                            // 1 kOhm
constexpr double kC = 1.0 / (2.0 * kPi * kR * kFc);      // ~159.155 nF
constexpr double kNoiseDensity = 2.0e-6;                 // 2 uV/sqrt(Hz)
constexpr double kAcPhaseRad = kPi / 4.0;                // +45 deg in radians

// TDF AC excitation source driving cross-MoC LSF and ELN networks.
SCA_TDF_MODULE(TdfAcExcitation) {
    sca_tdf::sca_out<double> out_lsf;
    sca_tdf::sca_out<double> out_eln;

    std::size_t ac_calls = 0;

    SCA_CTOR(TdfAcExcitation) : out_lsf("out_lsf"), out_eln("out_eln") {}

    void set_attributes() override {
        set_timestep(10.0, sc_core::SC_US);
    }

    void processing() override {
        out_lsf.write(0.0);
        out_eln.write(0.0);
    }

    void ac_processing() override {
        sca_ac_analysis::sca_ac(out_lsf) = sca_util::sca_complex(1.0, 0.0);
        sca_ac_analysis::sca_ac(out_eln) = sca_util::sca_complex(1.0, 0.0);
        ++ac_calls;
    }
};

// TDF AC sink receiving cross-MoC LSF and ELN responses.
SCA_TDF_MODULE(TdfAcReceiver) {
    sca_tdf::sca_in<double> in_lsf;
    sca_tdf::sca_in<double> in_eln;
    sca_tdf::sca_out<double> obs_lsf;
    sca_tdf::sca_out<double> obs_eln;

    std::size_t ac_calls = 0;

    SCA_CTOR(TdfAcReceiver)
        : in_lsf("in_lsf"), in_eln("in_eln"), obs_lsf("obs_lsf"), obs_eln("obs_eln") {}

    void processing() override {
        obs_lsf.write(in_lsf.read());
        obs_eln.write(in_eln.read());
    }

    void ac_processing() override {
        sca_ac_analysis::sca_ac(obs_lsf) = sca_ac_analysis::sca_ac(in_lsf);
        sca_ac_analysis::sca_ac(obs_eln) = sca_ac_analysis::sca_ac(in_eln);
        ++ac_calls;
    }
};

SCA_TDF_MODULE(TdfAcTerminator) {
    sca_tdf::sca_in<double> a;
    sca_tdf::sca_in<double> b;
    SCA_CTOR(TdfAcTerminator) : a("a"), b("b") {}
    void processing() override { (void)a.read(); (void)b.read(); }
};

struct AcRow {
    double freq_hz;
    double lsf_nat_mag, lsf_nat_rad;
    double lsf_ph_mag, lsf_ph_rad;
    double lsf_tdf_mag, lsf_tdf_rad;
    double eln_tdf_mag, eln_tdf_rad;
};

struct NoiseRow {
    double freq_hz;
    double lsf_nat_noise;
};

double wrap_angle_diff(double a, double b) {
    double d = a - b;
    while (d > kPi) d -= 2.0 * kPi;
    while (d < -kPi) d += 2.0 * kPi;
    return d;
}

bool verify_ac_sweep(const std::string& path,
                     const TdfAcExcitation& exc,
                     const TdfAcReceiver& rx) {
    if (exc.ac_calls == 0 || rx.ac_calls == 0) {
        std::cerr << "FAIL: TDF ac_processing() was not invoked (exc="
                  << exc.ac_calls << ", rx=" << rx.ac_calls << ")\n";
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
        if (line.empty() || line[0] == '%') continue;
        std::istringstream iss(line);
        AcRow r{};
        if (iss >> r.freq_hz
                >> r.lsf_nat_mag >> r.lsf_nat_rad
                >> r.lsf_ph_mag >> r.lsf_ph_rad
                >> r.lsf_tdf_mag >> r.lsf_tdf_rad
                >> r.eln_tdf_mag >> r.eln_tdf_rad) {
            rows.push_back(r);
        }
    }

    if (rows.size() != 4) {
        std::cerr << "FAIL: Expected 4 AC rows in " << path << ", got " << rows.size() << "\n";
        return false;
    }

    for (const auto& r : rows) {
        const double ratio = r.freq_hz / kFc;
        const double exp_mag = 1.0 / std::sqrt(1.0 + ratio * ratio);
        const double exp_rad = -std::atan(ratio);

        // 1a. Native LSF LPF (ac_phase = 0)
        if (std::fabs(r.lsf_nat_mag - exp_mag) > 1e-6 ||
            std::fabs(wrap_angle_diff(r.lsf_nat_rad, exp_rad)) > 1e-6) {
            std::cerr << "FAIL [m=1,c=0,a=1]: Native LSF AC mismatch at f=" << r.freq_hz
                      << " Hz: got (" << r.lsf_nat_mag << ", " << r.lsf_nat_rad
                      << ") expected (" << exp_mag << ", " << exp_rad << ")\n";
            return false;
        }

        // 1b. Native LSF source with non-zero ac_phase = pi/4 rad (IEEE 1666.1 clause 4.2.1.11)
        const double exp_ph_rad = exp_rad + kAcPhaseRad;
        if (std::fabs(r.lsf_ph_mag - exp_mag) > 1e-6 ||
            std::fabs(wrap_angle_diff(r.lsf_ph_rad, exp_ph_rad)) > 1e-6) {
            std::cerr << "FAIL [m=1,c=0,a=1]: Native LSF ac_phase (rad) mismatch at f="
                      << r.freq_hz << " Hz: got (" << r.lsf_ph_mag << ", " << r.lsf_ph_rad
                      << " rad) expected (" << exp_mag << ", " << exp_ph_rad << " rad)\n";
            return false;
        }

        // 2. LSF <-> TDF cross-MoC AC (source scale=2.0, sink scale=0.5 => net gain 1.0)
        if (std::fabs(r.lsf_tdf_mag - exp_mag) > 1e-6 ||
            std::fabs(wrap_angle_diff(r.lsf_tdf_rad, exp_rad)) > 1e-6) {
            std::cerr << "FAIL [m=1,c=2,a=1]: LSF-TDF cross-MoC AC mismatch at f=" << r.freq_hz
                      << " Hz: got (" << r.lsf_tdf_mag << ", " << r.lsf_tdf_rad
                      << ") expected (" << exp_mag << ", " << exp_rad << ")\n";
            return false;
        }

        // 3. ELN <-> TDF cross-MoC AC (vsource scale=2.0, vsink scale=1.0 => net gain 2.0)
        if (std::fabs(r.eln_tdf_mag - 2.0 * exp_mag) > 1e-6 ||
            std::fabs(wrap_angle_diff(r.eln_tdf_rad, exp_rad)) > 1e-6) {
            std::cerr << "FAIL [m=2,c=2,a=1]: ELN-TDF cross-MoC AC mismatch at f=" << r.freq_hz
                      << " Hz: got (" << r.eln_tdf_mag << ", " << r.eln_tdf_rad
                      << ") expected (" << (2.0 * exp_mag) << ", " << exp_rad << ")\n";
            return false;
        }
    }

    // Verify -3.0103 dB corner at f = fc (row 2)
    const double fc_db = 20.0 * std::log10(rows[2].lsf_nat_mag);
    if (std::fabs(fc_db - (-3.0102999566)) > 1e-4) {
        std::cerr << "FAIL [m=1,c=0,a=1]: LSF -3 dB corner mismatch: " << fc_db << " dB\n";
        return false;
    }

    return true;
}

bool verify_ac_noise_sweep(const std::string& path) {
    std::ifstream ifs(path);
    if (!ifs.is_open()) {
        std::cerr << "FAIL: Could not open AC noise trace file: " << path << "\n";
        return false;
    }

    std::vector<NoiseRow> rows;
    std::string line;
    while (std::getline(ifs, line)) {
        if (line.empty() || line[0] == '%') continue;
        std::istringstream iss(line);
        NoiseRow r{};
        if (iss >> r.freq_hz >> r.lsf_nat_noise) {
            rows.push_back(r);
        }
    }

    if (rows.size() != 4) {
        std::cerr << "FAIL: Expected 4 AC-noise rows in " << path << ", got " << rows.size() << "\n";
        return false;
    }

    for (const auto& r : rows) {
        const double ratio = r.freq_hz / kFc;
        const double exp_noise = kNoiseDensity / std::sqrt(1.0 + ratio * ratio);
        const double rel_err = std::fabs(r.lsf_nat_noise - exp_noise) / exp_noise;
        if (rel_err > 1e-5) {
            std::cerr << "FAIL [m=1,c=0,a=1 noise]: LSF AC noise mismatch at f=" << r.freq_hz
                      << " Hz: got " << r.lsf_nat_noise << " expected " << exp_noise << "\n";
            return false;
        }
    }
    return true;
}

} // namespace

int sc_main(int, char*[]) {
    // 1a. Native LSF 1st-order LPF (ac_amplitude=1, ac_phase=0, ac_noise_amplitude=2e-6)
    sca_lsf::sca_signal lsf_nat_u("lsf_nat_u");
    sca_lsf::sca_signal lsf_nat_err("lsf_nat_err");
    sca_lsf::sca_signal lsf_nat_y("lsf_nat_y");

    sca_lsf::sca_source lsf_nat_src("lsf_nat_src",
                                    /*init_value=*/0.0, /*offset=*/0.0,
                                    /*amplitude=*/0.0, /*frequency=*/0.0, /*phase=*/0.0,
                                    /*delay=*/sc_core::SC_ZERO_TIME,
                                    /*ac_amplitude=*/1.0, /*ac_phase=*/0.0,
                                    /*ac_noise_amplitude=*/kNoiseDensity);
    lsf_nat_src.set_timestep(10.0, sc_core::SC_US);
    sca_lsf::sca_add lsf_nat_sub("lsf_nat_sub", 1.0, -1.0);
    sca_lsf::sca_integ lsf_nat_integ("lsf_nat_integ", kOmegaC, 0.0);

    lsf_nat_src.y(lsf_nat_u);
    lsf_nat_sub.x1(lsf_nat_u);
    lsf_nat_sub.x2(lsf_nat_y);
    lsf_nat_sub.y(lsf_nat_err);
    lsf_nat_integ.x(lsf_nat_err);
    lsf_nat_integ.y(lsf_nat_y);

    // 1b. Native LSF 1st-order LPF with non-zero ac_phase = pi/4 rad
    sca_lsf::sca_signal lsf_ph_u("lsf_ph_u");
    sca_lsf::sca_signal lsf_ph_err("lsf_ph_err");
    sca_lsf::sca_signal lsf_ph_y("lsf_ph_y");

    sca_lsf::sca_source lsf_ph_src("lsf_ph_src",
                                   0.0, 0.0, 0.0, 0.0, 0.0, sc_core::SC_ZERO_TIME,
                                   /*ac_amplitude=*/1.0, /*ac_phase=*/kAcPhaseRad,
                                   /*ac_noise_amplitude=*/0.0);
    lsf_ph_src.set_timestep(10.0, sc_core::SC_US);
    sca_lsf::sca_add lsf_ph_sub("lsf_ph_sub", 1.0, -1.0);
    sca_lsf::sca_integ lsf_ph_integ("lsf_ph_integ", kOmegaC, 0.0);

    lsf_ph_src.y(lsf_ph_u);
    lsf_ph_sub.x1(lsf_ph_u);
    lsf_ph_sub.x2(lsf_ph_y);
    lsf_ph_sub.y(lsf_ph_err);
    lsf_ph_integ.x(lsf_ph_err);
    lsf_ph_integ.y(lsf_ph_y);

    // 2 & 3. Cross-MoC TDF -> LSF -> TDF and TDF -> ELN -> TDF
    sca_tdf::sca_signal<double> tdf_exc_lsf("tdf_exc_lsf");
    sca_tdf::sca_signal<double> tdf_exc_eln("tdf_exc_eln");
    sca_tdf::sca_signal<double> tdf_rx_lsf("tdf_rx_lsf");
    sca_tdf::sca_signal<double> tdf_rx_eln("tdf_rx_eln");
    sca_tdf::sca_signal<double> tdf_obs_lsf("tdf_obs_lsf");
    sca_tdf::sca_signal<double> tdf_obs_eln("tdf_obs_eln");

    TdfAcExcitation exc("exc");
    exc.out_lsf(tdf_exc_lsf);
    exc.out_eln(tdf_exc_eln);

    // 2. LSF <-> TDF LPF
    sca_lsf::sca_signal lsf_tdf_u("lsf_tdf_u");
    sca_lsf::sca_signal lsf_tdf_err("lsf_tdf_err");
    sca_lsf::sca_signal lsf_tdf_y("lsf_tdf_y");

    sca_lsf::sca_tdf::sca_source lsf_tdf_src("lsf_tdf_src", 2.0);
    sca_lsf::sca_add lsf_tdf_sub("lsf_tdf_sub", 1.0, -1.0);
    sca_lsf::sca_integ lsf_tdf_integ("lsf_tdf_integ", kOmegaC, 0.0);
    sca_lsf::sca_tdf::sca_sink lsf_tdf_snk("lsf_tdf_snk", 0.5);

    lsf_tdf_src.inp(tdf_exc_lsf);
    lsf_tdf_src.y(lsf_tdf_u);
    lsf_tdf_sub.x1(lsf_tdf_u);
    lsf_tdf_sub.x2(lsf_tdf_y);
    lsf_tdf_sub.y(lsf_tdf_err);
    lsf_tdf_integ.x(lsf_tdf_err);
    lsf_tdf_integ.y(lsf_tdf_y);
    lsf_tdf_snk.x(lsf_tdf_y);
    lsf_tdf_snk.outp(tdf_rx_lsf);

    // 3. ELN <-> TDF RC LPF
    sca_eln::sca_node n_in("n_in");
    sca_eln::sca_node n_out("n_out");
    sca_eln::sca_node_ref gnd("gnd");

    sca_eln::sca_tdf::sca_vsource eln_tdf_vsrc("eln_tdf_vsrc", 2.0);
    sca_eln::sca_r eln_r("eln_r", kR);
    sca_eln::sca_c eln_c("eln_c", kC, 0.0);
    sca_eln::sca_tdf::sca_vsink eln_tdf_vsnk("eln_tdf_vsnk", 1.0);

    eln_tdf_vsrc.inp(tdf_exc_eln);
    eln_tdf_vsrc.p(n_in);
    eln_tdf_vsrc.n(gnd);
    eln_r.p(n_in);
    eln_r.n(n_out);
    eln_c.p(n_out);
    eln_c.n(gnd);
    eln_tdf_vsnk.p(n_out);
    eln_tdf_vsnk.n(gnd);
    eln_tdf_vsnk.outp(tdf_rx_eln);

    TdfAcReceiver rx("rx");
    rx.in_lsf(tdf_rx_lsf);
    rx.in_eln(tdf_rx_eln);
    rx.obs_lsf(tdf_obs_lsf);
    rx.obs_eln(tdf_obs_eln);

    TdfAcTerminator term("term");
    term.a(tdf_obs_lsf);
    term.b(tdf_obs_eln);

    // Frequency points: near-DC, 100 Hz, fc (1 kHz), 100 kHz
    sca_util::sca_vector<double> freqs;
    freqs.resize(4);
    freqs(0) = 0.01;
    freqs(1) = 100.0;
    freqs(2) = kFc;
    freqs(3) = 100.0 * kFc;

    // 1. Run AC transfer function sweep
    const std::string ac_file = "ams_lsf_eln_ac.dat";
    sca_util::sca_trace_file* tf_ac = sca_util::sca_create_tabular_trace_file(ac_file.c_str());
    tf_ac->set_mode(sca_util::sca_ac_format(sca_util::SCA_AC_MAG_RAD));
    sca_util::sca_trace(tf_ac, lsf_nat_y, "lsf_nat_y");
    sca_util::sca_trace(tf_ac, lsf_ph_y, "lsf_ph_y");
    sca_util::sca_trace(tf_ac, tdf_obs_lsf, "lsf_tdf_y");
    sca_util::sca_trace(tf_ac, tdf_obs_eln, "eln_tdf_y");

    sca_ac_analysis::sca_ac_start(freqs);
    sca_util::sca_close_tabular_trace_file(tf_ac);

    // 2. Run AC noise sweep
    const std::string noise_file = "ams_lsf_ac_noise.dat";
    sca_util::sca_trace_file* tf_noise = sca_util::sca_create_tabular_trace_file(noise_file.c_str());
    tf_noise->set_mode(sca_util::sca_ac_format(sca_util::SCA_AC_MAG_RAD));
    sca_util::sca_trace(tf_noise, lsf_nat_y, "lsf_nat_noise");

    sca_ac_analysis::sca_ac_noise_start(freqs);
    sca_util::sca_close_tabular_trace_file(tf_noise);

    bool ok = true;
    ok &= verify_ac_sweep(ac_file, exc, rx);
    ok &= verify_ac_noise_sweep(noise_file);

    if (ok) {
        std::cout << "PASS: ams_lsf_eln_ac_noise (LSF native AC + ac_phase rad + AC-noise, "
                     "LSF<->TDF AC, ELN<->TDF AC all verified)\n";
    }
    return ok ? EXIT_SUCCESS : EXIT_FAILURE;
}
