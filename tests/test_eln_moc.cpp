// IEEE 1666.1 conformance test: ELN MoC (Electrical Linear Networks)
// Verifies RC low-pass step response with sca_eln::sca_vsource, sca_eln::sca_r,
// sca_eln::sca_c, and sca_eln::sca_node_ref against V(t) = V0 * (1 - exp(-t / (R*C))).

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <vector>

#include <systemc-ams>

namespace {

constexpr double kV0 = 5.0;          // 5.0 V step input
constexpr double kR = 1000.0;        // 1 kOhm
constexpr double kC = 1.0e-6;        // 1 uF
constexpr double kTau = kR * kC;     // 1 ms
constexpr double kDt = 10.0e-6;      // 10 us timestep

struct ElnSample {
    double t;
    double v_in;
    double v_out;
};

SCA_TDF_MODULE(ElnVoltageRecorder) {
    sca_tdf::sca_in<double> in_vin;
    sca_tdf::sca_in<double> in_vout;

    std::vector<ElnSample> samples;

    SCA_CTOR(ElnVoltageRecorder) : in_vin("in_vin"), in_vout("in_vout") {}

    void set_attributes() override {
        set_timestep(10.0, sc_core::SC_US);
    }

    void processing() override {
        samples.push_back({
            get_time().to_seconds(),
            in_vin.read(),
            in_vout.read()
        });
    }
};

bool verify_eln_rc_step_response(const ElnVoltageRecorder& rec) {
    if (rec.samples.size() < 500) {
        std::cerr << "FAIL: Expected >= 500 ELN samples, got " << rec.samples.size() << "\n";
        return false;
    }

    // Initial condition at t = 0: capacitor has q0 = 0 => V_out(0) = 0 V.
    if (std::fabs(rec.samples[0].v_out) > 1e-12) {
        std::cerr << "FAIL: Expected V_out(0) = 0.0 V, got " << rec.samples[0].v_out << "\n";
        return false;
    }

    double max_err = 0.0;
    for (const auto& s : rec.samples) {
        if (std::fabs(s.v_in - kV0) > 1e-12) {
            std::cerr << "FAIL: V_in mismatch at t=" << s.t << "s: got " << s.v_in
                      << " expected " << kV0 << "\n";
            return false;
        }
        const double expected_vout = kV0 * (1.0 - std::exp(-s.t / kTau));
        const double err = std::fabs(s.v_out - expected_vout);
        if (err > max_err) max_err = err;
        // Tight tolerance: < 15 mV (0.3% of full-scale 5 V) across entire transient.
        if (err > 0.015) {
            std::cerr << "FAIL: ELN RC step error at t=" << s.t
                      << "s: got " << s.v_out << " expected " << expected_vout
                      << " err=" << err << "\n";
            return false;
        }
    }

    // Verify specific analytical checkpoints (t = 1*tau => 63.21%, t = 5*tau => 99.33%).
    const std::size_t idx_1tau = static_cast<std::size_t>(std::llround(kTau / kDt));
    const std::size_t idx_5tau = static_cast<std::size_t>(std::llround(5.0 * kTau / kDt));

    const double expected_1tau = kV0 * (1.0 - std::exp(-1.0));
    const double expected_5tau = kV0 * (1.0 - std::exp(-5.0));

    if (std::fabs(rec.samples[idx_1tau].v_out - expected_1tau) > 0.015 ||
        std::fabs(rec.samples[idx_5tau].v_out - expected_5tau) > 0.005) {
        std::cerr << "FAIL: ELN RC checkpoint mismatch: 1tau=" << rec.samples[idx_1tau].v_out
                  << " (exp " << expected_1tau << "), 5tau=" << rec.samples[idx_5tau].v_out
                  << " (exp " << expected_5tau << ")\n";
        return false;
    }

    std::cout << "PASS: ams_eln_moc (RC step max_err=" << max_err
              << " V, V(1tau)=" << rec.samples[idx_1tau].v_out
              << " V, V(5tau)=" << rec.samples[idx_5tau].v_out << " V)\n";
    return true;
}

} // namespace

int sc_main(int, char*[]) {
    sca_eln::sca_node n_in("n_in");
    sca_eln::sca_node n_out("n_out");
    sca_eln::sca_node_ref gnd("gnd");

    // Step voltage source V0 = 5.0 V from t = 0 onward
    sca_eln::sca_vsource vin("vin", /*init_value=*/kV0, /*offset=*/kV0);
    sca_eln::sca_r r1("r1", kR);
    sca_eln::sca_c c1("c1", kC, /*q0=*/0.0);

    vin.p(n_in);
    vin.n(gnd);

    r1.p(n_in);
    r1.n(n_out);

    c1.p(n_out);
    c1.n(gnd);

    sca_tdf::sca_signal<double> sig_vin("sig_vin");
    sca_tdf::sca_signal<double> sig_vout("sig_vout");

    sca_eln::sca_tdf::sca_vsink probe_in("probe_in", 1.0);
    sca_eln::sca_tdf::sca_vsink probe_out("probe_out", 1.0);

    probe_in.p(n_in);
    probe_in.n(gnd);
    probe_in.outp(sig_vin);

    probe_out.p(n_out);
    probe_out.n(gnd);
    probe_out.outp(sig_vout);

    ElnVoltageRecorder recorder("recorder");
    recorder.in_vin(sig_vin);
    recorder.in_vout(sig_vout);

    sc_core::sc_start(5.05, sc_core::SC_MS);

    return verify_eln_rc_step_response(recorder) ? EXIT_SUCCESS : EXIT_FAILURE;
}
