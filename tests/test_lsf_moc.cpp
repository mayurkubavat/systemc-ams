// IEEE 1666.1 conformance test: LSF MoC (Linear Signal Flow)
// Verifies sca_lsf::sca_source, sca_lsf::sca_gain, sca_lsf::sca_add,
// and sca_lsf::sca_integ (both open-loop ramp and closed-loop first-order ODE).

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <vector>

#include <systemc-ams>

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDt = 10.0e-6; // 10 us timestep
constexpr double kSinFreq = 100.0; // 100 Hz
constexpr double kOdeInput = 4.0;
constexpr double kOdeTau = 1.0e-3; // 1 ms

struct LsfSample {
    double t;
    double sum_val;
    double integ_val;
    double ode_val;
};

SCA_TDF_MODULE(LsfSampleRecorder) {
    sca_tdf::sca_in<double> in_sum;
    sca_tdf::sca_in<double> in_integ;
    sca_tdf::sca_in<double> in_ode;

    std::vector<LsfSample> samples;

    SCA_CTOR(LsfSampleRecorder)
        : in_sum("in_sum"), in_integ("in_integ"), in_ode("in_ode") {}

    void set_attributes() override {
        set_timestep(10.0, sc_core::SC_US);
    }

    void processing() override {
        samples.push_back({
            get_time().to_seconds(),
            in_sum.read(),
            in_integ.read(),
            in_ode.read()
        });
    }
};

bool verify_lsf_analytical_responses(const LsfSampleRecorder& rec) {
    if (rec.samples.size() < 500) {
        std::cerr << "FAIL: Expected >= 500 LSF samples, got " << rec.samples.size() << "\n";
        return false;
    }

    double max_sum_err = 0.0;
    double max_integ_err = 0.0;
    double max_ode_err = 0.0;

    for (const auto& s : rec.samples) {
        // 1. Algebraic path: sum(t) = 1.0 * (3.0 * 2.0) + 2.0 * sin(2*pi*100*t)
        const double expected_sum = 6.0 + 2.0 * std::sin(2.0 * kPi * kSinFreq * s.t);
        const double sum_err = std::fabs(s.sum_val - expected_sum);
        if (sum_err > max_sum_err) max_sum_err = sum_err;
        if (sum_err > 1e-9) {
            std::cerr << "FAIL: LSF gain+add error at t=" << s.t
                      << "s: got " << s.sum_val << " expected " << expected_sum << "\n";
            return false;
        }

        // 2. Open-loop integrator: y(t) = 1.5 + 100.0 * integral_0^t (2.0 dt) = 1.5 + 200.0 * t
        const double expected_integ = 1.5 + 200.0 * s.t;
        const double integ_err = std::fabs(s.integ_val - expected_integ);
        if (integ_err > max_integ_err) max_integ_err = integ_err;
        if (integ_err > 1e-3) {
            std::cerr << "FAIL: LSF integrator error at t=" << s.t
                      << "s: got " << s.integ_val << " expected " << expected_integ << "\n";
            return false;
        }

        // 3. Closed-loop first-order ODE: dy/dt = (kOdeInput - y) / kOdeTau, y(0) = 0
        //    Analytical: y(t) = kOdeInput * (1 - exp(-t / kOdeTau))
        const double expected_ode = kOdeInput * (1.0 - std::exp(-s.t / kOdeTau));
        const double ode_err = std::fabs(s.ode_val - expected_ode);
        if (ode_err > max_ode_err) max_ode_err = ode_err;
        if (ode_err > 0.025) {
            std::cerr << "FAIL: LSF closed-loop ODE error at t=" << s.t
                      << "s: got " << s.ode_val << " expected " << expected_ode << "\n";
            return false;
        }
    }

    // Spot check steady-state of closed-loop ODE at t >= 5*tau.
    const double final_ode = rec.samples.back().ode_val;
    const double expected_final = kOdeInput * (1.0 - std::exp(-rec.samples.back().t / kOdeTau));
    if (std::fabs(final_ode - expected_final) > 0.01) {
        std::cerr << "FAIL: LSF ODE final value mismatch: got " << final_ode
                  << " expected " << expected_final << "\n";
        return false;
    }

    std::cout << "PASS: ams_lsf_moc (max_sum_err=" << max_sum_err
              << ", max_integ_err=" << max_integ_err
              << ", max_ode_err=" << max_ode_err << ")\n";
    return true;
}

} // namespace

int sc_main(int, char*[]) {
    // LSF internal signals
    sca_lsf::sca_signal lsf_dc("lsf_dc");
    sca_lsf::sca_signal lsf_sin("lsf_sin");
    sca_lsf::sca_signal lsf_gained("lsf_gained");
    sca_lsf::sca_signal lsf_sum("lsf_sum");
    sca_lsf::sca_signal lsf_integ("lsf_integ");

    // Closed-loop ODE signals: err = u - y, y = (1/tau) * integral(err)
    sca_lsf::sca_signal lsf_ode_u("lsf_ode_u");
    sca_lsf::sca_signal lsf_ode_err("lsf_ode_err");
    sca_lsf::sca_signal lsf_ode_y("lsf_ode_y");

    // TDF observation signals
    sca_tdf::sca_signal<double> tdf_sum("tdf_sum");
    sca_tdf::sca_signal<double> tdf_integ("tdf_integ");
    sca_tdf::sca_signal<double> tdf_ode("tdf_ode");

    // Sources
    sca_lsf::sca_source src_dc("src_dc", /*init_value=*/2.0, /*offset=*/2.0);
    sca_lsf::sca_source src_sin("src_sin", /*init_value=*/0.0, /*offset=*/0.0,
                                /*amplitude=*/1.0, /*frequency=*/kSinFreq);
    sca_lsf::sca_source src_ode("src_ode", /*init_value=*/kOdeInput, /*offset=*/kOdeInput);

    // Primitives: gain, add, integ
    sca_lsf::sca_gain gain1("gain1", 3.0);
    sca_lsf::sca_add add1("add1", 1.0, 2.0);
    sca_lsf::sca_integ integ1("integ1", /*k=*/100.0, /*y0=*/1.5);

    sca_lsf::sca_add ode_err_add("ode_err_add", 1.0, -1.0);
    sca_lsf::sca_integ ode_integ("ode_integ", /*k=*/1.0 / kOdeTau, /*y0=*/0.0);

    // LSF -> TDF sinks for observation
    sca_lsf::sca_tdf::sca_sink sink_sum("sink_sum", 1.0);
    sca_lsf::sca_tdf::sca_sink sink_integ("sink_integ", 1.0);
    sca_lsf::sca_tdf::sca_sink sink_ode("sink_ode", 1.0);

    LsfSampleRecorder recorder("recorder");

    // Bindings
    src_dc.y(lsf_dc);
    src_sin.y(lsf_sin);

    gain1.x(lsf_dc);
    gain1.y(lsf_gained);

    add1.x1(lsf_gained);
    add1.x2(lsf_sin);
    add1.y(lsf_sum);

    integ1.x(lsf_dc);
    integ1.y(lsf_integ);

    src_ode.y(lsf_ode_u);
    ode_err_add.x1(lsf_ode_u);
    ode_err_add.x2(lsf_ode_y);
    ode_err_add.y(lsf_ode_err);
    ode_integ.x(lsf_ode_err);
    ode_integ.y(lsf_ode_y);

    sink_sum.x(lsf_sum);
    sink_sum.outp(tdf_sum);

    sink_integ.x(lsf_integ);
    sink_integ.outp(tdf_integ);

    sink_ode.x(lsf_ode_y);
    sink_ode.outp(tdf_ode);

    recorder.in_sum(tdf_sum);
    recorder.in_integ(tdf_integ);
    recorder.in_ode(tdf_ode);

    sc_core::sc_start(5.05, sc_core::SC_MS);

    return verify_lsf_analytical_responses(recorder) ? EXIT_SUCCESS : EXIT_FAILURE;
}
