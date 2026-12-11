// IEEE 1666.1 conformance test: TDF MoC (Timed Data Flow)
// Verifies sca_tdf::sca_module, rate/timestep/delay propagation, and
// sca_tdf::sca_ltf_nd continuous-time linear transfer function accuracy.

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <vector>

#include <systemc-ams>

namespace {

constexpr double kLtfTau = 1.0e-3;   // 1 ms time constant
constexpr double kLtfGain = 2.5;     // DC gain
constexpr double kLtfStepDt = 10e-6; // 10 us sample timestep

struct RecordedSample {
    double time_s;
    double value;
};

// Producer emitting 2 samples per 100 us activation (50 us sample period).
SCA_TDF_MODULE(TdfMultirateProducer) {
    sca_tdf::sca_out<double> out;
    int seq_counter = 0;

    SCA_CTOR(TdfMultirateProducer) : out("out") {}

    void set_attributes() override {
        set_timestep(100.0, sc_core::SC_US);
        out.set_rate(2);
    }

    void processing() override {
        for (unsigned long i = 0; i < out.get_rate(); ++i) {
            ++seq_counter;
            out.write(static_cast<double>(seq_counter), i);
        }
    }
};

// Multirate downsampler + sample delay stage:
// Consumes 4 samples per activation (propagated module timestep = 200 us),
// produces 2 averaged samples per activation with delay = 1 (initialized to 99.0).
SCA_TDF_MODULE(TdfRateDelayStage) {
    sca_tdf::sca_in<double> in;
    sca_tdf::sca_out<double> out;

    sca_core::sca_time observed_mod_timestep = sc_core::SC_ZERO_TIME;
    sca_core::sca_time observed_in_timestep = sc_core::SC_ZERO_TIME;
    sca_core::sca_time observed_out_timestep = sc_core::SC_ZERO_TIME;
    bool attributes_checked = false;

    SCA_CTOR(TdfRateDelayStage) : in("in"), out("out") {}

    void set_attributes() override {
        in.set_rate(4);
        out.set_rate(2);
        out.set_delay(1);
    }

    void initialize() override {
        out.initialize(99.0, 0);
    }

    void processing() override {
        if (!attributes_checked) {
            observed_mod_timestep = get_timestep();
            observed_in_timestep = in.get_timestep();
            observed_out_timestep = out.get_timestep();
            attributes_checked = true;
        }
        double avg0 = 0.5 * (in.read(0) + in.read(1));
        double avg1 = 0.5 * (in.read(2) + in.read(3));
        out.write(avg0, 0);
        out.write(avg1, 1);
    }
};

// Consumer recording rate/delay output samples and timestamps.
SCA_TDF_MODULE(TdfSequenceSink) {
    sca_tdf::sca_in<double> in;
    std::vector<RecordedSample> samples;

    SCA_CTOR(TdfSequenceSink) : in("in") {}

    void processing() override {
        samples.push_back({in.get_time().to_seconds(), in.read()});
    }
};

// Step source for sca_tdf::sca_ltf_nd verification.
SCA_TDF_MODULE(TdfUnitStepSource) {
    sca_tdf::sca_out<double> out;

    SCA_CTOR(TdfUnitStepSource) : out("out") {}

    void set_attributes() override {
        set_timestep(10.0, sc_core::SC_US);
    }

    void processing() override {
        out.write(1.0);
    }
};

// First-order low-pass filter using sca_tdf::sca_ltf_nd:
// H(s) = kLtfGain / (1 + kLtfTau * s)
SCA_TDF_MODULE(TdfLtfFilter) {
    sca_tdf::sca_in<double> in;
    sca_tdf::sca_out<double> out;

    sca_tdf::sca_ltf_nd ltf;
    sca_util::sca_vector<double> num;
    sca_util::sca_vector<double> den;
    sca_util::sca_vector<double> state;
    std::vector<RecordedSample> samples;

    SCA_CTOR(TdfLtfFilter) : in("in"), out("out"), ltf("ltf") {}

    void initialize() override {
        num.resize(1);
        num(0) = 1.0;

        den.resize(2);
        den(0) = 1.0;
        den(1) = kLtfTau;

        state.resize(1);
        state(0) = 0.0;
    }

    void processing() override {
        double y = ltf(num, den, state, in.read(), kLtfGain);
        out.write(y);
        samples.push_back({get_time().to_seconds(), y});
    }
};

SCA_TDF_MODULE(TdfDoubleSink) {
    sca_tdf::sca_in<double> in;
    SCA_CTOR(TdfDoubleSink) : in("in") {}
    void processing() override { (void)in.read(); }
};

bool verify_tdf_rate_timestep_delay(const TdfRateDelayStage& stage,
                                    const TdfSequenceSink& sink) {
    if (!stage.attributes_checked) {
        std::cerr << "FAIL: TdfRateDelayStage::processing() never executed\n";
        return false;
    }

    const sca_core::sca_time expected_mod_ts(200.0, sc_core::SC_US);
    const sca_core::sca_time expected_in_ts(50.0, sc_core::SC_US);
    const sca_core::sca_time expected_out_ts(100.0, sc_core::SC_US);

    if (stage.observed_mod_timestep != expected_mod_ts ||
        stage.observed_in_timestep != expected_in_ts ||
        stage.observed_out_timestep != expected_out_ts) {
        std::cerr << "FAIL: Timestep propagation mismatch: mod="
                  << stage.observed_mod_timestep << " in=" << stage.observed_in_timestep
                  << " out=" << stage.observed_out_timestep << "\n";
        return false;
    }

    // Expected sequence:
    // sample 0 (delay slot): 99.0 at t=0 us
    // sample 1: avg(1,2) = 1.5 at t=100 us
    // sample 2: avg(3,4) = 3.5 at t=200 us
    // sample 3: avg(5,6) = 5.5 at t=300 us
    // sample 4: avg(7,8) = 7.5 at t=400 us
    const std::vector<double> expected_vals = {99.0, 1.5, 3.5, 5.5, 7.5, 9.5, 11.5};
    if (sink.samples.size() < expected_vals.size()) {
        std::cerr << "FAIL: Insufficient rate/delay samples: " << sink.samples.size() << "\n";
        return false;
    }

    for (std::size_t i = 0; i < expected_vals.size(); ++i) {
        double expected_t = static_cast<double>(i) * 100.0e-6;
        if (std::fabs(sink.samples[i].time_s - expected_t) > 1e-12) {
            std::cerr << "FAIL: Sample " << i << " time mismatch: got "
                      << sink.samples[i].time_s << " expected " << expected_t << "\n";
            return false;
        }
        if (std::fabs(sink.samples[i].value - expected_vals[i]) > 1e-12) {
            std::cerr << "FAIL: Sample " << i << " value mismatch: got "
                      << sink.samples[i].value << " expected " << expected_vals[i] << "\n";
            return false;
        }
    }
    return true;
}

bool verify_tdf_ltf_nd_response(const TdfLtfFilter& filter) {
    if (filter.samples.size() < 500) {
        std::cerr << "FAIL: Expected >= 500 LTF samples, got " << filter.samples.size() << "\n";
        return false;
    }

    // Check response against analytical step response y(t) = kLtfGain * (1 - exp(-t / tau)).
    // Note: backward-Euler / trapezoidal discretization error for dt=10us, tau=1ms is O(dt/tau) <= 1.5%.
    double max_err = 0.0;
    const std::vector<double> checkpoints = {0.0, 0.5e-3, 1.0e-3, 2.0e-3, 3.0e-3, 5.0e-3};
    for (double t_chk : checkpoints) {
        std::size_t idx = static_cast<std::size_t>(std::llround(t_chk / kLtfStepDt));
        if (idx >= filter.samples.size()) {
            std::cerr << "FAIL: Missing LTF checkpoint at t=" << t_chk << "\n";
            return false;
        }
        double t = filter.samples[idx].time_s;
        double got = filter.samples[idx].value;
        double expected = kLtfGain * (1.0 - std::exp(-t / kLtfTau));
        double err = std::fabs(got - expected);
        if (err > max_err) max_err = err;
        if (err > 0.025) {
            std::cerr << "FAIL: LTF mismatch at t=" << t << "s: got " << got
                      << " expected " << expected << " err=" << err << "\n";
            return false;
        }
    }

    // Verify monotonic convergence near steady-state kLtfGain.
    double final_val = filter.samples.back().value;
    if (std::fabs(final_val - kLtfGain) > 0.03) {
        std::cerr << "FAIL: LTF final value " << final_val
                  << " not converged to " << kLtfGain << "\n";
        return false;
    }

    std::cout << "PASS: ams_tdf_moc (rate/timestep/delay exact; LTF max_err="
              << max_err << ")\n";
    return true;
}

} // namespace

int sc_main(int, char*[]) {
    // Cluster 1: multirate + timestep propagation + delay
    sca_tdf::sca_signal<double> sig_prod("sig_prod");
    sca_tdf::sca_signal<double> sig_delayed("sig_delayed");

    TdfMultirateProducer prod("prod");
    TdfRateDelayStage stage("stage");
    TdfSequenceSink seq_sink("seq_sink");

    prod.out(sig_prod);
    stage.in(sig_prod);
    stage.out(sig_delayed);
    seq_sink.in(sig_delayed);

    // Cluster 2: sca_ltf_nd continuous-time transfer function
    sca_tdf::sca_signal<double> sig_step("sig_step");
    sca_tdf::sca_signal<double> sig_filt("sig_filt");

    TdfUnitStepSource step_src("step_src");
    TdfLtfFilter ltf_filter("ltf_filter");
    TdfDoubleSink ltf_sink("ltf_sink");

    step_src.out(sig_step);
    ltf_filter.in(sig_step);
    ltf_filter.out(sig_filt);
    ltf_sink.in(sig_filt);

    sc_core::sc_start(5.1, sc_core::SC_MS);

    bool ok = true;
    ok &= verify_tdf_rate_timestep_delay(stage, seq_sink);
    ok &= verify_tdf_ltf_nd_response(ltf_filter);

    return ok ? EXIT_SUCCESS : EXIT_FAILURE;
}
