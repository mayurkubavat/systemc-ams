// IEEE 1666.1 conformance test: Cross-MoC LSF/ELN <-> TDF/DE Converters
// Verifies all four converter pairs:
//   1. TDF -> LSF -> TDF (sca_lsf::sca_tdf::sca_source / sca_sink)
//   2. DE  -> LSF -> DE  (sca_lsf::sca_de::sca_source / sca_sink)
//   3. TDF -> ELN -> TDF (sca_eln::sca_tdf::sca_vsource / sca_vsink)
//   4. DE  -> ELN -> DE  (sca_eln::sca_de::sca_vsource / sca_vsink)

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <vector>

#include <systemc-ams>

namespace {

// TDF ramp source driving both LSF-TDF and ELN-TDF converter chains.
SCA_TDF_MODULE(TdfRampDrive) {
    sca_tdf::sca_out<double> out_lsf;
    sca_tdf::sca_out<double> out_eln;

    int step = 0;

    SCA_CTOR(TdfRampDrive) : out_lsf("out_lsf"), out_eln("out_eln") {}

    void set_attributes() override {
        set_timestep(50.0, sc_core::SC_US);
    }

    void processing() override {
        ++step;
        double v = static_cast<double>(step) * 0.5;
        out_lsf.write(v);
        out_eln.write(v);
    }
};

// TDF sink recording outputs from both LSF and ELN chains.
SCA_TDF_MODULE(TdfCrossMocMonitor) {
    sca_tdf::sca_in<double> in_lsf;
    sca_tdf::sca_in<double> in_eln;

    std::vector<double> lsf_samples;
    std::vector<double> eln_samples;

    SCA_CTOR(TdfCrossMocMonitor) : in_lsf("in_lsf"), in_eln("in_eln") {}

    void processing() override {
        lsf_samples.push_back(in_lsf.read());
        eln_samples.push_back(in_eln.read());
    }
};

// SystemC DE module driving LSF-DE and ELN-DE chains and checking responses.
SC_MODULE(DeCrossMocDriverAndMonitor) {
    sc_core::sc_out<double> de_lsf_in;
    sc_core::sc_out<double> de_eln_in;

    sc_core::sc_in<double> de_lsf_out;
    sc_core::sc_in<double> de_eln_out;

    std::vector<std::pair<double, double>> lsf_de_observations;
    std::vector<std::pair<double, double>> eln_de_observations;

    SC_CTOR(DeCrossMocDriverAndMonitor)
        : de_lsf_in("de_lsf_in"),
          de_eln_in("de_eln_in"),
          de_lsf_out("de_lsf_out"),
          de_eln_out("de_eln_out") {
        SC_THREAD(drive_and_sample);
    }

    void drive_and_sample() {
        const std::vector<double> test_inputs = {1.0, 2.0, -1.5, 4.0};
        for (double x : test_inputs) {
            de_lsf_in.write(x);
            de_eln_in.write(x);
            // Wait two 50 us analog timesteps so DE->AMS->DE settles cleanly.
            wait(100.0, sc_core::SC_US);
            lsf_de_observations.push_back({x, de_lsf_out.read()});
            eln_de_observations.push_back({x, de_eln_out.read()});
        }
    }
};

bool verify_lsf_tdf_coupling(const TdfCrossMocMonitor& mon) {
    // Chain: TdfRampDrive(0.5*k) -> sca_lsf::sca_tdf::sca_source(scale=2.0)
    //        -> sca_lsf::sca_gain(1.5) -> sca_lsf::sca_tdf::sca_sink(scale=0.5)
    // Net gain = 2.0 * 1.5 * 0.5 = 1.5
    if (mon.lsf_samples.size() < 8) {
        std::cerr << "FAIL: Insufficient LSF-TDF samples: " << mon.lsf_samples.size() << "\n";
        return false;
    }
    for (std::size_t i = 0; i < 8; ++i) {
        double u = static_cast<double>(i + 1) * 0.5;
        double expected = 1.5 * u;
        if (std::fabs(mon.lsf_samples[i] - expected) > 1e-9) {
            std::cerr << "FAIL: LSF-TDF sample " << i << ": got " << mon.lsf_samples[i]
                      << " expected " << expected << "\n";
            return false;
        }
    }
    return true;
}

bool verify_eln_tdf_coupling(const TdfCrossMocMonitor& mon) {
    // Chain: TdfRampDrive(0.5*k) -> sca_eln::sca_tdf::sca_vsource(scale=2.0)
    //        -> resistive divider R1=1k, R2=3k (ratio 3/4 = 0.75)
    //        -> sca_eln::sca_tdf::sca_vsink(scale=1.0)
    // Net gain = 2.0 * 0.75 * 1.0 = 1.5
    if (mon.eln_samples.size() < 8) {
        std::cerr << "FAIL: Insufficient ELN-TDF samples: " << mon.eln_samples.size() << "\n";
        return false;
    }
    for (std::size_t i = 0; i < 8; ++i) {
        double u = static_cast<double>(i + 1) * 0.5;
        double expected = 1.5 * u;
        if (std::fabs(mon.eln_samples[i] - expected) > 1e-9) {
            std::cerr << "FAIL: ELN-TDF sample " << i << ": got " << mon.eln_samples[i]
                      << " expected " << expected << "\n";
            return false;
        }
    }
    return true;
}

bool verify_lsf_de_coupling(const DeCrossMocDriverAndMonitor& de_mon) {
    // Chain: DE -> sca_lsf::sca_de::sca_source(scale=3.0)
    //        -> sca_lsf::sca_gain(0.5) -> sca_lsf::sca_de::sca_sink(scale=2.0) -> DE
    // Net gain = 3.0 * 0.5 * 2.0 = 3.0
    if (de_mon.lsf_de_observations.size() != 4) {
        std::cerr << "FAIL: Expected 4 LSF-DE observations, got "
                  << de_mon.lsf_de_observations.size() << "\n";
        return false;
    }
    for (const auto& obs : de_mon.lsf_de_observations) {
        double expected = 3.0 * obs.first;
        if (std::fabs(obs.second - expected) > 1e-9) {
            std::cerr << "FAIL: LSF-DE mismatch for input " << obs.first
                      << ": got " << obs.second << " expected " << expected << "\n";
            return false;
        }
    }
    return true;
}

bool verify_eln_de_coupling(const DeCrossMocDriverAndMonitor& de_mon) {
    // Chain: DE -> sca_eln::sca_de::sca_vsource(scale=4.0)
    //        -> resistive divider Ra=1k, Rb=1k (ratio 0.5)
    //        -> sca_eln::sca_de::sca_vsink(scale=0.25) -> DE
    // Net gain = 4.0 * 0.5 * 0.25 = 0.5
    if (de_mon.eln_de_observations.size() != 4) {
        std::cerr << "FAIL: Expected 4 ELN-DE observations, got "
                  << de_mon.eln_de_observations.size() << "\n";
        return false;
    }
    for (const auto& obs : de_mon.eln_de_observations) {
        double expected = 0.5 * obs.first;
        if (std::fabs(obs.second - expected) > 1e-9) {
            std::cerr << "FAIL: ELN-DE mismatch for input " << obs.first
                      << ": got " << obs.second << " expected " << expected << "\n";
            return false;
        }
    }
    return true;
}

} // namespace

int sc_main(int, char*[]) {
    // 1 & 3: TDF-coupled LSF and ELN chains
    sca_tdf::sca_signal<double> tdf_lsf_in("tdf_lsf_in");
    sca_tdf::sca_signal<double> tdf_lsf_out("tdf_lsf_out");
    sca_tdf::sca_signal<double> tdf_eln_in("tdf_eln_in");
    sca_tdf::sca_signal<double> tdf_eln_out("tdf_eln_out");

    TdfRampDrive tdf_drv("tdf_drv");
    tdf_drv.out_lsf(tdf_lsf_in);
    tdf_drv.out_eln(tdf_eln_in);

    // Path 1: TDF -> LSF -> TDF
    sca_lsf::sca_signal lsf_tdf_a("lsf_tdf_a");
    sca_lsf::sca_signal lsf_tdf_b("lsf_tdf_b");
    sca_lsf::sca_tdf::sca_source lsf_tdf_src("lsf_tdf_src", 2.0);
    sca_lsf::sca_gain lsf_tdf_gain("lsf_tdf_gain", 1.5);
    sca_lsf::sca_tdf::sca_sink lsf_tdf_snk("lsf_tdf_snk", 0.5);

    lsf_tdf_src.inp(tdf_lsf_in);
    lsf_tdf_src.y(lsf_tdf_a);
    lsf_tdf_gain.x(lsf_tdf_a);
    lsf_tdf_gain.y(lsf_tdf_b);
    lsf_tdf_snk.x(lsf_tdf_b);
    lsf_tdf_snk.outp(tdf_lsf_out);

    // Path 3: TDF -> ELN -> TDF
    sca_eln::sca_node eln_tdf_n1("eln_tdf_n1");
    sca_eln::sca_node eln_tdf_n2("eln_tdf_n2");
    sca_eln::sca_node_ref gnd_tdf("gnd_tdf");

    sca_eln::sca_tdf::sca_vsource eln_tdf_vsrc("eln_tdf_vsrc", 2.0);
    sca_eln::sca_r eln_tdf_r1("eln_tdf_r1", 1000.0);
    sca_eln::sca_r eln_tdf_r2("eln_tdf_r2", 3000.0);
    sca_eln::sca_tdf::sca_vsink eln_tdf_vsnk("eln_tdf_vsnk", 1.0);

    eln_tdf_vsrc.inp(tdf_eln_in);
    eln_tdf_vsrc.p(eln_tdf_n1);
    eln_tdf_vsrc.n(gnd_tdf);
    eln_tdf_r1.p(eln_tdf_n1);
    eln_tdf_r1.n(eln_tdf_n2);
    eln_tdf_r2.p(eln_tdf_n2);
    eln_tdf_r2.n(gnd_tdf);
    eln_tdf_vsnk.p(eln_tdf_n2);
    eln_tdf_vsnk.n(gnd_tdf);
    eln_tdf_vsnk.outp(tdf_eln_out);

    TdfCrossMocMonitor tdf_mon("tdf_mon");
    tdf_mon.in_lsf(tdf_lsf_out);
    tdf_mon.in_eln(tdf_eln_out);

    // 2 & 4: DE-coupled LSF and ELN chains
    sc_core::sc_signal<double> de_lsf_in_sig("de_lsf_in_sig");
    sc_core::sc_signal<double> de_lsf_out_sig("de_lsf_out_sig");
    sc_core::sc_signal<double> de_eln_in_sig("de_eln_in_sig");
    sc_core::sc_signal<double> de_eln_out_sig("de_eln_out_sig");

    // Path 2: DE -> LSF -> DE
    sca_lsf::sca_signal lsf_de_a("lsf_de_a");
    sca_lsf::sca_signal lsf_de_b("lsf_de_b");
    sca_lsf::sca_de::sca_source lsf_de_src("lsf_de_src", 3.0);
    sca_lsf::sca_gain lsf_de_gain("lsf_de_gain", 0.5);
    sca_lsf::sca_de::sca_sink lsf_de_snk("lsf_de_snk", 2.0);

    lsf_de_src.set_timestep(50.0, sc_core::SC_US);
    lsf_de_src.inp(de_lsf_in_sig);
    lsf_de_src.y(lsf_de_a);
    lsf_de_gain.x(lsf_de_a);
    lsf_de_gain.y(lsf_de_b);
    lsf_de_snk.x(lsf_de_b);
    lsf_de_snk.outp(de_lsf_out_sig);

    // Path 4: DE -> ELN -> DE
    sca_eln::sca_node eln_de_n1("eln_de_n1");
    sca_eln::sca_node eln_de_n2("eln_de_n2");
    sca_eln::sca_node_ref gnd_de("gnd_de");

    sca_eln::sca_de::sca_vsource eln_de_vsrc("eln_de_vsrc", 4.0);
    sca_eln::sca_r eln_de_ra("eln_de_ra", 1000.0);
    sca_eln::sca_r eln_de_rb("eln_de_rb", 1000.0);
    sca_eln::sca_de::sca_vsink eln_de_vsnk("eln_de_vsnk", 0.25);

    eln_de_vsrc.set_timestep(50.0, sc_core::SC_US);
    eln_de_vsrc.inp(de_eln_in_sig);
    eln_de_vsrc.p(eln_de_n1);
    eln_de_vsrc.n(gnd_de);
    eln_de_ra.p(eln_de_n1);
    eln_de_ra.n(eln_de_n2);
    eln_de_rb.p(eln_de_n2);
    eln_de_rb.n(gnd_de);
    eln_de_vsnk.p(eln_de_n2);
    eln_de_vsnk.n(gnd_de);
    eln_de_vsnk.outp(de_eln_out_sig);

    DeCrossMocDriverAndMonitor de_mon("de_mon");
    de_mon.de_lsf_in(de_lsf_in_sig);
    de_mon.de_eln_in(de_eln_in_sig);
    de_mon.de_lsf_out(de_lsf_out_sig);
    de_mon.de_eln_out(de_eln_out_sig);

    sc_core::sc_start(450.0, sc_core::SC_US);

    bool ok = true;
    ok &= verify_lsf_tdf_coupling(tdf_mon);
    ok &= verify_eln_tdf_coupling(tdf_mon);
    ok &= verify_lsf_de_coupling(de_mon);
    ok &= verify_eln_de_coupling(de_mon);

    if (ok) {
        std::cout << "PASS: ams_lsf_eln_converters (TDF<->LSF, DE<->LSF, TDF<->ELN, DE<->ELN all verified)\n";
    }
    return ok ? EXIT_SUCCESS : EXIT_FAILURE;
}
