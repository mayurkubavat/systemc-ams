// IEEE 1666.1 conformance test: TDF <-> DE (SystemC) Converter Ports
// Verifies bidirectional digital <-> analog handoff using sca_tdf::sca_de::sca_in
// and sca_tdf::sca_de::sca_out across SystemC 3.0 delta cycles.

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <vector>

#include <systemc-ams>

namespace {

struct DeEventRecord {
    double time_s;
    std::uint64_t delta;
    double value;
    bool flag;
};

struct TdfReadRecord {
    double time_s;
    double in_val;
    bool in_en;
    double out_val;
    bool out_flag;
};

// SystemC DE module driving digital stimulus into TDF and monitoring TDF outputs.
SC_MODULE(DeStimulusAndMonitor) {
    sc_core::sc_out<double> de_to_tdf_val;
    sc_core::sc_out<bool> de_to_tdf_en;

    sc_core::sc_in<double> tdf_to_de_val;
    sc_core::sc_in<bool> tdf_to_de_flag;

    std::vector<DeEventRecord> observed_updates;

    SC_CTOR(DeStimulusAndMonitor)
        : de_to_tdf_val("de_to_tdf_val"),
          de_to_tdf_en("de_to_tdf_en"),
          tdf_to_de_val("tdf_to_de_val"),
          tdf_to_de_flag("tdf_to_de_flag") {
        SC_THREAD(stimulus_thread);
        SC_METHOD(monitor_method);
        sensitive << tdf_to_de_val << tdf_to_de_flag;
        dont_initialize();
    }

    void stimulus_thread() {
        // t = 0 us: enable = true, val = 1.0 -> y = 2*1.0 + 0.5 = 2.5 (flag = false)
        de_to_tdf_en.write(true);
        de_to_tdf_val.write(1.0);
        wait(100.0, sc_core::SC_US);

        // t = 100 us: enable = true, val = 2.5 -> y = 2*2.5 + 0.5 = 5.5 (flag = true)
        de_to_tdf_val.write(2.5);
        wait(100.0, sc_core::SC_US);

        // t = 200 us: enable = false, val = 2.5 -> y = 0.0 (flag = false)
        de_to_tdf_en.write(false);
        wait(100.0, sc_core::SC_US);

        // t = 300 us: enable = true, val = -1.5 -> y = 2*(-1.5) + 0.5 = -2.5 (flag = false)
        de_to_tdf_en.write(true);
        de_to_tdf_val.write(-1.5);
        wait(100.0, sc_core::SC_US);

        // t = 400 us: enable = true, val = 4.0 -> y = 2*4.0 + 0.5 = 8.5 (flag = true)
        de_to_tdf_val.write(4.0);
    }

    void monitor_method() {
        observed_updates.push_back({
            sc_core::sc_time_stamp().to_seconds(),
            static_cast<std::uint64_t>(sc_core::sc_delta_count()),
            tdf_to_de_val.read(),
            tdf_to_de_flag.read()
        });
    }
};

// TDF module bridging DE inputs to DE outputs through sca_tdf::sca_de ports.
SCA_TDF_MODULE(TdfDeBridge) {
    sca_tdf::sca_de::sca_in<double> in_val;
    sca_tdf::sca_de::sca_in<bool> in_en;

    sca_tdf::sca_de::sca_out<double> out_val;
    sca_tdf::sca_de::sca_out<bool> out_flag;

    std::vector<TdfReadRecord> records;

    SCA_CTOR(TdfDeBridge)
        : in_val("in_val"),
          in_en("in_en"),
          out_val("out_val"),
          out_flag("out_flag") {}

    void set_attributes() override {
        set_timestep(50.0, sc_core::SC_US);
    }

    void processing() override {
        const double x = in_val.read();
        const bool en = in_en.read();
        const double y = en ? (2.0 * x + 0.5) : 0.0;
        const bool flag = (y > 3.0);

        out_val.write(y);
        out_flag.write(flag);

        records.push_back({get_time().to_seconds(), x, en, y, flag});
    }
};

bool verify_tdf_de_bidirectional_handoff(const TdfDeBridge& bridge,
                                         const DeStimulusAndMonitor& de_mon) {
    // Expect samples at 0, 50, 100, 150, 200, 250, 300, 350, 400, 450 us (10 samples)
    if (bridge.records.size() < 10) {
        std::cerr << "FAIL: Expected >= 10 TDF bridge samples, got "
                  << bridge.records.size() << "\n";
        return false;
    }

    // Check samples strictly inside each stimulus plateau (50, 150, 250, 350, 450 us)
    // to verify DE -> TDF propagation unambiguously regardless of zero-delay scheduling order.
    struct ExpectedPlateau {
        std::size_t sample_idx;
        double expected_in;
        bool expected_en;
        double expected_out;
        bool expected_flag;
    };

    const std::vector<ExpectedPlateau> plateaus = {
        {1,  1.0, true,   2.5, false}, // t = 50 us
        {3,  2.5, true,   5.5, true},  // t = 150 us
        {5,  2.5, false,  0.0, false}, // t = 250 us
        {7, -1.5, true,  -2.5, false}, // t = 350 us
        {9,  4.0, true,   8.5, true},  // t = 450 us
    };

    for (const auto& p : plateaus) {
        const auto& r = bridge.records[p.sample_idx];
        if (std::fabs(r.in_val - p.expected_in) > 1e-12 ||
            r.in_en != p.expected_en ||
            std::fabs(r.out_val - p.expected_out) > 1e-12 ||
            r.out_flag != p.expected_flag) {
            std::cerr << "FAIL: DE->TDF mismatch at sample " << p.sample_idx
                      << " (t=" << r.time_s << "s): got (in=" << r.in_val
                      << ", en=" << r.in_en << ", out=" << r.out_val
                      << ", flag=" << r.out_flag << ")\n";
            return false;
        }
    }

    // Verify TDF -> DE monitor observed all 5 distinct transitions across delta cycles.
    if (de_mon.observed_updates.size() < 5) {
        std::cerr << "FAIL: Expected >= 5 DE monitor updates, got "
                  << de_mon.observed_updates.size() << "\n";
        return false;
    }

    // Verify monotonic delta cycle counts on SystemC 3.0 kernel.
    for (std::size_t i = 1; i < de_mon.observed_updates.size(); ++i) {
        if (de_mon.observed_updates[i].delta <= de_mon.observed_updates[i - 1].delta) {
            std::cerr << "FAIL: Non-increasing delta count at update " << i << "\n";
            return false;
        }
    }

    // Verify every expected output level was received on the DE side with matching boolean flag.
    const std::vector<std::pair<double, bool>> expected_levels = {
        { 2.5, false},
        { 5.5, true},
        { 0.0, false},
        {-2.5, false},
        { 8.5, true},
    };

    for (const auto& lvl : expected_levels) {
        bool found = false;
        for (const auto& ev : de_mon.observed_updates) {
            if (std::fabs(ev.value - lvl.first) < 1e-12 && ev.flag == lvl.second) {
                found = true;
                break;
            }
        }
        if (!found) {
            std::cerr << "FAIL: DE monitor never observed TDF->DE value=" << lvl.first
                      << " flag=" << lvl.second << "\n";
            return false;
        }
    }

    std::cout << "PASS: ams_tdf_de_converters (TDF samples=" << bridge.records.size()
              << ", DE updates=" << de_mon.observed_updates.size() << ")\n";
    return true;
}

} // namespace

int sc_main(int, char*[]) {
    sc_core::sc_signal<double> sig_de_to_tdf_val("sig_de_to_tdf_val");
    sc_core::sc_signal<bool> sig_de_to_tdf_en("sig_de_to_tdf_en");
    sc_core::sc_signal<double> sig_tdf_to_de_val("sig_tdf_to_de_val");
    sc_core::sc_signal<bool> sig_tdf_to_de_flag("sig_tdf_to_de_flag");

    DeStimulusAndMonitor de_mon("de_mon");
    de_mon.de_to_tdf_val(sig_de_to_tdf_val);
    de_mon.de_to_tdf_en(sig_de_to_tdf_en);
    de_mon.tdf_to_de_val(sig_tdf_to_de_val);
    de_mon.tdf_to_de_flag(sig_tdf_to_de_flag);

    TdfDeBridge bridge("bridge");
    bridge.in_val(sig_de_to_tdf_val);
    bridge.in_en(sig_de_to_tdf_en);
    bridge.out_val(sig_tdf_to_de_val);
    bridge.out_flag(sig_tdf_to_de_flag);

    sc_core::sc_start(500.0, sc_core::SC_US);

    return verify_tdf_de_bidirectional_handoff(bridge, de_mon) ? EXIT_SUCCESS : EXIT_FAILURE;
}
