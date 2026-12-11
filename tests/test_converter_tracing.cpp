// IEEE 1666.1 conformance test: Converter VCD/Tabular & Interactive Tracing on SystemC 3.0 (a = 3)
// Covers M9 corners:
//   1. m=0 (tdf), c=1 (de_sc),     a=3: VCD + Tabular trace of TDF <-> DE converter ports & sc_signals
//   2. m=1 (lsf), c=1 (de_sc),     a=3: VCD + Tabular trace of LSF <-> DE converter chain
//   3. m=1 (lsf), c=2 (tdf_cross), a=3: VCD + Tabular trace of LSF <-> TDF converter chain
//   4. m=2 (eln), c=1 (de_sc),     a=3: VCD + Tabular trace of ELN <-> DE converter chain
//   5. m=2 (eln), c=2 (tdf_cross), a=3: VCD + Tabular trace of ELN <-> TDF converter chain + interactive trace

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include <systemc-ams>

namespace {

// SystemC DE source driving TDF-DE, LSF-DE, and ELN-DE chains.
SC_MODULE(DeTraceDriver) {
    sc_core::sc_out<double> out_tdf;
    sc_core::sc_out<double> out_lsf;
    sc_core::sc_out<double> out_eln;
    sc_core::sc_out<bool> out_flag;

    SC_CTOR(DeTraceDriver)
        : out_tdf("out_tdf"), out_lsf("out_lsf"), out_eln("out_eln"), out_flag("out_flag") {
        SC_THREAD(run);
    }

    void run() {
        // Step 1 [0, 200 us): 2.0 V, flag=false
        out_tdf.write(2.0);
        out_lsf.write(2.0);
        out_eln.write(2.0);
        out_flag.write(false);
        wait(200.0, sc_core::SC_US);

        // Step 2 [200, 500 us]: 4.0 V, flag=true
        out_tdf.write(4.0);
        out_lsf.write(4.0);
        out_eln.write(4.0);
        out_flag.write(true);
    }
};

// TDF <-> DE bridge (m=0, c=1)
SCA_TDF_MODULE(TdfDeTraceBridge) {
    sca_tdf::sca_de::sca_in<double> de_in;
    sca_tdf::sca_de::sca_out<double> de_out;

    SCA_CTOR(TdfDeTraceBridge) : de_in("de_in"), de_out("de_out") {}

    void set_attributes() override {
        set_timestep(20.0, sc_core::SC_US);
    }

    void processing() override {
        de_out.write(1.5 * de_in.read());
    }
};

// TDF source driving TDF <-> LSF and TDF <-> ELN chains
SCA_TDF_MODULE(TdfCrossTraceSource) {
    sca_tdf::sca_out<double> out_lsf;
    sca_tdf::sca_out<double> out_eln;

    SCA_CTOR(TdfCrossTraceSource) : out_lsf("out_lsf"), out_eln("out_eln") {}

    void set_attributes() override {
        set_timestep(20.0, sc_core::SC_US);
    }

    void processing() override {
        const double t_us = get_time().to_seconds() * 1e6;
        const double v = (t_us < 200.0) ? 1.0 : 3.0;
        out_lsf.write(v);
        out_eln.write(v);
    }
};

SCA_TDF_MODULE(TdfCrossTraceSink) {
    sca_tdf::sca_in<double> in_lsf;
    sca_tdf::sca_in<double> in_eln;

    SCA_CTOR(TdfCrossTraceSink) : in_lsf("in_lsf"), in_eln("in_eln") {}

    void processing() override {
        (void)in_lsf.read();
        (void)in_eln.read();
    }
};

// Interactive trace callback observer for sca_eln::sca_tdf::sca_vsource current
struct InteractiveCurrentRecorder {
    std::vector<double> currents;
    const sca_eln::sca_tdf::sca_vsource* src = nullptr;

    static void callback(void* arg) {
        auto* self = static_cast<InteractiveCurrentRecorder*>(arg);
        if (self != nullptr && self->src != nullptr) {
            self->currents.push_back(self->src->get_typed_trace_value());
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

struct TabRow {
    double t;
    double vals[11];
};

bool verify_vcd_trace(const std::string& vcd_path) {
    const std::string content = read_file(vcd_path);
    if (content.empty()) {
        std::cerr << "FAIL: VCD trace file missing or empty: " << vcd_path << "\n";
        return false;
    }

    const std::vector<std::string> required_tokens = {
        "$timescale", "$enddefinitions", "#0",
        "de_flag", "tdf_de_in", "tdf_de_out",
        "lsf_de_sig", "lsf_de_out",
        "lsf_tdf_sig", "lsf_tdf_out",
        "eln_de_node", "eln_de_out",
        "eln_tdf_node", "eln_tdf_out", "eln_tdf_isrc"
    };
    for (const auto& tok : required_tokens) {
        if (content.find(tok) == std::string::npos) {
            std::cerr << "FAIL: VCD trace missing token '" << tok << "' in " << vcd_path << "\n";
            return false;
        }
    }
    return true;
}

bool verify_tabular_trace(const std::string& tab_path) {
    std::ifstream ifs(tab_path);
    if (!ifs.is_open()) {
        std::cerr << "FAIL: Tabular trace file missing: " << tab_path << "\n";
        return false;
    }

    std::string header;
    std::vector<TabRow> rows;
    std::string line;
    while (std::getline(ifs, line)) {
        if (line.empty()) continue;
        if (line[0] == '%') {
            header += line;
            continue;
        }
        std::istringstream iss(line);
        TabRow r{};
        if (iss >> r.t
                >> r.vals[0] >> r.vals[1]
                >> r.vals[2] >> r.vals[3]
                >> r.vals[4] >> r.vals[5]
                >> r.vals[6] >> r.vals[7]
                >> r.vals[8] >> r.vals[9] >> r.vals[10]) {
            rows.push_back(r);
        }
    }

    const std::vector<std::string> expected_cols = {
        "tdf_de_in", "tdf_de_out",
        "lsf_de_sig", "lsf_de_out",
        "lsf_tdf_sig", "lsf_tdf_out",
        "eln_de_node", "eln_de_out",
        "eln_tdf_node", "eln_tdf_out", "eln_tdf_isrc"
    };
    for (const auto& col : expected_cols) {
        if (header.find(col) == std::string::npos) {
            std::cerr << "FAIL: Tabular trace header missing column '" << col << "'\n";
            return false;
        }
    }

    if (rows.size() < 20) {
        std::cerr << "FAIL: Tabular trace has too few rows: " << rows.size() << "\n";
        return false;
    }

    // Verify steady-state plateau values at t = 400 us (well inside step 2):
    //   0: tdf_de_in   = 4.0
    //   1: tdf_de_out  = 6.0   (1.5 * 4.0)
    //   2: lsf_de_sig  = 8.0   (scale=2.0 * 4.0)
    //   3: lsf_de_out  = 4.0   (sink scale=0.5 * 8.0)
    //   4: lsf_tdf_sig = 9.0   (scale=3.0 * 3.0)
    //   5: lsf_tdf_out = 4.5   (sink scale=0.5 * 9.0)
    //   6: eln_de_node = 4.0   (vsrc scale=2.0 * 4.0 = 8.0 V through 1k/1k divider -> 4.0 V)
    //   7: eln_de_out  = 4.0   (vsink scale=1.0 * 4.0)
    //   8: eln_tdf_node= 3.0   (vsrc scale=2.0 * 3.0 = 6.0 V through 1k/1k divider -> 3.0 V)
    //   9: eln_tdf_out = 3.0   (vsink scale=1.0 * 3.0)
    //  10: eln_tdf_isrc=-0.003 (-6.0 V / 2000 Ohm = -3 mA, passive sign convention into p)
    const double expected_late[11] = {
        4.0, 6.0, 8.0, 4.0, 9.0, 4.5, 4.0, 4.0, 3.0, 3.0, -0.003
    };
    bool checked_late = false;
    for (const auto& r : rows) {
        if (std::fabs(r.t - 400.0e-6) < 1e-9) {
            checked_late = true;
            for (int c = 0; c < 11; ++c) {
                if (std::fabs(r.vals[c] - expected_late[c]) > 1e-6) {
                    std::cerr << "FAIL: Tabular trace mismatch at t=400us col " << c
                              << " (" << expected_cols[c] << "): got " << r.vals[c]
                              << " expected " << expected_late[c] << "\n";
                    return false;
                }
            }
            break;
        }
    }
    if (!checked_late) {
        std::cerr << "FAIL: Tabular trace did not contain timestamp t=400us\n";
        return false;
    }
    return true;
}

bool verify_interactive_trace(const InteractiveCurrentRecorder& rec) {
    // At t = 400 us, eln_tdf_vsrc drives 6.0 V into 2 kOhm => current = -3 mA.
    if (rec.currents.size() < 20) {
        std::cerr << "FAIL [m=2,c=2,a=3 interactive]: Too few interactive trace callbacks ("
                  << rec.currents.size() << ")\n";
        return false;
    }
    const double final_i = rec.currents.back();
    if (std::fabs(final_i - (-0.003)) > 1e-6) {
        std::cerr << "FAIL [m=2,c=2,a=3 interactive]: Interactive trace value mismatch: got "
                  << final_i << " A expected -0.003 A\n";
        return false;
    }
    return true;
}

} // namespace

int sc_main(int, char*[]) {
    // Shared DE driver
    sc_core::sc_signal<double> sig_de_tdf_in("sig_de_tdf_in");
    sc_core::sc_signal<double> sig_de_tdf_out("sig_de_tdf_out");
    sc_core::sc_signal<double> sig_de_lsf_in("sig_de_lsf_in");
    sc_core::sc_signal<double> sig_de_lsf_out("sig_de_lsf_out");
    sc_core::sc_signal<double> sig_de_eln_in("sig_de_eln_in");
    sc_core::sc_signal<double> sig_de_eln_out("sig_de_eln_out");
    sc_core::sc_signal<bool> sig_de_flag("sig_de_flag");

    DeTraceDriver de_drv("de_drv");
    de_drv.out_tdf(sig_de_tdf_in);
    de_drv.out_lsf(sig_de_lsf_in);
    de_drv.out_eln(sig_de_eln_in);
    de_drv.out_flag(sig_de_flag);

    // 1. m=0, c=1: TDF <-> DE
    TdfDeTraceBridge tdf_de("tdf_de");
    tdf_de.de_in(sig_de_tdf_in);
    tdf_de.de_out(sig_de_tdf_out);

    // 2. m=1, c=1: LSF <-> DE
    sca_lsf::sca_signal lsf_de_sig("lsf_de_sig");
    sca_lsf::sca_de::sca_source lsf_de_src("lsf_de_src", 2.0);
    sca_lsf::sca_de::sca_sink lsf_de_snk("lsf_de_snk", 0.5);
    lsf_de_src.set_timestep(20.0, sc_core::SC_US);
    lsf_de_src.inp(sig_de_lsf_in);
    lsf_de_src.y(lsf_de_sig);
    lsf_de_snk.x(lsf_de_sig);
    lsf_de_snk.outp(sig_de_lsf_out);

    // 3 & 5. TDF source/sink for LSF <-> TDF and ELN <-> TDF
    sca_tdf::sca_signal<double> tdf_lsf_in("tdf_lsf_in");
    sca_tdf::sca_signal<double> tdf_lsf_out("tdf_lsf_out");
    sca_tdf::sca_signal<double> tdf_eln_in("tdf_eln_in");
    sca_tdf::sca_signal<double> tdf_eln_out("tdf_eln_out");

    TdfCrossTraceSource tdf_src("tdf_src");
    tdf_src.out_lsf(tdf_lsf_in);
    tdf_src.out_eln(tdf_eln_in);

    // 3. m=1, c=2: LSF <-> TDF
    sca_lsf::sca_signal lsf_tdf_sig("lsf_tdf_sig");
    sca_lsf::sca_tdf::sca_source lsf_tdf_src("lsf_tdf_src", 3.0);
    sca_lsf::sca_tdf::sca_sink lsf_tdf_snk("lsf_tdf_snk", 0.5);
    lsf_tdf_src.inp(tdf_lsf_in);
    lsf_tdf_src.y(lsf_tdf_sig);
    lsf_tdf_snk.x(lsf_tdf_sig);
    lsf_tdf_snk.outp(tdf_lsf_out);

    // 4. m=2, c=1: ELN <-> DE
    sca_eln::sca_node eln_de_n1("eln_de_n1");
    sca_eln::sca_node eln_de_n2("eln_de_n2");
    sca_eln::sca_node_ref gnd_de("gnd_de");
    sca_eln::sca_de::sca_vsource eln_de_vsrc("eln_de_vsrc", 2.0);
    sca_eln::sca_r eln_de_r1("eln_de_r1", 1000.0);
    sca_eln::sca_r eln_de_r2("eln_de_r2", 1000.0);
    sca_eln::sca_de::sca_vsink eln_de_vsnk("eln_de_vsnk", 1.0);
    eln_de_vsrc.set_timestep(20.0, sc_core::SC_US);
    eln_de_vsrc.inp(sig_de_eln_in);
    eln_de_vsrc.p(eln_de_n1);
    eln_de_vsrc.n(gnd_de);
    eln_de_r1.p(eln_de_n1);
    eln_de_r1.n(eln_de_n2);
    eln_de_r2.p(eln_de_n2);
    eln_de_r2.n(gnd_de);
    eln_de_vsnk.p(eln_de_n2);
    eln_de_vsnk.n(gnd_de);
    eln_de_vsnk.outp(sig_de_eln_out);

    // 5. m=2, c=2: ELN <-> TDF
    sca_eln::sca_node eln_tdf_n1("eln_tdf_n1");
    sca_eln::sca_node eln_tdf_n2("eln_tdf_n2");
    sca_eln::sca_node_ref gnd_tdf("gnd_tdf");
    sca_eln::sca_tdf::sca_vsource eln_tdf_vsrc("eln_tdf_vsrc", 2.0);
    sca_eln::sca_r eln_tdf_r1("eln_tdf_r1", 1000.0);
    sca_eln::sca_r eln_tdf_r2("eln_tdf_r2", 1000.0);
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

    TdfCrossTraceSink tdf_snk("tdf_snk");
    tdf_snk.in_lsf(tdf_lsf_out);
    tdf_snk.in_eln(tdf_eln_out);

    // Interactive trace registration on sca_eln::sca_tdf::sca_vsource
    InteractiveCurrentRecorder interactive_rec;
    interactive_rec.src = &eln_tdf_vsrc;
    eln_tdf_vsrc.register_trace_callback(&InteractiveCurrentRecorder::callback, &interactive_rec);

    // VCD trace covering all 5 converter corners + DE boolean signal
    const std::string vcd_base = "ams_converter_trace";
    const std::string vcd_path = vcd_base + ".vcd";
    sca_util::sca_trace_file* tf_vcd = sca_util::sca_create_vcd_trace_file(vcd_base.c_str());
    sca_util::sca_trace(tf_vcd, sig_de_flag, "de_flag");
    sca_util::sca_trace(tf_vcd, tdf_de.de_in, "tdf_de_in");
    sca_util::sca_trace(tf_vcd, tdf_de.de_out, "tdf_de_out");
    sca_util::sca_trace(tf_vcd, lsf_de_sig, "lsf_de_sig");
    sca_util::sca_trace(tf_vcd, sig_de_lsf_out, "lsf_de_out");
    sca_util::sca_trace(tf_vcd, lsf_tdf_sig, "lsf_tdf_sig");
    sca_util::sca_trace(tf_vcd, tdf_lsf_out, "lsf_tdf_out");
    sca_util::sca_trace(tf_vcd, eln_de_n2, "eln_de_node");
    sca_util::sca_trace(tf_vcd, sig_de_eln_out, "eln_de_out");
    sca_util::sca_trace(tf_vcd, eln_tdf_n2, "eln_tdf_node");
    sca_util::sca_trace(tf_vcd, tdf_eln_out, "eln_tdf_out");
    sca_util::sca_trace(tf_vcd, eln_tdf_vsrc, "eln_tdf_isrc");

    // Tabular trace covering all 5 converter corners (11 columns)
    const std::string tab_path = "ams_converter_trace.dat";
    sca_util::sca_trace_file* tf_tab = sca_util::sca_create_tabular_trace_file(tab_path.c_str());
    sca_util::sca_trace(tf_tab, tdf_de.de_in, "tdf_de_in");
    sca_util::sca_trace(tf_tab, tdf_de.de_out, "tdf_de_out");
    sca_util::sca_trace(tf_tab, lsf_de_sig, "lsf_de_sig");
    sca_util::sca_trace(tf_tab, sig_de_lsf_out, "lsf_de_out");
    sca_util::sca_trace(tf_tab, lsf_tdf_sig, "lsf_tdf_sig");
    sca_util::sca_trace(tf_tab, tdf_lsf_out, "lsf_tdf_out");
    sca_util::sca_trace(tf_tab, eln_de_n2, "eln_de_node");
    sca_util::sca_trace(tf_tab, sig_de_eln_out, "eln_de_out");
    sca_util::sca_trace(tf_tab, eln_tdf_n2, "eln_tdf_node");
    sca_util::sca_trace(tf_tab, tdf_eln_out, "eln_tdf_out");
    sca_util::sca_trace(tf_tab, eln_tdf_vsrc, "eln_tdf_isrc");

    sc_core::sc_start(500.0, sc_core::SC_US);

    sca_util::sca_close_vcd_trace_file(tf_vcd);
    sca_util::sca_close_tabular_trace_file(tf_tab);

    bool ok = true;
    ok &= verify_vcd_trace(vcd_path);
    ok &= verify_tabular_trace(tab_path);
    ok &= verify_interactive_trace(interactive_rec);

    if (ok) {
        std::cout << "PASS: ams_converter_tracing (VCD + Tabular + Interactive trace verified across "
                     "TDF<->DE, LSF<->DE, LSF<->TDF, ELN<->DE, ELN<->TDF)\n";
    }
    return ok ? EXIT_SUCCESS : EXIT_FAILURE;
}
