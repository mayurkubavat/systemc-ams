// IEEE 1666.1 conformance test: Dynamic TDF Timestep & CT/DT Solver Cuts (a = 2)
// Covers M9 corners:
//   1. m=0 (tdf), c=0 (native), a=2:
//      accept_attribute_changes(), does_attribute_changes(), set_max_timestep(),
//      change_attributes(), request_next_activation(dt) dynamically switching TDF timestep.
//   2. m=0 (tdf), c=1 (de_sc), a=2:
//      Event-triggered dynamic TDF activation via request_next_activation(sc_event)
//      and DE <-> TDF response handshake.
//   3. m=1 (lsf), c=2 (tdf_cross), a=2:
//      Dynamic TDF cluster coupled to LSF continuous-time 1st-order ODE via
//      sca_lsf::sca_tdf::sca_source / sca_sink across dynamic TDF timestep changes.
//   4. m=2 (eln), c=0 (native), a=2:
//      Native ELN piecewise-constant voltage-controlled resistor (sca_eln::sca_vcr)
//      triggering native CT equation-system re-factorization at voltage threshold.
//   5. m=2 (eln), c=1 (de_sc), a=2:
//      Switched ELN RC network using sca_eln::sca_de::sca_rswitch controlled from DE.
//   6. m=2 (eln), c=2 (tdf_cross), a=2:
//      Switched ELN RC network using sca_eln::sca_tdf::sca_rswitch driven by a
//      dynamic TDF controller performing both switch transitions and timestep cuts.

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <vector>

#include <systemc-ams>

namespace {

struct TimeVal {
    double t_s;
    double val;
};

// ---------------------------------------------------------------------------
// 1. Native Dynamic TDF (m=0, c=0, a=2)
// ---------------------------------------------------------------------------
SCA_TDF_MODULE(DynamicTdfProducer) {
    sca_tdf::sca_out<double> out;

    std::vector<TimeVal> samples;
    std::vector<double> last_timesteps_us;
    bool saw_dynamic = false;
    bool saw_attr_allowed = false;
    bool saw_timestep_changed = false;

    SCA_CTOR(DynamicTdfProducer) : out("out") {}

    void set_attributes() override {
        set_timestep(100.0, sc_core::SC_US);
        set_max_timestep(200.0, sc_core::SC_US);
        does_attribute_changes();
    }

    void change_attributes() override {
        const double t_us = get_time().to_seconds() * 1e6;
        // Phase A [0, 300 us): coarse 100 us
        // Phase B [300, 500 us): fine 25 us
        // Phase C [500, 900 us]: coarse 100 us
        if (t_us >= 299.5 && t_us < 499.5) {
            request_next_activation(25.0, sc_core::SC_US);
        } else {
            request_next_activation(100.0, sc_core::SC_US);
        }
    }

    void processing() override {
        if (is_dynamic()) saw_dynamic = true;
        if (are_attribute_changes_allowed()) saw_attr_allowed = true;
        if (is_timestep_changed()) saw_timestep_changed = true;

        const double t_s = get_time().to_seconds();
        const double v = 10.0 * t_s * 1e3; // 10 V/ms ramp
        out.write(v);
        samples.push_back({t_s, v});
        last_timesteps_us.push_back(get_last_timestep().to_seconds() * 1e6);
    }
};

SCA_TDF_MODULE(DynamicTdfConsumer) {
    sca_tdf::sca_in<double> in;

    std::vector<TimeVal> samples;

    SCA_CTOR(DynamicTdfConsumer) : in("in") {}

    void set_attributes() override {
        accept_attribute_changes();
    }

    void processing() override {
        samples.push_back({get_time().to_seconds(), in.read()});
    }
};

// ---------------------------------------------------------------------------
// 2. DE Event-Triggered Dynamic TDF (m=0, c=1, a=2)
// ---------------------------------------------------------------------------
SC_MODULE(DeEventGenerator) {
    sc_core::sc_out<double> stimulus;
    sc_core::sc_in<double> response;
    sc_core::sc_event trigger_ev;

    std::vector<TimeVal> de_observed;

    SC_CTOR(DeEventGenerator) : stimulus("stimulus"), response("response") {
        SC_THREAD(drive_events);
        SC_METHOD(on_response);
        sensitive << response;
        dont_initialize();
    }

    void drive_events() {
        stimulus.write(1.0);
        // Fire irregular DE events at 37 us, 123 us, 289 us, 411 us.
        const std::vector<std::pair<double, double>> schedule_us = {
            {37.0, 2.0},
            {123.0, 3.5},
            {289.0, -1.5},
            {411.0, 5.0},
        };
        double cur_us = 0.0;
        for (const auto& item : schedule_us) {
            wait(item.first - cur_us, sc_core::SC_US);
            cur_us = item.first;
            stimulus.write(item.second);
            // Notify after signal update delta so TDF reads the new DE value
            trigger_ev.notify(sc_core::SC_ZERO_TIME);
        }
    }

    void on_response() {
        de_observed.push_back({sc_core::sc_time_stamp().to_seconds(), response.read()});
    }
};

SCA_TDF_MODULE(EventTriggeredTdfModule) {
    sca_tdf::sca_de::sca_in<double> de_in;
    sca_tdf::sca_de::sca_out<double> de_out;

    const sc_core::sc_event* ev_ptr = nullptr;
    std::vector<TimeVal> activations;

    SCA_CTOR(EventTriggeredTdfModule) : de_in("de_in"), de_out("de_out") {}

    void set_attributes() override {
        set_max_timestep(250.0, sc_core::SC_US);
        does_attribute_changes();
    }

    void change_attributes() override {
        if (ev_ptr != nullptr) {
            // Wake on DE event OR 200 us timeout fallback
            request_next_activation(200.0, sc_core::SC_US, *ev_ptr);
        }
    }

    void processing() override {
        const double x = de_in.read();
        const double y = 3.0 * x + 1.0;
        de_out.write(y);
        activations.push_back({get_time().to_seconds(), y});
    }
};

// ---------------------------------------------------------------------------
// 3. Dynamic TDF <-> LSF Continuous-Time Solver (m=1, c=2, a=2)
// ---------------------------------------------------------------------------
constexpr double kLsfTau = 500.0e-6; // 500 us
constexpr double kLsfV0 = 4.0;

SCA_TDF_MODULE(DynamicLsfDriver) {
    sca_tdf::sca_out<double> out;
    std::vector<double> timestamps_us;

    SCA_CTOR(DynamicLsfDriver) : out("out") {}

    void set_attributes() override {
        set_timestep(10.0, sc_core::SC_US);
        set_max_timestep(50.0, sc_core::SC_US);
        does_attribute_changes();
    }

    void change_attributes() override {
        const double t_us = get_time().to_seconds() * 1e6;
        // Dynamically switch solver step: 10 us -> 40 us -> 10 us
        if (t_us >= 299.5 && t_us < 779.5) {
            request_next_activation(40.0, sc_core::SC_US);
        } else {
            request_next_activation(10.0, sc_core::SC_US);
        }
    }

    void processing() override {
        out.write(kLsfV0);
        timestamps_us.push_back(get_time().to_seconds() * 1e6);
    }
};

SCA_TDF_MODULE(DynamicLsfRecorder) {
    sca_tdf::sca_in<double> in;
    std::vector<TimeVal> samples;

    SCA_CTOR(DynamicLsfRecorder) : in("in") {}

    void set_attributes() override {
        accept_attribute_changes();
    }

    void processing() override {
        samples.push_back({get_time().to_seconds(), in.read()});
    }
};

// ---------------------------------------------------------------------------
// 4. Native ELN PWC Voltage-Controlled Resistor (m=2, c=0, a=2)
// ---------------------------------------------------------------------------
// Voltage divider: V_supply = 10 V -> R_top = 1 kOhm -> n_vcr -> sca_vcr -> gnd
// Control voltage V_ctrl(t) = 2.0 * sin(2*pi*500*t) (crosses 1.0 V at t = 166.7 us,
// drops below 1.0 V at t = 833.3 us).
// PWC table: for V_ctrl < 1.0 V => R_vcr = 9 kOhm (V_out = 9.0 V)
//            for V_ctrl >= 1.0 V => R_vcr = 1 kOhm (V_out = 5.0 V)
SCA_TDF_MODULE(ElnVcrObserver) {
    sca_tdf::sca_in<double> in_vctrl;
    sca_tdf::sca_in<double> in_vout;
    std::vector<std::pair<double, double>> vctrl_vout;

    SCA_CTOR(ElnVcrObserver) : in_vctrl("in_vctrl"), in_vout("in_vout") {}

    void set_attributes() override {
        set_timestep(10.0, sc_core::SC_US);
    }

    void processing() override {
        vctrl_vout.push_back({in_vctrl.read(), in_vout.read()});
    }
};

// ---------------------------------------------------------------------------
// 5. Switched ELN via DE rswitch (m=2, c=1, a=2)
// ---------------------------------------------------------------------------
// Circuit: V_src = 5.0 V -> R_chg = 1 kOhm -> n_cap (C = 200 nF, tau_chg = 200 us)
//          n_cap -> sca_eln::sca_de::sca_rswitch (ron = 250 Ohm, roff = 1e9 Ohm) -> gnd
// When switch OFF (t in [0, 500 us)): charges toward 5.0 V (tau = 200 us).
// When switch ON  (t in [500 us, 1000 us]): Thevenin V_th = 5.0 * 250 / 1250 = 1.0 V,
// R_th = 200 Ohm, tau_dis = 40 us -> decays quickly to 1.0 V!
SC_MODULE(DeSwitchController) {
    sc_core::sc_out<bool> sw_ctrl;
    sc_core::sc_in<double> cap_v;
    std::vector<TimeVal> samples;

    SC_CTOR(DeSwitchController) : sw_ctrl("sw_ctrl"), cap_v("cap_v") {
        SC_THREAD(run_ctrl);
        SC_METHOD(sample_cap);
        sensitive << cap_v;
        dont_initialize();
    }

    void run_ctrl() {
        sw_ctrl.write(false); // switch open
        wait(500.0, sc_core::SC_US);
        sw_ctrl.write(true);  // close switch -> equation re-factorization
        wait(400.0, sc_core::SC_US);
        sw_ctrl.write(false); // reopen switch
    }

    void sample_cap() {
        samples.push_back({sc_core::sc_time_stamp().to_seconds(), cap_v.read()});
    }
};

// ---------------------------------------------------------------------------
// 6. Switched ELN via Dynamic TDF rswitch (m=2, c=2, a=2)
// ---------------------------------------------------------------------------
// Dynamic TDF controller switches sca_eln::sca_tdf::sca_rswitch AND cuts TDF timestep
// from 50 us down to 10 us across the switching transient.
// Circuit: V_src = 6.0 V -> R_s = 1 kOhm -> n_sw_out -> rswitch(ron=500 Ohm, roff=1e9) -> gnd
//          with parallel C = 100 nF on n_sw_out.
// Switch OFF: V_steady = 6.0 V (tau = 100 us).
// Switch ON:  V_steady = 6.0 * (500 / 1500) = 2.0 V (R_th = 333.33 Ohm, tau = 33.33 us).
SCA_TDF_MODULE(DynamicTdfSwitchDriver) {
    sca_tdf::sca_out<bool> sw_ctrl;
    std::vector<std::pair<double, bool>> events;

    SCA_CTOR(DynamicTdfSwitchDriver) : sw_ctrl("sw_ctrl") {}

    void set_attributes() override {
        set_timestep(50.0, sc_core::SC_US);
        set_max_timestep(50.0, sc_core::SC_US);
        does_attribute_changes();
    }

    void change_attributes() override {
        const double t_us = get_time().to_seconds() * 1e6;
        // Fine 10 us step around the 500 us switch closure [450 us, 700 us)
        if (t_us >= 449.5 && t_us < 699.5) {
            request_next_activation(10.0, sc_core::SC_US);
        } else {
            request_next_activation(50.0, sc_core::SC_US);
        }
    }

    void processing() override {
        const double t_us = get_time().to_seconds() * 1e6;
        const bool closed = (t_us >= 499.5);
        sw_ctrl.write(closed);
        events.push_back({t_us, closed});
    }
};

SCA_TDF_MODULE(DynamicElnSwitchRecorder) {
    sca_tdf::sca_in<double> in_v;
    std::vector<TimeVal> samples;

    SCA_CTOR(DynamicElnSwitchRecorder) : in_v("in_v") {}

    void set_attributes() override {
        accept_attribute_changes();
    }

    void processing() override {
        samples.push_back({get_time().to_seconds(), in_v.read()});
    }
};

// ---------------------------------------------------------------------------
// Verification checks
// ---------------------------------------------------------------------------
bool verify_native_dynamic_tdf(const DynamicTdfProducer& prod,
                               const DynamicTdfConsumer& cons) {
    if (!prod.saw_dynamic || !prod.saw_attr_allowed || !prod.saw_timestep_changed) {
        std::cerr << "FAIL [m=0,c=0,a=2]: Dynamic TDF query flags not all true (dyn="
                  << prod.saw_dynamic << ", allowed=" << prod.saw_attr_allowed
                  << ", changed=" << prod.saw_timestep_changed << ")\n";
        return false;
    }

    // Expected timestamps (us):
    // 0, 100, 200, 300, 325, 350, 375, 400, 425, 450, 475, 500, 600, 700, 800, 900
    const std::vector<double> expected_us = {
        0.0, 100.0, 200.0, 300.0,
        325.0, 350.0, 375.0, 400.0, 425.0, 450.0, 475.0, 500.0,
        600.0, 700.0, 800.0, 900.0
    };
    if (cons.samples.size() < expected_us.size()) {
        std::cerr << "FAIL [m=0,c=0,a=2]: Too few consumer samples: " << cons.samples.size() << "\n";
        return false;
    }
    for (std::size_t i = 0; i < expected_us.size(); ++i) {
        const double got_us = cons.samples[i].t_s * 1e6;
        const double expected_v = 10.0 * (expected_us[i] * 1e-3);
        if (std::fabs(got_us - expected_us[i]) > 1e-6 ||
            std::fabs(cons.samples[i].val - expected_v) > 1e-9) {
            std::cerr << "FAIL [m=0,c=0,a=2]: Sample " << i << " mismatch: got (t=" << got_us
                      << " us, v=" << cons.samples[i].val << ") expected (t=" << expected_us[i]
                      << " us, v=" << expected_v << ")\n";
            return false;
        }
    }
    return true;
}

bool verify_de_event_dynamic_tdf(const EventTriggeredTdfModule& mod,
                                 const DeEventGenerator& gen) {
    // Expected event activations at 37, 123, 289, 411 us with y = 3*x + 1
    const std::vector<std::pair<double, double>> expected_events = {
        {37.0,  3.0 * 2.0 + 1.0},
        {123.0, 3.0 * 3.5 + 1.0},
        {289.0, 3.0 * (-1.5) + 1.0},
        {411.0, 3.0 * 5.0 + 1.0},
    };
    for (const auto& exp : expected_events) {
        bool found_tdf = false;
        for (const auto& act : mod.activations) {
            if (std::fabs(act.t_s * 1e6 - exp.first) < 1e-6 &&
                std::fabs(act.val - exp.second) < 1e-9) {
                found_tdf = true;
                break;
            }
        }
        if (!found_tdf) {
            std::cerr << "FAIL [m=0,c=1,a=2]: Missing event-triggered TDF activation at t="
                      << exp.first << " us (expected y=" << exp.second << ")\n";
            for (const auto& act : mod.activations) {
                std::cerr << "   observed: t=" << act.t_s * 1e6 << " us, y=" << act.val << "\n";
            }
            return false;
        }
    }
    // Also check timeout fallback occurred after 411 us (e.g., at 611 us)
    bool found_timeout = false;
    for (const auto& act : mod.activations) {
        if (std::fabs(act.t_s * 1e6 - 611.0) < 1e-6) {
            found_timeout = true;
            break;
        }
    }
    if (!found_timeout) {
        std::cerr << "FAIL [m=0,c=1,a=2]: Missing timeout fallback activation at t=611 us\n";
        return false;
    }
    if (gen.de_observed.size() < 4) {
        std::cerr << "FAIL [m=0,c=1,a=2]: DE monitor saw too few updates: "
                  << gen.de_observed.size() << "\n";
        return false;
    }
    return true;
}

bool verify_dynamic_tdf_lsf(const DynamicLsfDriver& drv,
                            const DynamicLsfRecorder& rec) {
    bool saw_10us = false;
    bool saw_40us = false;
    for (std::size_t i = 1; i < drv.timestamps_us.size(); ++i) {
        double dt = drv.timestamps_us[i] - drv.timestamps_us[i - 1];
        if (std::fabs(dt - 10.0) < 1e-6) saw_10us = true;
        if (std::fabs(dt - 40.0) < 1e-6) saw_40us = true;
    }
    if (!saw_10us || !saw_40us) {
        std::cerr << "FAIL [m=1,c=2,a=2]: LSF-coupled TDF did not switch between 10 us and 40 us\n";
        return false;
    }

    double max_err = 0.0;
    for (const auto& s : rec.samples) {
        const double expected = kLsfV0 * (1.0 - std::exp(-s.t_s / kLsfTau));
        const double err = std::fabs(s.val - expected);
        if (err > max_err) max_err = err;
        // Tolerance accounts for trapezoidal/Euler step transition at dt=40us vs tau=500us
        if (err > 0.08) {
            std::cerr << "FAIL [m=1,c=2,a=2]: Dynamic TDF-LSF ODE error at t=" << s.t_s
                      << "s: got " << s.val << " expected " << expected << " err=" << err << "\n";
            return false;
        }
    }
    return true;
}

bool verify_native_eln_vcr(const ElnVcrObserver& obs) {
    int low_ctrl_count = 0;
    int high_ctrl_count = 0;
    for (const auto& p : obs.vctrl_vout) {
        const double vctrl = p.first;
        const double vout = p.second;
        // Skip samples right near threshold 1.0 V (within 0.05 V) to avoid edge sample ambiguity
        if (vctrl < 0.95) {
            ++low_ctrl_count;
            if (std::fabs(vout - 9.0) > 1e-3) {
                std::cerr << "FAIL [m=2,c=0,a=2]: sca_vcr high-R state mismatch: vctrl="
                          << vctrl << " got vout=" << vout << " expected 9.0\n";
                return false;
            }
        } else if (vctrl > 1.05) {
            ++high_ctrl_count;
            if (std::fabs(vout - 5.0) > 1e-3) {
                std::cerr << "FAIL [m=2,c=0,a=2]: sca_vcr low-R state mismatch: vctrl="
                          << vctrl << " got vout=" << vout << " expected 5.0\n";
                return false;
            }
        }
    }
    if (low_ctrl_count < 10 || high_ctrl_count < 10) {
        std::cerr << "FAIL [m=2,c=0,a=2]: sca_vcr did not visit both PWC regions (low="
                  << low_ctrl_count << ", high=" << high_ctrl_count << ")\n";
        return false;
    }
    return true;
}

bool verify_eln_de_rswitch(const DeSwitchController& ctrl) {
    // Check voltage just before switch closes (~490 us): V ~ 5*(1 - exp(-490/200)) = 4.568 V
    // Check voltage after switch closed for > 8*tau_dis (~880 us): V ~ 1.0 V
    double v_before_sw = -1.0;
    double v_after_sw = -1.0;
    for (const auto& s : ctrl.samples) {
        const double t_us = s.t_s * 1e6;
        if (t_us >= 485.0 && t_us <= 495.0) v_before_sw = s.val;
        if (t_us >= 875.0 && t_us <= 885.0) v_after_sw = s.val;
    }
    const double exp_before = 5.0 * (1.0 - std::exp(-490.0 / 200.0));
    if (v_before_sw < 0.0 || std::fabs(v_before_sw - exp_before) > 0.15) {
        std::cerr << "FAIL [m=2,c=1,a=2]: ELN DE rswitch pre-switch charge mismatch: got "
                  << v_before_sw << " expected ~" << exp_before << "\n";
        return false;
    }
    if (v_after_sw < 0.0 || std::fabs(v_after_sw - 1.0) > 0.03) {
        std::cerr << "FAIL [m=2,c=1,a=2]: ELN DE rswitch post-switch discharge mismatch: got "
                  << v_after_sw << " expected ~1.0 V\n";
        return false;
    }
    return true;
}

bool verify_eln_tdf_rswitch_dynamic(const DynamicTdfSwitchDriver& drv,
                                    const DynamicElnSwitchRecorder& rec) {
    bool saw_50us = false;
    bool saw_10us = false;
    for (std::size_t i = 1; i < drv.events.size(); ++i) {
        double dt = drv.events[i].first - drv.events[i - 1].first;
        if (std::fabs(dt - 50.0) < 1e-6) saw_50us = true;
        if (std::fabs(dt - 10.0) < 1e-6) saw_10us = true;
    }
    if (!saw_50us || !saw_10us) {
        std::cerr << "FAIL [m=2,c=2,a=2]: TDF-rswitch controller did not cut timestep 50us -> 10us\n";
        return false;
    }

    double v_before_sw = -1.0;
    double v_after_sw = -1.0;
    for (const auto& s : rec.samples) {
        const double t_us = s.t_s * 1e6;
        if (std::fabs(t_us - 490.0) < 1.0) v_before_sw = s.val;
        if (std::fabs(t_us - 900.0) < 1.0) v_after_sw = s.val;
    }
    const double exp_before = 6.0 * (1.0 - std::exp(-490.0 / 100.0));
    if (v_before_sw < 0.0 || std::fabs(v_before_sw - exp_before) > 0.15) {
        std::cerr << "FAIL [m=2,c=2,a=2]: ELN TDF rswitch pre-switch mismatch: got "
                  << v_before_sw << " expected ~" << exp_before << "\n";
        return false;
    }
    if (v_after_sw < 0.0 || std::fabs(v_after_sw - 2.0) > 0.03) {
        std::cerr << "FAIL [m=2,c=2,a=2]: ELN TDF rswitch post-switch mismatch: got "
                  << v_after_sw << " expected ~2.0 V\n";
        return false;
    }
    return true;
}

} // namespace

int sc_main(int, char*[]) {
    // 1. Native Dynamic TDF (m=0, c=0, a=2)
    sca_tdf::sca_signal<double> sig_dtdf("sig_dtdf");
    DynamicTdfProducer dtdf_prod("dtdf_prod");
    DynamicTdfConsumer dtdf_cons("dtdf_cons");
    dtdf_prod.out(sig_dtdf);
    dtdf_cons.in(sig_dtdf);

    // 2. DE Event-Triggered Dynamic TDF (m=0, c=1, a=2)
    sc_core::sc_signal<double> sig_de_stim("sig_de_stim");
    sc_core::sc_signal<double> sig_de_resp("sig_de_resp");
    DeEventGenerator de_gen("de_gen");
    de_gen.stimulus(sig_de_stim);
    de_gen.response(sig_de_resp);

    EventTriggeredTdfModule ev_tdf("ev_tdf");
    ev_tdf.ev_ptr = &de_gen.trigger_ev;
    ev_tdf.de_in(sig_de_stim);
    ev_tdf.de_out(sig_de_resp);

    // 3. Dynamic TDF <-> LSF CT Solver (m=1, c=2, a=2)
    sca_tdf::sca_signal<double> sig_lsf_u_tdf("sig_lsf_u_tdf");
    sca_tdf::sca_signal<double> sig_lsf_y_tdf("sig_lsf_y_tdf");
    sca_lsf::sca_signal lsf_u("lsf_u");
    sca_lsf::sca_signal lsf_err("lsf_err");
    sca_lsf::sca_signal lsf_y("lsf_y");

    DynamicLsfDriver dyn_lsf_drv("dyn_lsf_drv");
    sca_lsf::sca_tdf::sca_source dyn_lsf_src("dyn_lsf_src", 1.0);
    sca_lsf::sca_add dyn_lsf_sub("dyn_lsf_sub", 1.0, -1.0);
    sca_lsf::sca_integ dyn_lsf_integ("dyn_lsf_integ", 1.0 / kLsfTau, 0.0);
    sca_lsf::sca_tdf::sca_sink dyn_lsf_snk("dyn_lsf_snk", 1.0);
    DynamicLsfRecorder dyn_lsf_rec("dyn_lsf_rec");

    dyn_lsf_drv.out(sig_lsf_u_tdf);
    dyn_lsf_src.inp(sig_lsf_u_tdf);
    dyn_lsf_src.y(lsf_u);
    dyn_lsf_sub.x1(lsf_u);
    dyn_lsf_sub.x2(lsf_y);
    dyn_lsf_sub.y(lsf_err);
    dyn_lsf_integ.x(lsf_err);
    dyn_lsf_integ.y(lsf_y);
    dyn_lsf_snk.x(lsf_y);
    dyn_lsf_snk.outp(sig_lsf_y_tdf);
    dyn_lsf_rec.in(sig_lsf_y_tdf);

    // 4. Native ELN PWC sca_vcr (m=2, c=0, a=2)
    sca_eln::sca_node n_vcr_sup("n_vcr_sup");
    sca_eln::sca_node n_vcr_out("n_vcr_out");
    sca_eln::sca_node n_vcr_ctrl("n_vcr_ctrl");
    sca_eln::sca_node_ref gnd_vcr("gnd_vcr");

    sca_eln::sca_vsource vcr_sup("vcr_sup", 10.0, 10.0);
    sca_eln::sca_vsource vcr_ctrl_src("vcr_ctrl_src", 0.0, 0.0, 2.0, 500.0);
    sca_eln::sca_r vcr_rtop("vcr_rtop", 1000.0);
    sca_util::sca_vector<std::pair<double, double>> pwc_table;
    pwc_table.resize(2);
    pwc_table(0) = std::make_pair(-1e6, 9000.0);
    pwc_table(1) = std::make_pair(1.0,  1000.0);
    sca_eln::sca_vcr vcr_elem("vcr_elem", pwc_table);

    vcr_sup.p(n_vcr_sup);
    vcr_sup.n(gnd_vcr);
    vcr_ctrl_src.p(n_vcr_ctrl);
    vcr_ctrl_src.n(gnd_vcr);
    vcr_rtop.p(n_vcr_sup);
    vcr_rtop.n(n_vcr_out);
    vcr_elem.p(n_vcr_out);
    vcr_elem.n(gnd_vcr);
    vcr_elem.cp(n_vcr_ctrl);
    vcr_elem.cn(gnd_vcr);

    sca_tdf::sca_signal<double> sig_vcr_ctrl("sig_vcr_ctrl");
    sca_tdf::sca_signal<double> sig_vcr_out("sig_vcr_out");
    sca_eln::sca_tdf::sca_vsink vcr_probe_ctrl("vcr_probe_ctrl", 1.0);
    sca_eln::sca_tdf::sca_vsink vcr_probe_out("vcr_probe_out", 1.0);
    vcr_probe_ctrl.p(n_vcr_ctrl);
    vcr_probe_ctrl.n(gnd_vcr);
    vcr_probe_ctrl.outp(sig_vcr_ctrl);
    vcr_probe_out.p(n_vcr_out);
    vcr_probe_out.n(gnd_vcr);
    vcr_probe_out.outp(sig_vcr_out);

    ElnVcrObserver vcr_obs("vcr_obs");
    vcr_obs.in_vctrl(sig_vcr_ctrl);
    vcr_obs.in_vout(sig_vcr_out);

    // 5. Switched ELN via DE rswitch (m=2, c=1, a=2)
    sc_core::sc_signal<bool> sig_de_sw_ctrl("sig_de_sw_ctrl");
    sc_core::sc_signal<double> sig_de_sw_cap("sig_de_sw_cap");
    sca_eln::sca_node n_desw_in("n_desw_in");
    sca_eln::sca_node n_desw_cap("n_desw_cap");
    sca_eln::sca_node_ref gnd_desw("gnd_desw");

    sca_eln::sca_vsource desw_vsrc("desw_vsrc", 5.0, 5.0);
    sca_eln::sca_r desw_r("desw_r", 1000.0);
    sca_eln::sca_c desw_c("desw_c", 200.0e-9, 0.0);
    sca_eln::sca_de::sca_rswitch desw_sw("desw_sw", /*ron=*/250.0, /*roff=*/1.0e9, /*off_state=*/false);
    sca_eln::sca_de::sca_vsink desw_vsink("desw_vsink", 1.0);

    desw_vsrc.set_timestep(10.0, sc_core::SC_US);
    desw_vsrc.p(n_desw_in);
    desw_vsrc.n(gnd_desw);
    desw_r.p(n_desw_in);
    desw_r.n(n_desw_cap);
    desw_c.p(n_desw_cap);
    desw_c.n(gnd_desw);
    desw_sw.p(n_desw_cap);
    desw_sw.n(gnd_desw);
    desw_sw.ctrl(sig_de_sw_ctrl);
    desw_vsink.p(n_desw_cap);
    desw_vsink.n(gnd_desw);
    desw_vsink.outp(sig_de_sw_cap);

    DeSwitchController de_sw_ctrl("de_sw_ctrl");
    de_sw_ctrl.sw_ctrl(sig_de_sw_ctrl);
    de_sw_ctrl.cap_v(sig_de_sw_cap);

    // 6. Switched ELN via Dynamic TDF rswitch (m=2, c=2, a=2)
    sca_tdf::sca_signal<bool> sig_tdf_sw_ctrl("sig_tdf_sw_ctrl");
    sca_tdf::sca_signal<double> sig_tdf_sw_v("sig_tdf_sw_v");
    sca_eln::sca_node n_tdfsw_in("n_tdfsw_in");
    sca_eln::sca_node n_tdfsw_out("n_tdfsw_out");
    sca_eln::sca_node_ref gnd_tdfsw("gnd_tdfsw");

    sca_eln::sca_vsource tdfsw_vsrc("tdfsw_vsrc", 6.0, 6.0);
    sca_eln::sca_r tdfsw_r("tdfsw_r", 1000.0);
    sca_eln::sca_c tdfsw_c("tdfsw_c", 100.0e-9, 0.0);
    sca_eln::sca_tdf::sca_rswitch tdfsw_sw("tdfsw_sw", /*ron=*/500.0, /*roff=*/1.0e9, /*off_state=*/false);
    sca_eln::sca_tdf::sca_vsink tdfsw_vsink("tdfsw_vsink", 1.0);

    tdfsw_vsrc.p(n_tdfsw_in);
    tdfsw_vsrc.n(gnd_tdfsw);
    tdfsw_r.p(n_tdfsw_in);
    tdfsw_r.n(n_tdfsw_out);
    tdfsw_c.p(n_tdfsw_out);
    tdfsw_c.n(gnd_tdfsw);
    tdfsw_sw.p(n_tdfsw_out);
    tdfsw_sw.n(gnd_tdfsw);
    tdfsw_sw.ctrl(sig_tdf_sw_ctrl);
    tdfsw_vsink.p(n_tdfsw_out);
    tdfsw_vsink.n(gnd_tdfsw);
    tdfsw_vsink.outp(sig_tdf_sw_v);

    DynamicTdfSwitchDriver tdf_sw_drv("tdf_sw_drv");
    tdf_sw_drv.sw_ctrl(sig_tdf_sw_ctrl);
    DynamicElnSwitchRecorder tdf_sw_rec("tdf_sw_rec");
    tdf_sw_rec.in_v(sig_tdf_sw_v);

    sc_core::sc_start(1000.0, sc_core::SC_US);

    bool ok = true;
    ok &= verify_native_dynamic_tdf(dtdf_prod, dtdf_cons);
    ok &= verify_de_event_dynamic_tdf(ev_tdf, de_gen);
    ok &= verify_dynamic_tdf_lsf(dyn_lsf_drv, dyn_lsf_rec);
    ok &= verify_native_eln_vcr(vcr_obs);
    ok &= verify_eln_de_rswitch(de_sw_ctrl);
    ok &= verify_eln_tdf_rswitch_dynamic(tdf_sw_drv, tdf_sw_rec);

    if (ok) {
        std::cout << "PASS: ams_dynamic_tdf_and_cuts (native/DE dynamic TDF, TDF-LSF dynamic step, "
                     "native ELN VCR, DE/TDF ELN rswitch all verified)\n";
    }
    return ok ? EXIT_SUCCESS : EXIT_FAILURE;
}
