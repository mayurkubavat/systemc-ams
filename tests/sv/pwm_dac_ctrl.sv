// IEEE 1666.1 AMS1666_1-09 mixed-signal co-simulation RTL controller.
// Drives:
//   1. Fixed-duty PWM output (`pwm_out`) into ELN RC LPF and LSF CT LPF,
//      counting closed-loop comparator assertions (`cmp_eln_high`, `cmp_lsf_high`).
//   2. Closed-loop adaptive PWM regulator (`reg_pwm_out`, `reg_duty`) using
//      comparator feedback (`cmp_reg_high`) from an ELN RC plant.
//   3. Closed-loop 8-bit DAC/ADC tracking controller (`dac_code` <- `adc_code`)
//      coupled to a TDF DAC + continuous-time plant + ADC loop.

module pwm_dac_ctrl (
    input  logic        clk,
    input  logic        rst_n,
    input  logic [3:0]  target_duty,
    input  logic        cmp_eln_high,
    input  logic        cmp_lsf_high,
    input  logic        cmp_reg_high,
    input  logic [7:0]  target_adc,
    input  logic [7:0]  adc_code,
    output logic        pwm_out,
    output logic        reg_pwm_out,
    output logic [3:0]  reg_duty,
    output logic [7:0]  dac_code,
    output logic [15:0] eln_high_cnt,
    output logic [15:0] lsf_high_cnt
);
    logic [3:0] pwm_cnt;
    logic [2:0] dac_div;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pwm_cnt      <= 4'd0;
            dac_div      <= 3'd0;
            reg_duty     <= 4'd2;   // start well below 50% to prove closed-loop convergence
            dac_code     <= 8'd16;  // start well below target_adc to prove closed-loop tracking
            eln_high_cnt <= 16'd0;
            lsf_high_cnt <= 16'd0;
        end else begin
            pwm_cnt <= pwm_cnt + 4'd1;
            dac_div <= dac_div + 3'd1;

            if (cmp_eln_high && (eln_high_cnt != 16'hFFFF)) begin
                eln_high_cnt <= eln_high_cnt + 16'd1;
            end
            if (cmp_lsf_high && (lsf_high_cnt != 16'hFFFF)) begin
                lsf_high_cnt <= lsf_high_cnt + 16'd1;
            end

            // Closed-loop 1-bit comparator PWM regulator update once per 16-cycle PWM frame
            if (pwm_cnt == 4'd15) begin
                if (!cmp_reg_high && (reg_duty < 4'd15)) begin
                    reg_duty <= reg_duty + 4'd1;
                end else if (cmp_reg_high && (reg_duty > 4'd0)) begin
                    reg_duty <= reg_duty - 4'd1;
                end
            end

            // Closed-loop DAC/ADC tracking update every 8 clock cycles (8 us)
            if (dac_div == 3'd7) begin
                if ((adc_code < target_adc) && (dac_code < 8'd255)) begin
                    dac_code <= dac_code + 8'd1;
                end else if ((adc_code > target_adc) && (dac_code > 8'd0)) begin
                    dac_code <= dac_code - 8'd1;
                end
            end
        end
    end

    assign pwm_out     = (pwm_cnt < target_duty);
    assign reg_pwm_out = (pwm_cnt < reg_duty);

endmodule
