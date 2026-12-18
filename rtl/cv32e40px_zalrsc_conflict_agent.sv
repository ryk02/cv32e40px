/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//                                                                                                                         //
//  Author: Riccardo Giani (UniBo)                                                                                         //
//  Description: this module acts as a concurrent hart/core, generating deterministic OBI transactions in order to         //
//               simulate collisions and validate the implementation of atomic instructions in the CV32E40PX core.         //
//               This module is instanciated in the top wrapper "cv32e40px_top_zalrsc_conflicts.sv".                       //
//                                                                                                                         //
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

module conflict_agent
  import obi_pkg::*;
#(
    parameter logic [31:0]        DefaultWdata = 32'h0,
    parameter int unsigned        IdWidth      = 1,
    parameter logic [IdWidth-1:0] AgentAid     = '1
) (
    input  logic        clk_i,
    input  logic        rst_ni,

    // control and status (driven by MMIO registers in the top wrapper)
    input  logic [ 1:0] mode_i,       // 0: OFF
                                      // 1: REACTIVE (LR+SC on LR/AMO core)
                                      // 2: PREEMPT_LR (acquires LR immediately)
                                      // 3: EXEC_SC (sends SC)
    input  logic [31:0] cfg_addr_i,   // target address for modes 2 and 3
    input  logic [31:0] cfg_wdata_i,  // write data for agents's SC
    input  logic        arm_pulse_i,  // starts modes 2 and 3

    output logic        busy_o,
    output logic        sc_status_o,  // outcome of agent's last SC (0 = OK, 1 = FAIL)
    output logic [31:0] lr_rdata_o,   // read data of agent's last LR
    output logic [ 7:0] conflict_cnt_o,

    // snooping interface: targets core's data memory interface
    input  logic        snoop_req_i,
    input  logic        snoop_gnt_i,
    input  logic        snoop_we_i,
    input  logic [31:0] snoop_addr_i,
    input  logic [ 5:0] snoop_atop_i,

    // OBI Manager port towards 2-to-1 arbiter (agent's ID = '1)
    output logic               obi_req_o,
    input  logic               obi_gnt_i,
    output logic [31:0]        obi_addr_o,
    output logic               obi_we_o,
    output logic [ 3:0]        obi_be_o,
    output logic [31:0]        obi_wdata_o,
    output logic [ 5:0]        obi_atop_o,
    input  logic               obi_rvalid_i,
    input  logic [31:0]        obi_rdata_i,
    output logic [IdWidth-1:0] obi_aid_o
);

  assign obi_aid_o = AgentAid; // static

  typedef enum logic [2:0] {
    ST_IDLE,
    ST_SEND_LR,
    ST_WAIT_LR,
    ST_SEND_SC,
    ST_WAIT_SC
  } state_e;

  state_e      state_q, state_d;
  logic [31:0] target_addr_q, target_addr_d;
  logic [31:0] target_wdata_q, target_wdata_d;
  logic        do_sc_after_lr_q, do_sc_after_lr_d;
  logic        sc_status_q, sc_status_d;
  logic [31:0] lr_rdata_q, lr_rdata_d;
  logic [ 7:0] conflict_cnt_q, conflict_cnt_d;

  // detection of LR.W (ATOPLR) or Zaamo reading phase (atop[5] == 1 && !we)
  obi_atop_e snoop_atop_op;
  logic      snoop_trigger;

  assign snoop_atop_op = obi_atop_e'(snoop_atop_i);
  assign snoop_trigger = (mode_i == 2'd1) && snoop_req_i && snoop_gnt_i && !snoop_we_i &&
                         ((snoop_atop_op == ATOPLR) ||
                          (snoop_atop_op inside {AMOSWAP, AMOADD, AMOXOR, AMOAND, AMOOR,
                                                 AMOMIN, AMOMAX, AMOMINU, AMOMAXU}));

  assign busy_o         = (state_q != ST_IDLE);
  assign sc_status_o    = sc_status_q;
  assign lr_rdata_o     = lr_rdata_q;
  assign conflict_cnt_o = conflict_cnt_q;

  always_comb begin
    state_d          = state_q;
    target_addr_d    = target_addr_q;
    target_wdata_d   = target_wdata_q;
    do_sc_after_lr_d = do_sc_after_lr_q;
    sc_status_d      = sc_status_q;
    lr_rdata_d       = lr_rdata_q;
    conflict_cnt_d   = conflict_cnt_q;

    obi_req_o        = 1'b0;
    obi_addr_o       = target_addr_q;
    obi_we_o         = 1'b0;
    obi_be_o         = 4'b1111;
    obi_wdata_o      = target_wdata_q;
    obi_atop_o       = ATOPNONE;

    unique case (state_q)
      ST_IDLE: begin
        if (snoop_trigger) begin
          // catch the target address and creates reactive sequence (LR -> SC)
          target_addr_d    = snoop_addr_i;
          target_wdata_d   = (cfg_wdata_i != 32'b0) ? cfg_wdata_i : DefaultWdata;
          do_sc_after_lr_d = 1'b1;
          state_d          = ST_SEND_LR;
        end else if (arm_pulse_i && (mode_i == 2'd2)) begin
          // pre-acquisition of reservation before core (LR only)
          target_addr_d    = cfg_addr_i;
          target_wdata_d   = (cfg_wdata_i != 32'b0) ? cfg_wdata_i : DefaultWdata;
          do_sc_after_lr_d = 1'b0;
          state_d          = ST_SEND_LR;
        end else if (arm_pulse_i && (mode_i == 2'd3)) begin
          // immediate send of SC on configured address
          target_addr_d    = cfg_addr_i;
          target_wdata_d   = (cfg_wdata_i != 32'b0) ? cfg_wdata_i : DefaultWdata;
          state_d          = ST_SEND_SC;
        end
      end

      ST_SEND_LR: begin
        obi_req_o  = 1'b1;
        obi_we_o   = 1'b0;
        obi_atop_o = ATOPLR;
        if (obi_gnt_i) begin
          state_d = ST_WAIT_LR;
        end
      end

      ST_WAIT_LR: begin
        if (obi_rvalid_i) begin
          lr_rdata_d = obi_rdata_i;
          if (do_sc_after_lr_q) begin
            state_d = ST_SEND_SC;
          end else begin
            conflict_cnt_d = conflict_cnt_q + 8'd1;
            state_d        = ST_IDLE;
          end
        end
      end

      ST_SEND_SC: begin
        obi_req_o  = 1'b1;
        obi_we_o   = 1'b1;
        obi_atop_o = ATOPSC;
        if (obi_gnt_i) begin
          state_d = ST_WAIT_SC;
        end
      end

      ST_WAIT_SC: begin
        if (obi_rvalid_i) begin
          sc_status_d    = obi_rdata_i[0]; // 0 = OK, 1 = FAIL
          conflict_cnt_d = conflict_cnt_q + 8'd1;
          state_d        = ST_IDLE;
        end
      end

      default: state_d = ST_IDLE;
    endcase
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      state_q          <= ST_IDLE;
      target_addr_q    <= 32'b0;
      target_wdata_q   <= DefaultWdata;
      do_sc_after_lr_q <= 1'b0;
      sc_status_q      <= 1'b1;
      lr_rdata_q       <= 32'b0;
      conflict_cnt_q   <= 8'b0;
    end else begin
      state_q          <= state_d;
      target_addr_q    <= target_addr_d;
      target_wdata_q   <= target_wdata_d;
      do_sc_after_lr_q <= do_sc_after_lr_d;
      sc_status_q      <= sc_status_d;
      lr_rdata_q       <= lr_rdata_d;
      conflict_cnt_q   <= conflict_cnt_d;
    end
  end

endmodule
