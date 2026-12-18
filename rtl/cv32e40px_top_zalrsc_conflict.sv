// Copyright 2024 Dolphin Design
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.1
//
// Licensed under the Solderpad Hardware License v 2.1 (the "License");
// you may not use this file except in compliance with the License, or,
// at your option, the Apache License version 2.0.
// You may obtain a copy of the License at
//
// https://solderpad.org/licenses/SHL-2.1/
//
// Unless required by applicable law or agreed to in writing, any work
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

/////////////////////////////////////////////////////////////////////////////
//                                                                         //
// Contributors: Pascal Gouedo, Dolphin Design <pascal.gouedo@dolphin.fr>  //
//                                                                         //
// Description:  Top level module of CV32E40PX instantiating the Core      //
//               and an optional CVFPU with its clock gating cell.         //
//                                 +                                       //
//               obi_atop_resolver to test lr.w & sc.w                     //
//                                 +                                       //
//               conflict_agent to test transaction conflicts              //
//                                                                         //
/////////////////////////////////////////////////////////////////////////////

// ----- TIP FOR QUICK USAGE -----
// When you launch the commands < make comp ... > and < make test ... >,
// the makefiles look for the file name "cv32e40px_top.sv".
// Instead of dealing with them, it's quicker and easier to just rename this file:
// - "cv32e40px_top.sv" if you want to run any test that concerns Zalrsc extension's conflicting cases
//   (which means you need to instanciate the obi_atop_resolver and the conflict_agent);
// - "cv32e40px_top_zalrsc_conflict.sv" if you are not interested in this top wrapper.
// -------------------------------

`include "obi/typedef.svh"

module cv32e40px_top
  import cv32e40px_core_v_xif_pkg::*;
#(
    parameter COREV_X_IF = 0,
    parameter COREV_PULP = 0, // PULP ISA Extension (incl. custom CSRs and hardware loop, excl. cv.elw)
    parameter COREV_CLUSTER = 0,  // PULP Cluster interface (incl. cv.elw)
    parameter FPU = 0,  // Floating Point Unit (interfaced via APU interface)
    parameter FPU_ADDMUL_LAT = 0,  // Floating-Point ADDition/MULtiplication computing lane pipeline registers number
    parameter FPU_OTHERS_LAT = 0,  // Floating-Point COMParison/CONVersion computing lanes pipeline registers number
    parameter ZFINX = 0,  // Float-in-General Purpose registers
    parameter NUM_MHPMCOUNTERS = 1,
    parameter A_EXTENSION = 1,  // RV32A extension (AMO instructions)
    parameter int unsigned              OBI_ID_WIDTH = 5,  // more than actually needed here (only core & agent)
    parameter logic [OBI_ID_WIDTH-1:0]  AGENT_AID    = '1
) (
    // Clock and Reset
    input logic clk_i,
    input logic rst_ni,

    input logic pulp_clock_en_i,  // PULP clock enable (only used if COREV_CLUSTER = 1)
    input logic scan_cg_en_i,  // Enable all clock gates for testing

    // Core ID, Cluster ID, debug mode halt address and boot address are considered more or less static
    input logic [31:0] boot_addr_i,
    input logic [31:0] mtvec_addr_i,
    input logic [31:0] dm_halt_addr_i,
    input logic [31:0] hart_id_i,
    input logic [31:0] dm_exception_addr_i,

    // Instruction memory interface
    output logic        instr_req_o,
    input  logic        instr_gnt_i,
    input  logic        instr_rvalid_i,
    output logic [31:0] instr_addr_o,
    input  logic [31:0] instr_rdata_i,

    // Data memory interface
    output logic        data_req_o,
    input  logic        data_gnt_i,
    input  logic        data_rvalid_i,
    output logic        data_we_o,
    output logic [ 3:0] data_be_o,
    output logic [31:0] data_addr_o,
    output logic [31:0] data_wdata_o,
    input  logic [31:0] data_rdata_i,
    output logic [ 5:0] data_atop_o,
    // this top output should not be needed, put here just in case as a reminder:
    // output logic [OBI_ID_WIDTH-1:0] data_aid_o,

    // CORE-V-XIF
    // Compressed interface
    output logic x_compressed_valid_o,
    input logic x_compressed_ready_i,
    output x_compressed_req_t x_compressed_req_o,
    input x_compressed_resp_t x_compressed_resp_i,

    // Issue Interface
    output logic x_issue_valid_o,
    input logic x_issue_ready_i,
    output x_issue_req_t x_issue_req_o,
    input x_issue_resp_t x_issue_resp_i,

    // Commit Interface
    output logic x_commit_valid_o,
    output x_commit_t x_commit_o,

    // Memory request/response Interface
    input logic x_mem_valid_i,
    output logic x_mem_ready_o,
    input x_mem_req_t x_mem_req_i,
    output x_mem_resp_t x_mem_resp_o,

    // Memory Result Interface
    output logic x_mem_result_valid_o,
    output x_mem_result_t x_mem_result_o,

    // Result Interface
    input logic x_result_valid_i,
    output logic x_result_ready_o,
    input x_result_t x_result_i,

    // Interrupt inputs
    input  logic [31:0] irq_i,  // CLINT interrupts + CLINT extension interrupts
    output logic        irq_ack_o,
    output logic [ 4:0] irq_id_o,

    // Debug Interface
    input  logic debug_req_i,
    output logic debug_havereset_o,
    output logic debug_running_o,
    output logic debug_halted_o,

    // CPU Control Signals
    input  logic fetch_enable_i,
    output logic core_sleep_o
);

  import cv32e40px_apu_core_pkg::*;
  import obi_pkg::*;

  // Core to FPU
  logic                              apu_busy;
  logic                              apu_req;
  logic [   APU_NARGS_CPU-1:0][31:0] apu_operands;
  logic [     APU_WOP_CPU-1:0]       apu_op;
  logic [APU_NDSFLAGS_CPU-1:0]       apu_flags;

  // FPU to Core
  logic                              apu_gnt;
  logic                              apu_rvalid;
  logic [                31:0]       apu_rdata;
  logic [APU_NUSFLAGS_CPU-1:0]       apu_rflags;

  logic apu_clk_en, apu_clk;

  // connection between core & arbiter
  logic                    data_req_core;
  logic                    data_gnt_core;
  logic                    data_rvalid_core;
  logic                    data_we_core;
  logic [ 3:0]             data_be_core;
  logic [31:0]             data_addr_core;
  logic [31:0]             data_wdata_core;
  logic [31:0]             data_rdata_core;
  logic [ 5:0]             data_atop_core;
  logic [OBI_ID_WIDTH-1:0] data_aid_core;

  // direct connection between core and obi_atop_resolver (NOT part of the OBI bus)
  logic        rsv_valid;

  // --------------------------------------------------------
  // Instantiate the Core
  // --------------------------------------------------------
  cv32e40px_core #(
      .COREV_X_IF      (COREV_X_IF),
      .COREV_PULP      (COREV_PULP),
      .COREV_CLUSTER   (COREV_CLUSTER),
      .FPU             (FPU),
      .FPU_ADDMUL_LAT  (FPU_ADDMUL_LAT),
      .FPU_OTHERS_LAT  (FPU_OTHERS_LAT),
      .ZFINX           (ZFINX),
      .NUM_MHPMCOUNTERS(NUM_MHPMCOUNTERS),
      .A_EXTENSION     (A_EXTENSION),
      .OBI_ID_WIDTH    (OBI_ID_WIDTH)
  ) core_i (
      .clk_i (clk_i),
      .rst_ni(rst_ni),

      .pulp_clock_en_i(pulp_clock_en_i),
      .scan_cg_en_i   (scan_cg_en_i),

      .boot_addr_i        (boot_addr_i),
      .mtvec_addr_i       (mtvec_addr_i),
      .dm_halt_addr_i     (dm_halt_addr_i),
      .hart_id_i          (hart_id_i),
      .dm_exception_addr_i(dm_exception_addr_i),

      .instr_req_o   (instr_req_o),
      .instr_gnt_i   (instr_gnt_i),
      .instr_rvalid_i(instr_rvalid_i),
      .instr_addr_o  (instr_addr_o),
      .instr_rdata_i (instr_rdata_i),

      // data memory interface connected to arbiter
      .data_req_o   (data_req_core),
      .data_gnt_i   (data_gnt_core),
      .data_rvalid_i(data_rvalid_core),
      .data_we_o    (data_we_core),
      .data_be_o    (data_be_core),
      .data_addr_o  (data_addr_core),
      .data_wdata_o (data_wdata_core),
      .data_rdata_i (data_rdata_core),
      .data_atop_o  (data_atop_core),
      .data_aid_o   (data_aid_core),

      // Zawrs: directly connected to obi_atop_resolver, NOT part of the OBI bus
      .rsv_valid_i  (rsv_valid),

      .apu_busy_o    (apu_busy),
      .apu_req_o     (apu_req),
      .apu_gnt_i     (apu_gnt),
      .apu_operands_o(apu_operands),
      .apu_op_o      (apu_op),
      .apu_flags_o   (apu_flags),
      .apu_rvalid_i  (apu_rvalid),
      .apu_result_i  (apu_rdata),
      .apu_flags_i   (apu_rflags),

      // CORE-V-XIF
      // Compressed interface
      .x_compressed_valid_o(x_compressed_valid_o),
      .x_compressed_ready_i(x_compressed_ready_i),
      .x_compressed_req_o  (x_compressed_req_o),
      .x_compressed_resp_i (x_compressed_resp_i),

      // Issue Interface
      .x_issue_valid_o(x_issue_valid_o),
      .x_issue_ready_i(x_issue_ready_i),
      .x_issue_req_o  (x_issue_req_o),
      .x_issue_resp_i (x_issue_resp_i),

      // Commit Interface
      .x_commit_valid_o(x_commit_valid_o),
      .x_commit_o(x_commit_o),

      // Memory request/response Interface
      .x_mem_valid_i(x_mem_valid_i),
      .x_mem_ready_o(x_mem_ready_o),
      .x_mem_req_i  (x_mem_req_i),
      .x_mem_resp_o (x_mem_resp_o),

      // Memory Result Interface
      .x_mem_result_valid_o(x_mem_result_valid_o),
      .x_mem_result_o(x_mem_result_o),

      // Result Interface
      .x_result_valid_i(x_result_valid_i),
      .x_result_ready_o(x_result_ready_o),
      .x_result_i(x_result_i),

      .irq_i    (irq_i),
      .irq_ack_o(irq_ack_o),
      .irq_id_o (irq_id_o),

      .debug_req_i      (debug_req_i),
      .debug_havereset_o(debug_havereset_o),
      .debug_running_o  (debug_running_o),
      .debug_halted_o   (debug_halted_o),

      .fetch_enable_i(fetch_enable_i),
      .core_sleep_o  (core_sleep_o)
  );

  // --------------------------------------------------------
  // Complete OBI configuration (obi_cfg_t) for Subordinate (core) and Manager (memory)
  // --------------------------------------------------------
  localparam obi_pkg::obi_cfg_t SbrPortObiCfg = '{
      UseRReady:   1'b0, // CV32E40PX does not use rready
      CombGnt:     1'b0,
      AddrWidth:   32,
      DataWidth:   32,
      IdWidth:     OBI_ID_WIDTH, // at least 1 bit to avoid vectors with width 0 in stream_fifo
      Integrity:   1'b0,
      BeFull:      1'b0,
      OptionalCfg: '{
          UseAtop:    1'b1, // mandatory 1'b1 on subordinate port
          UseMemtype: 1'b0,
          UseProt:    1'b0,
          UseDbg:     1'b0,
          AUserWidth: 0,
          WUserWidth: 0,
          RUserWidth: 0,
          MidWidth:   0,
          AChkWidth:  0,
          RChkWidth:  0
      }
  };

  localparam obi_pkg::obi_cfg_t MgrPortObiCfg = '{
      UseRReady:   1'b0,
      CombGnt:     1'b0,
      AddrWidth:   32,
      DataWidth:   32,
      IdWidth:     OBI_ID_WIDTH,
      Integrity:   1'b0,
      BeFull:      1'b0,
      OptionalCfg: '{
          UseAtop:    1'b0, // mandatory 1'b0 on manager port
          UseMemtype: 1'b0,
          UseProt:    1'b0,
          UseDbg:     1'b0,
          AUserWidth: 0,
          WUserWidth: 0,
          RUserWidth: 0,
          MidWidth:   0,
          AChkWidth:  0,
          RChkWidth:  0
      }
  };

  // use macros to generate the structs sbr_port_obi_req_t, sbr_port_obi_rsp_t, ecc.
  `OBI_TYPEDEF_ALL(sbr_port_obi, SbrPortObiCfg)
  `OBI_TYPEDEF_ALL(mgr_port_obi, MgrPortObiCfg)

  sbr_port_obi_req_t sbr_port_req;
  sbr_port_obi_rsp_t sbr_port_rsp;
  mgr_port_obi_req_t mgr_port_req;
  mgr_port_obi_rsp_t mgr_port_rsp;

  // -------------------------------------------------------------------------
  // MMIO signals for control/status conflict_agent (0x1600_0000..0x1600_000F)
  // -------------------------------------------------------------------------
  logic [31:0] tb_cfg_addr_q;
  logic [31:0] tb_cfg_wdata_q;
  logic [ 1:0] tb_mode_q;
  logic        tb_arm_pulse_q;

  logic        tb_busy;
  logic        tb_sc_status;
  logic [31:0] tb_lr_rdata;
  logic [ 7:0] tb_conflict_cnt;

  logic        core_is_mmio;
  logic        mmio_gnt;
  logic        mmio_rvalid_q;
  logic [31:0] mmio_rdata_q;
  logic        obi_rvalid_to_core;

  assign core_is_mmio = data_req_core && (data_addr_core[31:4] == 28'h1600_000);
  // avoid rvalid collisions between local MMIO and OBI memory response
  assign mmio_gnt     = core_is_mmio && !mmio_rvalid_q && !obi_rvalid_to_core;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      tb_cfg_addr_q  <= 32'b0;
      tb_cfg_wdata_q <= 32'h0;
      tb_mode_q      <= 2'd1; // Default: reactive mode
      tb_arm_pulse_q <= 1'b0;
      mmio_rvalid_q  <= 1'b0;
      mmio_rdata_q   <= 32'b0;
    end else begin
      tb_arm_pulse_q <= 1'b0;
      if (mmio_rvalid_q && !obi_rvalid_to_core) begin
        mmio_rvalid_q <= 1'b0;
      end

      if (mmio_gnt) begin
        mmio_rvalid_q <= 1'b1;
        if (data_we_core) begin
          unique case (data_addr_core[3:2])
            2'b00: tb_cfg_addr_q  <= data_wdata_core;
            2'b01: tb_cfg_wdata_q <= data_wdata_core;
            2'b10: begin
              tb_mode_q      <= data_wdata_core[1:0];
              tb_arm_pulse_q <= data_wdata_core[8]; // Bit 8 = manual arm trigger
            end
            default: ;
          endcase
        end else begin
          unique case (data_addr_core[3:2])
            2'b00: mmio_rdata_q <= tb_cfg_addr_q;
            2'b01: mmio_rdata_q <= tb_lr_rdata;
            2'b10: mmio_rdata_q <= {8'b0, tb_conflict_cnt, 12'b0, tb_busy, tb_sc_status, tb_mode_q};
            default: mmio_rdata_q <= 32'b0;
          endcase
        end
      end
    end
  end

  // -------------------------------------------------------------------------
  // Instanciate the conflict_agent (aid = 1'b1)
  // -------------------------------------------------------------------------
  logic                    tb_obi_req;
  logic                    tb_obi_gnt;
  logic [31:0]             tb_obi_addr;
  logic                    tb_obi_we;
  logic [ 3:0]             tb_obi_be;
  logic [31:0]             tb_obi_wdata;
  logic [ 5:0]             tb_obi_atop;
  logic                    tb_obi_rvalid;
  logic [31:0]             tb_obi_rdata;
  logic [OBI_ID_WIDTH-1:0] tb_obi_aid;

  conflict_agent #(
    .IdWidth (OBI_ID_WIDTH),
    .AgentAid(AGENT_AID)
  ) conflict_agent_i (
      .clk_i          (clk_i),
      .rst_ni         (rst_ni),
      .mode_i         (tb_mode_q),
      .cfg_addr_i     (tb_cfg_addr_q),
      .cfg_wdata_i    (tb_cfg_wdata_q),
      .arm_pulse_i    (tb_arm_pulse_q),
      .busy_o         (tb_busy),
      .sc_status_o    (tb_sc_status),
      .lr_rdata_o     (tb_lr_rdata),
      .conflict_cnt_o (tb_conflict_cnt),

      // Snoop on core's transactions towards OBI bus
      .snoop_req_i    (data_req_core && !core_is_mmio),
      .snoop_gnt_i    (data_gnt_core && !core_is_mmio),
      .snoop_we_i     (data_we_core),
      .snoop_addr_i   (data_addr_core),
      .snoop_atop_i   (data_atop_core),

      // agent's OBI manager port
      .obi_req_o      (tb_obi_req),
      .obi_gnt_i      (tb_obi_gnt),
      .obi_addr_o     (tb_obi_addr),
      .obi_we_o       (tb_obi_we),
      .obi_be_o       (tb_obi_be),
      .obi_wdata_o    (tb_obi_wdata),
      .obi_atop_o     (tb_obi_atop),
      .obi_rvalid_i   (tb_obi_rvalid),
      .obi_rdata_i    (tb_obi_rdata),
      .obi_aid_o      (tb_obi_aid)
  );

  // -------------------------------------------------------------------------
  // OBI 2-to-1 arbiter (Core_aid=0 vs Agent_aid=1) + FIFO response routing
  // -------------------------------------------------------------------------
  logic core_bus_req;
  logic core_bus_gnt;
  logic arb_lock_q, arb_locked_sel_q;
  logic arb_sel; // 1'b0 = Core, 1'b1 = Agent
  logic aid_fifo_ready, aid_fifo_valid;
  logic [OBI_ID_WIDTH-1:0] aid_fifo_out;

  assign core_bus_req = data_req_core && !core_is_mmio;

  // priority to the agent when bus is not blocked on a pending transaction
  assign arb_sel = arb_lock_q ? arb_locked_sel_q : (tb_obi_req ? 1'b1 : 1'b0);

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      arb_lock_q       <= 1'b0;
      arb_locked_sel_q <= 1'b0;
    end else begin
      if (!arb_lock_q) begin
        if ((arb_sel ? tb_obi_req : core_bus_req) && !sbr_port_rsp.gnt) begin
          arb_lock_q       <= 1'b1;
          arb_locked_sel_q <= arb_sel;
        end
      end else if (sbr_port_rsp.gnt) begin
        arb_lock_q <= 1'b0;
      end
    end
  end

  always_comb begin
    sbr_port_req = '0;
    if (arb_sel == 1'b0) begin
      sbr_port_req.req               = core_bus_req && aid_fifo_ready;
      sbr_port_req.a.addr            = data_addr_core;
      sbr_port_req.a.we              = data_we_core;
      sbr_port_req.a.be              = data_be_core;
      sbr_port_req.a.wdata           = data_wdata_core;
      sbr_port_req.a.aid             = data_aid_core;
      sbr_port_req.a.a_optional.atop = data_atop_core;
    end else begin
      sbr_port_req.req               = tb_obi_req && aid_fifo_ready;
      sbr_port_req.a.addr            = tb_obi_addr;
      sbr_port_req.a.we              = tb_obi_we;
      sbr_port_req.a.be              = tb_obi_be;
      sbr_port_req.a.wdata           = tb_obi_wdata;
      sbr_port_req.a.aid             = tb_obi_aid;
      sbr_port_req.a.a_optional.atop = tb_obi_atop;
    end
  end

  assign core_bus_gnt = (arb_sel == 1'b0) && sbr_port_rsp.gnt && aid_fifo_ready;
  assign tb_obi_gnt   = (arb_sel == 1'b1) && sbr_port_rsp.gnt && aid_fifo_ready;

  stream_fifo #(
      .T           (logic [OBI_ID_WIDTH-1:0]),
      .DEPTH       (4),
      .FALL_THROUGH(1'b1)
  ) i_aid_fifo (
      .clk_i,
      .rst_ni,
      .flush_i   (1'b0),
      .testmode_i(1'b0),
      .usage_o   (),
      .valid_i   (sbr_port_req.req && sbr_port_rsp.gnt),
      .ready_o   (aid_fifo_ready),
      .data_i    (sbr_port_req.a.aid),
      .valid_o   (aid_fifo_valid),
      .ready_i   (sbr_port_rsp.rvalid),
      .data_o    (aid_fifo_out)
  );

  assign obi_rvalid_to_core = sbr_port_rsp.rvalid && aid_fifo_valid && (aid_fifo_out == data_aid_core);
  assign tb_obi_rvalid      = sbr_port_rsp.rvalid && aid_fifo_valid && (aid_fifo_out == tb_obi_aid);
  assign tb_obi_rdata       = sbr_port_rsp.r.rdata;

  // final multiplexing towards core (local MMIO vs OBI resolver)
  assign data_gnt_core    = core_is_mmio ? mmio_gnt      : core_bus_gnt;
  assign data_rvalid_core = mmio_rvalid_q ? 1'b1         : obi_rvalid_to_core;
  assign data_rdata_core  = mmio_rvalid_q ? mmio_rdata_q : sbr_port_rsp.r.rdata;

  // --------------------------------------------------------
  // Mapping: Manager port of obi_atop_resolver <-> external ports of top
  // --------------------------------------------------------
  assign data_req_o   = mgr_port_req.req;
  assign data_addr_o  = mgr_port_req.a.addr;
  assign data_we_o    = mgr_port_req.a.we;
  assign data_be_o    = mgr_port_req.a.be;
  assign data_wdata_o = mgr_port_req.a.wdata;
  assign data_atop_o  = 6'b0; // atomics already resolved

  always_comb begin
    mgr_port_rsp         = '0;
    mgr_port_rsp.gnt     = data_gnt_i;
    mgr_port_rsp.rvalid  = data_rvalid_i;
    mgr_port_rsp.r.rdata = data_rdata_i;
    mgr_port_rsp.r.err   = 1'b0;
  end

  // --------------------------------------------------------
  // Instanciate the obi_atop_resolver
  // --------------------------------------------------------
  obi_atop_resolver #(
      .SbrPortObiCfg            (SbrPortObiCfg),
      .MgrPortObiCfg            (MgrPortObiCfg),
      .sbr_port_obi_req_t       (sbr_port_obi_req_t),
      .sbr_port_obi_rsp_t       (sbr_port_obi_rsp_t),
      .mgr_port_obi_req_t       (mgr_port_obi_req_t),
      .mgr_port_obi_rsp_t       (mgr_port_obi_rsp_t),
      .mgr_port_obi_a_optional_t(mgr_port_obi_a_optional_t),
      .mgr_port_obi_r_optional_t(mgr_port_obi_r_optional_t),
      .LrScEnable               (1'b1),
      .RegisterAmo              (1'b0),
      .NumTxns                  (3),
      .LRSC_ONLY                (1'b1)  // AMO operations handled by core, atop_resolver coverts their memory accesses in LR and SC
    ) obi_atop_resolver_i (
      .clk_i         (clk_i),
      .rst_ni        (rst_ni),
      .testmode_i    (1'b0),
      .sbr_port_req_i(sbr_port_req),
      .sbr_port_rsp_o(sbr_port_rsp),
      .mgr_port_req_o(mgr_port_req),
      .mgr_port_rsp_i(mgr_port_rsp),
      .core_aid_i    (data_aid_core),
      .rsv_valid_o   (rsv_valid)  // Zawrs: directly connected to core, NOT part of the OBI bus
    );

  generate
    if (FPU) begin : fpu_gen

      assign apu_clk_en = apu_req | apu_busy;

      // FPU clock gate
      cv32e40px_clock_gate core_clock_gate_i (
          .clk_i       (clk_i),
          .en_i        (apu_clk_en),
          .scan_cg_en_i(scan_cg_en_i),
          .clk_o       (apu_clk)
      );

      // Instantiate the FPU wrapper
      cv32e40px_fp_wrapper #(
          .FPU_ADDMUL_LAT(FPU_ADDMUL_LAT),
          .FPU_OTHERS_LAT(FPU_OTHERS_LAT)
      ) fp_wrapper_i (
          .clk_i         (apu_clk),
          .rst_ni        (rst_ni),
          .apu_req_i     (apu_req),
          .apu_gnt_o     (apu_gnt),
          .apu_operands_i(apu_operands),
          .apu_op_i      (apu_op),
          .apu_flags_i   (apu_flags),
          .apu_rvalid_o  (apu_rvalid),
          .apu_rdata_o   (apu_rdata),
          .apu_rflags_o  (apu_rflags)
      );
    end else begin : no_fpu_gen
      // Drive FPU output signals to 0
      assign apu_gnt    = '0;
      assign apu_rvalid = '0;
      assign apu_rdata  = '0;
      assign apu_rflags = '0;
    end
  endgenerate

endmodule
