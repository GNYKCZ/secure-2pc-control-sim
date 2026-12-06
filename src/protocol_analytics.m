function rep = protocol_analytics(nx, nm, nu, nw, hw, Ts, Delta, Du)
%PROTOCOL_ANALYTICS Deterministic protocol byte counts, operation counts, and
%   parameterized real-time bounds for staged two-party dynamic control.
%
%   Exact deterministic quantities:
%     - Frame byte sizes (H_f = 11 B standard, 19 B feedback/confirm)
%     - Prefix logical and physical peer traffic fractions
%     - Field multiplication counts (Party 1: 3*nr*nd, Party 2: 2*nr*nd)
%     - Wide-accumulator reduction counts
%     - Pure serial link transfer lower bounds (UART 8N1, SPI 8-bit)
%     - Single-slot material payload bytes
%
%   Parameterized timing extrapolation (explicitly flagged):
%     - Extrapolates STM32F103C8T6 measured single-op primitives (n_w_ref = 8)
%       via O(n_w^2) multiplication and O(n_w) pseudo-Mersenne reduction scaling.

nr = nx + nu;
nd = nx + nm;
be = 4 * nw; % bytes per canonical field element (32-bit word aligned)

rep = struct();
rep.nx = nx; rep.nm = nm; rep.nu = nu; rep.nr = nr; rep.nd = nd;
rep.nw = nw; rep.elem_bytes = be;
rep.is_parameterized_extrapolation = true;
rep.provenance_note = hw.provenance_note;

%% 1. Deterministic Frame Byte Counts (exact match to paper Sec. 3.6 & Sec. 4.3)
% State prefix per direction: main matrix (nr x nd) + delta_x (nx)
rep.n_elem_prefix_per_dir = nr * nd + nx;
rep.bytes_prefix_dir = hw.hdr_std_bytes + rep.n_elem_prefix_per_dir * be;
rep.bytes_suffix_dir = hw.hdr_std_bytes + nm * be;
rep.bytes_trunc_p2_to_p1 = hw.hdr_std_bytes + nx * be;
rep.bytes_sync_msg = hw.hdr_std_bytes; % 11 B each, 2 unidirectional messages
rep.bytes_meas_uart = hw.hdr_std_bytes + nm * be;
rep.bytes_req_uart = hw.hdr_std_bytes + nu * be;
rep.bytes_fb_spi = hw.hdr_fb_bytes + nx * be;
rep.bytes_confirm_uart = hw.hdr_confirm_bytes;

% Peer logical & physical traffic breakdown
rep.peer_logic_prefix_bytes = 2 * rep.bytes_prefix_dir;
rep.peer_logic_suffix_bytes = 2 * rep.bytes_suffix_dir;
rep.peer_logic_trunc_bytes = rep.bytes_trunc_p2_to_p1;
rep.peer_logic_sync_bytes = 2 * rep.bytes_sync_msg;
rep.peer_logic_total_bytes = rep.peer_logic_prefix_bytes + rep.peer_logic_suffix_bytes + ...
    rep.peer_logic_trunc_bytes + rep.peer_logic_sync_bytes;

rep.peer_phys_total_bytes = rep.bytes_prefix_dir + rep.bytes_suffix_dir + ...
    rep.bytes_trunc_p2_to_p1 + 2 * rep.bytes_sync_msg;

rep.prefix_logic_fraction = rep.peer_logic_prefix_bytes / rep.peer_logic_total_bytes;
rep.prefix_phys_fraction = rep.bytes_prefix_dir / rep.peer_phys_total_bytes;

% Single-slot one-time material payload per computing party (elements):
%   Beaver triple: U (nr*nd) + V (nd) + Z (nr) + Truncation masks (2*nx: r, r') + Feedback mask (nx)
rep.material_elems_per_slot = nr * nd + nd + nr + 3 * nx;
rep.material_bytes_per_slot = rep.material_elems_per_slot * be;

%% 2. Deterministic Field Operation Counts (Eq. prefix-share + Protocol 2 truncation)
% Party 1 computes 3 terms per inner-product element (E*V + U*delta + E*delta);
% Party 2 computes 2 terms per inner-product element (E*V + U*delta).
rep.p1_mul_prefix = 3 * nr * nx;
rep.p1_mul_suffix = 3 * nr * nm;
rep.p1_mul_total  = 3 * nr * nd;

rep.p2_mul_prefix = 2 * nr * nx;
rep.p2_mul_suffix = 2 * nr * nm;
rep.p2_mul_total  = 2 * nr * nd;

% Wide-accumulator reductions (each row accumulates up to wide_acc_cap_M products per fold)
M_cap = hw.wide_acc_cap_M;
rep.p1_red_prefix = nr * ceil((3 * nx) / M_cap);
rep.p1_red_suffix = nr * ceil((3 * nm) / M_cap);
rep.p2_red_prefix = nr * ceil((2 * nx) / M_cap);
rep.p2_red_suffix = nr * ceil((2 * nm) / M_cap);

% Truncation inverse scaling (nx shift-fold ops, O(n_w) each, modeled as 1 reduction equiv each)
rep.trunc_ops_per_party = nx;

% Synchronous waiting dense matrix has extra nu columns for current-cycle receipt a_k
nd_sync = nx + nm + nu;
rep.p1_mul_sync = 3 * nr * nd_sync;
rep.p1_red_sync = nr * ceil((3 * nd_sync) / M_cap);
rep.bytes_prefix_sync_dir = hw.hdr_std_bytes + (nr * nd_sync + nx + nu) * be;

%% 3. Deterministic Serial Link Transfer Times [ms]
t_acq_drive_ms = (2 * hw.acq_drive_frame_bytes) * hw.spi_bits_per_byte / hw.spi_hz * 1e3;
t_uart_online_ms = (rep.bytes_meas_uart + rep.bytes_req_uart) * hw.uart_bits_per_byte / hw.uart_baud * 1e3;
t_peer_suffix_ms = rep.bytes_suffix_dir * hw.spi_bits_per_byte / hw.spi_hz * 1e3;
t_peer_trunc_ms  = rep.bytes_trunc_p2_to_p1 * hw.spi_bits_per_byte / hw.spi_hz * 1e3;
t_peer_sync_ms   = (2 * rep.bytes_sync_msg) * hw.spi_bits_per_byte / hw.spi_hz * 1e3;
t_peer_prefix_ms = rep.bytes_prefix_dir * hw.spi_bits_per_byte / hw.spi_hz * 1e3;
t_fb_spi_ms      = rep.bytes_fb_spi * hw.spi_bits_per_byte / hw.spi_hz * 1e3;
t_confirm_uart_ms = rep.bytes_confirm_uart * hw.uart_bits_per_byte / hw.uart_baud * 1e3;

rep.t_acq_drive_ms = t_acq_drive_ms;
rep.t_uart_online_ms = t_uart_online_ms;
rep.t_peer_online_ms = t_peer_suffix_ms + t_peer_trunc_ms + t_peer_sync_ms;
rep.t_peer_prefix_ms = t_peer_prefix_ms;
rep.t_fb_spi_ms = t_fb_spi_ms;
rep.t_confirm_uart_ms = t_confirm_uart_ms;

% Pure serial wire lower bounds (subtracting P2->P1 trunc overlap with P1 suffix compute, as in paper Sec. 4.3)
rep.T_wire_preshift_ms = t_acq_drive_ms + t_uart_online_ms + t_peer_suffix_ms + t_peer_sync_ms;
rep.T_wire_post_ms     = rep.T_wire_preshift_ms + t_peer_prefix_ms;

%% 4. Parameterized Compute Timing (extrapolated from STM32F103 single-op primitives)
scale_mul = (nw / hw.nw_ref)^2;
scale_red = (nw / hw.nw_ref);
c_mul = hw.cycles_mul_ref8 * scale_mul;
c_red = hw.cycles_red_ref8 * scale_red;

cyc_to_ms = 1e3 / hw.f_cpu_hz;
rep.t_p1_arith_prefix_ms = (rep.p1_mul_prefix * c_mul + rep.p1_red_prefix * c_red) * cyc_to_ms;
rep.t_p1_arith_suffix_ms = (rep.p1_mul_suffix * c_mul + (rep.p1_red_suffix + rep.trunc_ops_per_party) * c_red) * cyc_to_ms;
rep.t_p1_arith_total_ms  = rep.t_p1_arith_prefix_ms + rep.t_p1_arith_suffix_ms;

rep.t_p2_arith_prefix_ms = (rep.p2_mul_prefix * c_mul + rep.p2_red_prefix * c_red) * cyc_to_ms;
rep.t_p2_arith_suffix_ms = (rep.p2_mul_suffix * c_mul + (rep.p2_red_suffix + rep.trunc_ops_per_party) * c_red) * cyc_to_ms;

% IRQ + DMA overhead scales inversely with CPU frequency
t_irq_dma_ms = (hw.irq_cycles + hw.dma_cycles) * cyc_to_ms;
t_online_sw_ms = hw.online_framing_poll_ms * (72e6 / hw.f_cpu_hz);
t_prefix_sw_ms = hw.prefix_framing_ms * (72e6 / hw.f_cpu_hz);
t_fb_sw_ms     = hw.feedback_client_ms * (72e6 / hw.f_cpu_hz);

% Non-arithmetic serial lower bound T_comm^post per paper Sec. 3.3 (serial wire + mandatory framing/IRQ/DMA)
rep.T_comm_preshift_ms = rep.T_wire_preshift_ms + t_online_sw_ms + t_irq_dma_ms;
rep.T_comm_post_ms     = rep.T_wire_post_ms + t_online_sw_ms + t_prefix_sw_ms + t_irq_dma_ms;

% Critical-path arithmetic lower bound for Eq. preshift-necessary
rep.C_crit_post_ms = rep.t_p1_arith_total_ms;
rep.post_lower_bound_ms = rep.T_comm_post_ms + rep.C_crit_post_ms;

% Mode-specific nominal command acceptance latency t(O_k) - s_k [ms]
%   1) Proposed Prefix Pre-Shift (only suffix + trunc + sync after s_k)
rep.b_online_preshift_ms = rep.T_comm_preshift_ms + rep.t_p1_arith_suffix_ms;

%   2) Prefix Post-Sample (prefix + suffix + trunc + sync all after s_k)
rep.t_online_post_ms = rep.T_comm_post_ms + rep.t_p1_arith_total_ms;

%   3) Synchronous Waiting (waits for current-cycle receipt H_k after Delta, plus dense matrix)
t_sync_arith_ms = (rep.p1_mul_sync * c_mul + (rep.p1_red_sync + rep.trunc_ops_per_party) * c_red) * cyc_to_ms;
t_sync_peer_ms  = rep.bytes_prefix_sync_dir * hw.spi_bits_per_byte / hw.spi_hz * 1e3;
rep.t_online_sync_ms = (Delta * 1e3 + hw.receipt_delay_after_latch_ms) + ...
    rep.T_wire_preshift_ms + t_sync_peer_ms + t_sync_arith_ms + t_online_sw_ms + t_prefix_sw_ms + t_irq_dma_ms;

%% 5. Cross-Cycle Feedback Release & Proposition 1 Bound
% Feedback path from H_k -> feedback correction -> state commit -> next-cycle prefix -> ready before suffix
rep.t_fb_stage_ms = t_fb_sw_ms + t_fb_spi_ms;
rep.t_prefix_stage_ms = t_peer_prefix_ms + rep.t_p1_arith_prefix_ms + t_prefix_sw_ms + t_confirm_uart_ms;

% Lambda_fb from H_k to next-cycle command acceptance O_{k+1}:
%   Feedback stage + Next-cycle prefix stage + Next-cycle post-prefix suffix/trunc/req path
t_post_prefix_tail_ms = rep.t_p1_arith_suffix_ms + t_peer_suffix_ms + t_peer_sync_ms + ...
    (rep.bytes_req_uart * hw.uart_bits_per_byte / hw.uart_baud * 1e3) + ...
    (hw.acq_drive_frame_bytes * hw.spi_bits_per_byte / hw.spi_hz * 1e3) + 0.5 * (t_online_sw_ms + t_irq_dma_ms);
rep.Lambda_fb_to_O_next_ms = rep.t_fb_stage_ms + rep.t_prefix_stage_ms + t_post_prefix_tail_ms;

% Nominal receipt release phase h = Delta + receipt_delay_after_latch
rep.h_nominal_ms = Delta * 1e3 + hw.receipt_delay_after_latch_ms;

% Proposition 1: F_bar_{O_{k+1}}(h) - s_{k+1} = max(b_online, h + Lambda_fb - Ts)
rep.fb_branch_O_next_ms = rep.h_nominal_ms + rep.Lambda_fb_to_O_next_ms - Ts * 1e3;
rep.F_bar_O_next_ms = max(rep.b_online_preshift_ms, rep.fb_branch_O_next_ms);

% Maximum allowable receipt release phase h_max < Ts + Du - Lambda_fb (Eq. joint-feedback-range)
rep.h_max_allowable_ms = Ts * 1e3 + Du * 1e3 - rep.Lambda_fb_to_O_next_ms;

% Feasibility flags
rep.post_fails_causal_criterion = (rep.post_lower_bound_ms >= Du * 1e3);
rep.preshift_online_feasible = (rep.b_online_preshift_ms < Du * 1e3);
rep.preshift_feedback_feasible = (rep.fb_branch_O_next_ms < Du * 1e3);
rep.preshift_realtime_feasible = rep.preshift_online_feasible && rep.preshift_feedback_feasible;

% Background material replenishment time (4 fragments over SPI + verify)
t_mat_refill_ms = (rep.material_bytes_per_slot + 4 * hw.hdr_std_bytes) * hw.spi_bits_per_byte / hw.spi_hz * 1e3 + ...
    1.2 * (72e6 / hw.f_cpu_hz);
rep.t_material_refill_ms = t_mat_refill_ms;

end
