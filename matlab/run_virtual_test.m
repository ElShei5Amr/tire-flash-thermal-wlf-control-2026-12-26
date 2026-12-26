function run_virtual_test()
%% Two-Timescale Tire Micro-Asperity Flash-Temperature & WLF Viscoelastic Control
% Virtual Physics A/B Test:
%   Baseline : Standard Fixed-Slip Pacejka Traction Control (bulk-blind)
%   FT-VSC   : Two-Timescale Flash-Power-Bounded WLF Viscoelastic Slip Controller
%
% Compatible with MATLAB (R2020b+) and GNU Octave (6.0+, verified on 8.4.0).
% Physics modeled (1000 Hz integration):
%   - Slow carcass (C_carc = 4200 J/K), medium tread (C_tread = 1650 J/K), and
%     ultra-fast macro-asperity flash skin (C_flash = 14 J/K, low rubber conductivity
%     G_ft = 105 W/K calibrated to Mavros 2018 & Persson 2025).
%   - WLF time-temperature superposition shift a_T(T_flash) + thermal reversion cliff
%     above T_rev = 132 C + irreversible surface graining degradation state D_grain.

clc;
fprintf('===========================================================================\n');
fprintf('  Tire Flash-Temperature & WLF Viscoelastic Slip Control (A/B Verification)\n');
fprintf('===========================================================================\n\n');

%% Execute A/B Virtual Physics Stint (8 Corner-Exit Attack Events, 48 s)
res_base = simulate_stint('baseline', 0.001);
res_ft   = simulate_stint('ft_vsc',   0.001);

%% Step-Size Convergence Cross-Check (1000 Hz vs 2000 Hz)
res_ft_fine = simulate_stint('ft_vsc', 0.0005);
conv_err_pct = 100.0 * abs(res_ft.total_dist_m - res_ft_fine.total_dist_m) / res_ft_fine.total_dist_m;

%% Print Quantitative A/B Summary
fprintf('--- 8-Corner Stint Summary (48.0 s, Cool Start T_carc = 55 C) ---\n');
fprintf('Total Distance Covered     : Baseline = %8.2f m    | FT-VSC = %8.2f m    (%+.2f m, %+.2f%%)\n', ...
        res_base.total_dist_m, res_ft.total_dist_m, ...
        res_ft.total_dist_m - res_base.total_dist_m, ...
        100 * (res_ft.total_dist_m - res_base.total_dist_m) / res_base.total_dist_m);
fprintf('Mean Corner-Exit Speed     : Baseline = %8.2f km/h | FT-VSC = %8.2f km/h (%+.2f km/h)\n', ...
        res_base.mean_exit_kmh, res_ft.mean_exit_kmh, res_ft.mean_exit_kmh - res_base.mean_exit_kmh);
fprintf('Mean Effective Tire mu     : Baseline = %8.3f      | FT-VSC = %8.3f      (%+.1f%%)\n', ...
        res_base.mean_mu_eff, res_ft.mean_mu_eff, ...
        100 * (res_ft.mean_mu_eff - res_base.mean_mu_eff) / res_base.mean_mu_eff);
fprintf('Peak Asperity Flash Temp   : Baseline = %8.2f C    | FT-VSC = %8.2f C    (%+.2f C)\n', ...
        res_base.peak_Tflash, res_ft.peak_Tflash, res_ft.peak_Tflash - res_base.peak_Tflash);
fprintf('Final Bulk Carcass Temp    : Baseline = %8.2f C    | FT-VSC = %8.2f C\n', ...
        res_base.final_Tcarc, res_ft.final_Tcarc);
fprintf('Time Above Reversion (132C): Base     = %8.3f s    | FT-VSC = %8.3f s\n', ...
        res_base.flash_overheat_s, res_ft.flash_overheat_s);
fprintf('Final Surface Graining Loss: Base     = %8.2f%%    | FT-VSC = %8.2f%%\n', ...
        100 * res_base.final_grain, 100 * res_ft.final_grain);
fprintf('Mean Longitudinal Accel    : Baseline = %8.3f g    | FT-VSC = %8.3f g    (%+.1f%%)\n', ...
        res_base.mean_accel_g, res_ft.mean_accel_g, ...
        100 * (res_ft.mean_accel_g - res_base.mean_accel_g) / res_base.mean_accel_g);
fprintf('Convergence Check (1kHz vs 2kHz distance delta): %.5f%%\n\n', conv_err_pct);

fprintf('--- Per-Corner-Exit Breakdown ---\n');
fprintf('%-6s | %-10s | %-10s | %-11s | %-11s | %-11s | %-11s\n', ...
        'Sector', 'Base Tfl_pk', 'FT Tfl_pk', 'Base mu_eff', 'FT mu_eff', 'Base Grain%', 'FT Grain%');
fprintf('-------------------------------------------------------------------------------\n');
for c = 1:8
    fprintf('  #%d   | %8.1f C | %8.1f C |   %6.3f    |   %6.3f    |   %6.2f%%   |   %6.2f%%\n', ...
            c, res_base.sec_Tflash_pk(c), res_ft.sec_Tflash_pk(c), ...
            res_base.sec_mu(c), res_ft.sec_mu(c), ...
            100 * res_base.sec_grain(c), 100 * res_ft.sec_grain(c));
end

%% Save CSV Outputs
out_dir = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
if ~exist(out_dir, 'dir'), mkdir(out_dir); end

sum_path = fullfile(out_dir, 'flash_wlf_ab_summary.csv');
fid = fopen(sum_path, 'w');
fprintf(fid, 'mode,total_dist_m,mean_exit_kmh,mean_mu_eff,peak_Tflash_C,final_Tcarc_C,flash_overheat_s,final_grain_pct,mean_accel_g\n');
fprintf(fid, 'baseline,%.3f,%.3f,%.4f,%.2f,%.2f,%.3f,%.3f,%.4f\n', ...
        res_base.total_dist_m, res_base.mean_exit_kmh, res_base.mean_mu_eff, ...
        res_base.peak_Tflash, res_base.final_Tcarc, res_base.flash_overheat_s, ...
        100 * res_base.final_grain, res_base.mean_accel_g);
fprintf(fid, 'ft_vsc,%.3f,%.3f,%.4f,%.2f,%.2f,%.3f,%.3f,%.4f\n', ...
        res_ft.total_dist_m, res_ft.mean_exit_kmh, res_ft.mean_mu_eff, ...
        res_ft.peak_Tflash, res_ft.final_Tcarc, res_ft.flash_overheat_s, ...
        100 * res_ft.final_grain, res_ft.mean_accel_g);
fclose(fid);

trace_path = fullfile(out_dir, 'flash_wlf_telemetry_trace.csv');
fid2 = fopen(trace_path, 'w');
fprintf(fid2, 'time_s,base_v_kmh,ft_v_kmh,base_Tflash_C,ft_Tflash_C,base_Ttread_C,ft_Ttread_C,base_Tcarc_C,ft_Tcarc_C,base_mu,ft_mu,base_slip,ft_slip,base_grain_pct,ft_grain_pct\n');
for i = 1:length(res_base.log_t)
    fprintf(fid2, '%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f\n', ...
            res_base.log_t(i), res_base.log_v_kmh(i), res_ft.log_v_kmh(i), ...
            res_base.log_Tflash(i), res_ft.log_Tflash(i), ...
            res_base.log_Ttread(i), res_ft.log_Ttread(i), ...
            res_base.log_Tcarc(i), res_ft.log_Tcarc(i), ...
            res_base.log_mu(i), res_ft.log_mu(i), ...
            res_base.log_slip(i), res_ft.log_slip(i), ...
            100 * res_base.log_grain(i), 100 * res_ft.log_grain(i));
end
fclose(fid2);
fprintf('\nSaved summary CSV to: %s\nSaved trace CSV to  : %s\n', sum_path, trace_path);
end

function res = simulate_stint(mode, dt)
    is_ft = strcmp(mode, 'ft_vsc');

    % Scalar-unpacked parameters (calibrated to Mavros 2018 & Persson 2025)
    m = 1280.0; g = 9.81; L = 2.65; a = 1.43; h_cg = 0.43;
    Rw = 0.34; Iw_r = 2.60; P_eng = 490000.0; T_eng_max = 4800.0;
    rho = 1.225; CdA = 0.92; ClA = 2.15; cop_f = 0.44;
    B = 11.2; C = 1.85; E = 0.96; mu_nom = 1.65; k_load = 1.4e-5;
    T_amb = 24.0; T_road = 30.0;

    % Low rubber thermal conductivity concentrates asperity flash heat in thin 0.2mm skin
    C_carc = 4200.0; C_tread = 1650.0; C_flash = 14.0;
    G_tc = 58.0; G_ft = 105.0; G_road0 = 48.0; ha = 18.0; hb = 2.6;
    Tg = -12.0; WLF_C1 = 17.44; WLF_C2 = 51.6; T_ref0 = 20.0;
    v_star0 = 0.01; T_rev = 132.0;
    log10_aT_ref = -WLF_C1 * (T_ref0 - Tg) / (WLF_C2 + (T_ref0 - Tg));

    n_sectors = 8; t_sector = 6.0;
    N_sec = round(t_sector / dt);
    N_tot = n_sectors * N_sec;
    N_trac_sec = round(3.8 / dt);

    % Cool-start tires (55 C carcass, 58 C tread/flash)
    T_carc = 55.0; T_tread = 58.0; T_flash = 58.0; D_grain = 0.0;
    hat_Tcarc = 53.5; hat_Ttread = 56.5; hat_Tflash = 56.5;

    total_dist = 0.0; sum_mu = 0.0; sum_ax_g = 0.0;
    peak_Tflash = 0.0; flash_overheat_s = 0.0;
    exit_speeds = zeros(1, n_sectors);
    res.sec_Tflash_pk = zeros(1, n_sectors);
    res.sec_mu = zeros(1, n_sectors);
    res.sec_grain = zeros(1, n_sectors);

    stride = round(0.02 / dt);
    n_log = floor(N_tot / stride);
    res.log_t = zeros(1, n_log); res.log_v_kmh = zeros(1, n_log);
    res.log_Tflash = zeros(1, n_log); res.log_Ttread = zeros(1, n_log);
    res.log_Tcarc = zeros(1, n_log); res.log_mu = zeros(1, n_log);
    res.log_slip = zeros(1, n_log); res.log_grain = zeros(1, n_log);
    log_idx = 0; global_step = 0; T_drive = 0.0;

    for sec = 1:n_sectors
        v = 27.0 + 3.0 * mod(sec, 3);
        w_r = v / Rw; ax = 0.0;
        sec_Tfl_pk = 0.0; sec_mu_sum = 0.0;

        for k = 1:N_sec
            global_step = global_step + 1;
            t_loc = (k - 1) * dt;
            t_glob = (global_step - 1) * dt;
            is_trac = (k <= N_trac_sec);

            if is_trac
                ay_req = max(2.0, 14.5 - 3.2 * t_loc);
            else
                ay_req = 1.5;
            end

            q_dyn = 0.5 * rho * v^2;
            Fz_r = max(1500.0, m * g * (a / L) + q_dyn * ClA * (1.0 - cop_f) + m * ax * (h_cg / L));

            v_wheel = w_r * Rw;
            kappa = max(-0.05, min(0.40, (v_wheel - v) / max(v, 5.0)));
            v_slip_x = abs(v_wheel - v);
            v_slip_y = 0.045 * ay_req * (v / 30.0);
            v_slip_tot = sqrt(v_slip_x^2 + v_slip_y^2);

            % WLF + Flash + Carcass + Graining Friction
            log10_aT_skin = -WLF_C1 * (T_flash - Tg) / (WLF_C2 + (T_flash - Tg));
            v_star_T = v_star0 * (10.0^(log10_aT_ref - log10_aT_skin));
            log_dev = log10(max(0.05, v_slip_tot) / max(1e-4, v_star_T));
            wlf_fac = exp(-0.19 * log_dev * log_dev);
            carc_fac = 0.84 + 0.16 * exp(-((T_carc - 90.0) / 34.0)^2);
            rev_scale = 0.62 + 0.38 / (1.0 + exp((T_flash - 142.0) / 5.5));
            mu_eff = max(0.95, mu_nom - k_load * Fz_r) * (0.72 + 0.30 * wlf_fac) * carc_fac * rev_scale * (1.0 - D_grain);

            Fy_used = min(0.80 * mu_eff * Fz_r, m * ay_req * (a / L));
            Fx_cap = sqrt(max(10000.0, (mu_eff * Fz_r)^2 - Fy_used^2));

            kk = max(0.0, kappa);
            Bx = B * kk;
            Fx_r = Fx_cap * sin(C * atan(Bx - E * (Bx - atan(Bx))));

            if is_trac
                T_avail = min(T_eng_max, P_eng / max(w_r, 15.0));
                if ~is_ft
                    kappa_target = 0.105;
                    if T_carc < 75.0, kappa_target = 0.125; end
                    T_cmd = Fx_cap * Rw * 0.96 + 7500.0 * (kappa_target - kappa);
                else
                    % FT-VSC: Flash-Power-Bounded WLF Optimal Slip Controller
                    T_safe_ceil = T_rev - 6.0; % 126 C skin safety ceiling
                    G_road_est = G_road0 * sqrt(max(1.0, v / 25.0));
                    P_surf_budget = max(1200.0, (G_ft * (T_safe_ceil - hat_Ttread) + ...
                                    G_road_est * (T_safe_ceil - T_road)) * 0.88);
                    eta_s_est = 0.25 + 0.50 * (1.0 - exp(-abs(kappa) / 0.08));
                    v_slip_max = P_surf_budget / max(500.0, max(Fx_r, 1500.0) * eta_s_est);
                    % Account for combined lateral slip velocity budget
                    v_slip_x_max = sqrt(max(0.25^2, v_slip_max^2 - v_slip_y^2));
                    kappa_flash_cap = v_slip_x_max / max(v, 5.0);
                    k_wlf_opt = max(0.072, min(0.115, 0.098 - 0.0003 * (hat_Tcarc - 60.0)));
                    kappa_target = min(k_wlf_opt, max(0.036, kappa_flash_cap));

                    l10_est = -WLF_C1 * (hat_Tflash - Tg) / (WLF_C2 + (hat_Tflash - Tg));
                    vs_est = v_star0 * (10.0^(log10_aT_ref - l10_est));
                    wlf_est = exp(-0.19 * (log10(max(0.05, v_slip_tot) / max(1e-4, vs_est)))^2);
                    carc_est = 0.84 + 0.16 * exp(-((hat_Tcarc - 90.0) / 34.0)^2);
                    rev_est = 0.62 + 0.38 / (1.0 + exp((hat_Tflash - 142.0) / 5.5));
                    mu_est = max(0.95, mu_nom - k_load * Fz_r) * (0.72 + 0.30 * wlf_est) * carc_est * rev_est * (1.0 - D_grain);
                    Fy_est = min(0.80 * mu_est * Fz_r, m * ay_req * (a / L));
                    Fx_cap_est = sqrt(max(10000.0, (mu_est * Fz_r)^2 - Fy_est^2));
                    T_cmd = Fx_cap_est * Rw * 0.98 + 9500.0 * (kappa_target - kappa);
                end
                T_cmd = max(0.0, min(T_avail, T_cmd));
            else
                T_cmd = -1200.0;
            end

            T_drive = T_drive + (dt / 0.008) * (T_cmd - T_drive);

            F_drag = q_dyn * CdA;
            F_rr   = 0.011 * Fz_r;
            if is_trac
                dv  = (Fx_r - F_drag - F_rr) / m;
                dw  = (T_drive - Fx_r * Rw) / Iw_r;
                ax  = (Fx_r - F_drag) / m;
            else
                dv  = -11.5;
                dw  = dv / Rw;
                ax  = -11.5;
            end
            v   = max(10.0, v + dv * dt);
            w_r = max(20.0, w_r + dw * dt);

            % 3-Timescale Thermal ODEs
            W_slip = abs(Fx_r) * v_slip_tot;
            eta_surf = 0.25 + 0.50 * (1.0 - exp(-abs(kappa) / 0.08));
            W_surf = eta_surf * W_slip;
            W_bulk = (1.0 - eta_surf) * W_slip;
            W_rr   = (0.003 + 0.00018 * v) * Fz_r * v;
            h_conv = ha + hb * v;
            G_road = G_road0 * sqrt(max(1.0, v / 25.0));

            dTf = (W_surf - G_ft * (T_flash - T_tread) - G_road * (T_flash - T_road)) / C_flash;
            dTt = (0.70 * W_bulk + G_ft * (T_flash - T_tread) - G_tc * (T_tread - T_carc) - h_conv * (T_tread - T_amb)) / C_tread;
            dTc = (0.30 * W_bulk + 0.85 * W_rr + G_tc * (T_tread - T_carc) - 14.0 * (T_carc - T_amb)) / C_carc;

            T_flash = T_flash + dTf * dt;
            T_tread = T_tread + dTt * dt;
            T_carc  = T_carc  + dTc * dt;

            if T_flash > T_rev
                D_grain = min(0.32, D_grain + 0.011 * ((T_flash - T_rev) / 22.0)^1.4 * dt);
                flash_overheat_s = flash_overheat_s + dt;
            end

            if is_ft
                dTf_o = (W_surf - G_ft * (hat_Tflash - hat_Ttread) - G_road * (hat_Tflash - T_road)) / C_flash;
                dTt_o = (0.70 * W_bulk + G_ft * (hat_Tflash - hat_Ttread) - G_tc * (hat_Ttread - hat_Tcarc) - h_conv * (hat_Ttread - T_amb)) / C_tread;
                dTc_o = (0.30 * W_bulk + 0.85 * W_rr + G_tc * (hat_Ttread - hat_Tcarc) - 14.0 * (hat_Tcarc - T_amb)) / C_carc;
                hat_Tcarc  = hat_Tcarc  + dt * (dTc_o + 0.25 * (T_carc - hat_Tcarc));
                hat_Ttread = hat_Ttread + dt * (dTt_o + 0.80 * (T_tread - hat_Ttread));
                hat_Tflash = hat_Tflash + dt * dTf_o;
            end

            total_dist = total_dist + v * dt;
            if is_trac
                sum_mu = sum_mu + mu_eff;
                sum_ax_g = sum_ax_g + (ax / g);
                sec_mu_sum = sec_mu_sum + mu_eff;
            end
            peak_Tflash = max(peak_Tflash, T_flash);
            sec_Tfl_pk  = max(sec_Tfl_pk, T_flash);

            if mod(global_step, stride) == 0
                log_idx = log_idx + 1;
                res.log_t(log_idx)      = t_glob;
                res.log_v_kmh(log_idx)  = v * 3.6;
                res.log_Tflash(log_idx) = T_flash;
                res.log_Ttread(log_idx) = T_tread;
                res.log_Tcarc(log_idx)  = T_carc;
                res.log_mu(log_idx)     = mu_eff;
                res.log_slip(log_idx)   = kappa;
                res.log_grain(log_idx)  = D_grain;
            end
        end

        exit_speeds(sec) = v * 3.6;
        res.sec_Tflash_pk(sec) = sec_Tfl_pk;
        res.sec_mu(sec)        = sec_mu_sum / N_trac_sec;
        res.sec_grain(sec)     = D_grain;
    end

    n_trac = n_sectors * N_trac_sec;
    res.total_dist_m     = total_dist;
    res.mean_exit_kmh    = mean(exit_speeds);
    res.mean_mu_eff      = sum_mu / n_trac;
    res.peak_Tflash      = peak_Tflash;
    res.final_Tcarc      = T_carc;
    res.flash_overheat_s = flash_overheat_s;
    res.final_grain      = D_grain;
    res.mean_accel_g     = sum_ax_g / n_trac;
end
