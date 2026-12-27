function r = tyre_model(kind, d, dt, o)
% TYRE_MODEL  Eight corner exits on cool tyres, run for many controller settings at once.
%
%   r = tyre_model(kind, d, dt, o)
%
% kind = 'fixed'  ordinary traction control: hold one slip target
%        d columns: 1 slip target   2 slip gain [Nm]
% kind = 'heat'   slip target limited by the estimated temperature of the tread surface
%        d columns: 1 lowest slip target   2 share of the heat budget used   3 scale on the target
%                   4 slip gain [Nm]
% dt   time step [s]
% o    switches, one value or one per row: o.cliff = 0 removes the assumed grip loss above 142 C
%                o.wear  = 0 removes the assumed surface damage above 132 C
%
% Each corner exit is 3.8 s of power and 2.2 s of braking. Returns, per setting: r.dist [m],
% r.t_surface (hottest surface, C), r.damage (grip lost for good), r.slip (mean), r.end_speed (end of
% the power phase, km/h), r.no_slip_limit (share of the time the engine, not the tyre, is the limit).
    if nargin < 4, o = struct(); end
    cliff = option(o, 'cliff', 1); wear = option(o, 'wear', 1);
    heat_control = strcmp(kind, 'heat');

    m = 1280; g = 9.81; a_L = 1.43 / 2.65; h_L = 0.43 / 2.65; Rw = 0.34; Iw = 2.60;    % car
    P_eng = 490e3; T_max = 4800; q0 = 0.5 * 1.225; CdA = 0.92; ClA_r = 2.15 * 0.56;
    B = 11.2; C = 1.85; E = 0.96; mu0 = 1.65; k_load = 1.4e-5;                          % tyre
    T_air = 24; T_road = 30; Cc = 4200; Ct = 1650; Cs = 14;                             % heat: carcass, tread, surface
    Gtc = 58; Gst = 105; Tg = -12; w1 = 17.44; w2 = 51.6;                               % rubber (WLF constants)
    ref = -w1 * (20 - Tg) / (w2 + 20 - Tg); T_wear = 132;

    n = size(d, 1); z = zeros(n, 1);
    Tc = z + 55; Tt = z + 58; Ts = z + 58; D = z; Td = z;
    ec = z + 53.5; et = z + 56.5; es = z + 56.5;                      % the controller's own temperature estimates
    r.dist = z; r.t_surface = Ts; slip_sum = z; end_sum = z; engine_sum = z;
    N = round(6 / dt); N_power = round(3.8 / dt);

    for corner = 1:8
        v = z + 27 + 3 * mod(corner, 3); w = v / Rw; ax = z;
        for k = 1:N
            power = k <= N_power; ay = 1.5;
            if power, ay = max(2, 14.5 - 3.2 * (k - 1) * dt); end
            q = q0 * v.^2;
            Fz = max(1500, m * g * a_L + q * ClA_r + m * h_L * ax);
            slip = min(0.4, max(-0.05, (w * Rw - v) ./ max(v, 5)));
            vx = abs(w * Rw - v); vy = 0.045 * ay * v / 30; vs = sqrt(vx.^2 + vy.^2);   % sliding speed
            base = max(0.95, mu0 - k_load * Fz);

            mu = base .* grip_factor(Ts, Tc, vs, cliff) .* (1 - D);
            Fy = min(0.8 * mu .* Fz, m * ay * a_L);
            cap = sqrt(max(1e4, (mu .* Fz).^2 - Fy.^2));
            x = B * max(0, slip); Fx = cap .* sin(C * atan(x - E * (x - atan(x))));
            into_surface = 0.25 + 0.5 * (1 - exp(-abs(slip) / 0.08));  % share of the sliding heat
            Gr = 48 * sqrt(max(1, v / 25));

            if power
                engine = min(T_max, P_eng ./ max(w, 15));
                if heat_control
                    budget = max(1200, (Gst * (126 - et) + Gr * (126 - T_road)) .* d(:, 2));
                    vmax = budget ./ max(500, max(Fx, 1500) .* into_surface);
                    by_heat = sqrt(max(0.0625, vmax.^2 - vy.^2)) ./ max(v, 5);
                    target = d(:, 3) .* min(max(0.072, min(0.115, 0.098 - 3e-4 * (ec - 60))), max(d(:, 1), by_heat));
                    me = base .* grip_factor(es, ec, vs, cliff) .* (1 - D);
                    Fe = min(0.8 * me .* Fz, m * ay * a_L);
                    ask = sqrt(max(1e4, (me .* Fz).^2 - Fe.^2)) * Rw * 0.98 + d(:, 4) .* (target - slip);
                else
                    ask = cap * Rw * 0.96 + d(:, 2) .* (d(:, 1) - slip);
                end
                engine_sum = engine_sum + (ask >= engine);
                ask = max(0, min(engine, ask));
            else
                ask = z - 1200;
            end
            Td = Td + dt / 0.008 * (ask - Td);

            if power
                ax = (Fx - q * CdA) / m;
                dv = ax - 0.011 * Fz / m; dw = (Td - Fx * Rw) / Iw;
                slip_sum = slip_sum + slip;
            else
                ax = z - 11.5; dv = ax; dw = dv / Rw;
            end
            v = max(10, v + dv * dt); w = max(20, w + dw * dt);

            slide = abs(Fx) .* vs; qs = into_surface .* slide; qb = slide - qs;
            roll = (0.003 + 0.00018 * v) .* Fz .* v; hc = 18 + 2.6 * v;
            [ds, dt_, dc] = heat_flow(Ts, Tt, Tc);
            if heat_control
                [ds_e, dt_e, dc_e] = heat_flow(es, et, ec);
                ec = ec + dt * (dc_e + 0.25 * (Tc + dt * dc - ec));   % carcass and tread are measured, slowly
                et = et + dt * (dt_e + 0.80 * (Tt + dt * dt_ - et));
                es = es + dt * ds_e;
            end
            Ts = Ts + dt * ds; Tt = Tt + dt * dt_; Tc = Tc + dt * dc;
            D = min(0.32, D + wear .* 0.011 .* (max(0, Ts - T_wear) / 22).^1.4 * dt);
            r.dist = r.dist + v * dt; r.t_surface = max(r.t_surface, Ts);
            if k == N_power, end_sum = end_sum + v * 3.6; end
        end
    end
    r.damage = D; r.slip = slip_sum / (8 * N_power); r.end_speed = end_sum / 8;
    r.engine_limited = engine_sum / (8 * N_power);

    function f = grip_factor(T, T_carcass, vs, cliff)
        best_speed = 0.01 * 10.^(ref + w1 * (T - Tg) ./ (w2 + T - Tg));  % sliding speed where rubber grips best
        off = log10(max(0.05, vs) ./ max(1e-4, best_speed));
        f = (0.72 + 0.30 * exp(-0.19 * off.^2)) .* (0.84 + 0.16 * exp(-((T_carcass - 90) / 34).^2)) ...
            .* (1 - cliff .* 0.38 .* (1 - 1 ./ (1 + exp((T - 142) / 5.5))));
    end

    function [a, b, c] = heat_flow(s, t, car)
        a = (qs - Gst * (s - t) - Gr .* (s - T_road)) / Cs;
        b = (0.7 * qb + Gst * (s - t) - Gtc * (t - car) - hc .* (t - T_air)) / Ct;
        c = (0.3 * qb + 0.85 * roll + Gtc * (t - car) - 14 * (car - T_air)) / Cc;
    end
end

function v = option(o, name, default)
    if isfield(o, name), v = o.(name); else, v = default; end
end
