%% Programmatic Simulink Model Builder: Tire Flash-Temperature & WLF Control (FT-VSC)
% Run inside MATLAB/Simulink to generate 'tire_flash_wlf_model.slx'
% modeling the 2-timescale tire thermal network (bulk carcass, tread,
% micro-asperity flash skin), WLF shift-factor friction, and FT-VSC controller.

modelName = 'tire_flash_wlf_model';
if bdIsLoaded(modelName)
    close_system(modelName, 0);
end
new_system(modelName);
open_system(modelName);

%% Solver Configuration (1000 Hz Fixed-Step)
set_param(modelName, 'Solver', 'ode4', 'FixedStep', '0.001', 'StopTime', '48.0');

%% 1. Plant Integrators: Speed v, Wheel Speed w_r, 3-Node Thermal & Graining
add_block('simulink/Continuous/Integrator', [modelName '/Veh_Speed_v'], ...
    'InitialCondition', '29.0', 'Position', [620, 60, 650, 90]);
add_block('simulink/Continuous/Integrator', [modelName '/Wheel_Speed_wr'], ...
    'InitialCondition', '85.3', 'Position', [620, 120, 650, 150]);
add_block('simulink/Continuous/Integrator', [modelName '/Temp_Carcass'], ...
    'InitialCondition', '55.0', 'Position', [620, 190, 650, 220]);
add_block('simulink/Continuous/Integrator', [modelName '/Temp_Tread'], ...
    'InitialCondition', '58.0', 'Position', [620, 250, 650, 280]);
add_block('simulink/Continuous/Integrator', [modelName '/Temp_Flash_Skin'], ...
    'InitialCondition', '58.0', 'Position', [620, 310, 650, 340]);
add_block('simulink/Continuous/Integrator', [modelName '/Graining_Damage_D'], ...
    'InitialCondition', '0.0', 'Position', [620, 370, 650, 400]);

%% 2. WLF Viscoelastic Friction & Two-Timescale Observer + FT-VSC Controller
add_block('simulink/User-Defined Functions/MATLAB Function', ...
    [modelName '/Two_Timescale_Observer'], 'Position', [150, 180, 300, 250]);
add_block('simulink/User-Defined Functions/MATLAB Function', ...
    [modelName '/FT_VSC_Flash_Power_Ctrl'], 'Position', [150, 280, 300, 350]);
add_block('simulink/User-Defined Functions/MATLAB Function', ...
    [modelName '/WLF_Pacejka_Tire_Plant'], 'Position', [380, 100, 540, 180]);

%% 3. Powertrain Actuator Lag (8 ms)
add_block('simulink/Continuous/Transfer Fcn', [modelName '/Drivetrain_Lag'], ...
    'Numerator', '[1]', 'Denominator', '[0.008 1]', 'Position', [340, 295, 420, 335]);

%% 4. Scopes & Outports
add_block('simulink/Sinks/Scope', [modelName '/Flash_vs_Carcass_Scope'], 'Position', [740, 250, 770, 280]);
add_block('simulink/Sinks/Out1', [modelName '/v_out'], 'Position', [740, 68, 770, 82]);
add_block('simulink/Sinks/Out1', [modelName '/Tflash_out'], 'Position', [740, 318, 770, 332]);

%% Connect Primary Signal Paths
add_line(modelName, 'Two_Timescale_Observer/1', 'FT_VSC_Flash_Power_Ctrl/1');
add_line(modelName, 'FT_VSC_Flash_Power_Ctrl/1', 'Drivetrain_Lag/1');
add_line(modelName, 'Drivetrain_Lag/1', 'WLF_Pacejka_Tire_Plant/1');
add_line(modelName, 'Veh_Speed_v/1', 'v_out/1');
add_line(modelName, 'Temp_Tread/1', 'Flash_vs_Carcass_Scope/1');
add_line(modelName, 'Temp_Flash_Skin/1', 'Tflash_out/1');

save_system(modelName, [modelName '.slx']);
fprintf('Successfully generated Simulink model: %s.slx\n', modelName);
