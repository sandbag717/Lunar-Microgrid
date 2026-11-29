% add_thermal_vault.m  (run once on LunarMicrogrid_Full, after updating and running LunarMicrogridA_Data)
% 1) PV array temperature now comes from the thermal analysis (Tpv_sim) instead of a fixed 25 C
% 2) adds a Thermal Vault block: battery + DAB + supercap heat, MLI leak, radiator, heater -> vault temperature
%    and a Li-ion aging factor (Arrhenius, 1.0 = same aging rate as 25 C)
% 3) sends the supercap current out of the BMS so the vault block can count its heat

mdl = 'LunarMicrogrid_Full';
load_system(mdl);
copyfile([mdl '.slx'], [mdl '_before_thermal.slx']);   % backup

%% supercap current out of the BMS
b = [mdl '/BMS'];
if getSimulinkBlockHandle([b '/Isc_goto']) == -1
    p = get_param([b '/SC_Sat'], 'Position');
    add_block('simulink/Signal Routing/Goto', [b '/Isc_goto'], 'GotoTag','Isc_bus', 'TagVisibility','global', ...
        'Position', [p(3)+40 p(2)+40 p(3)+90 p(2)+60]);
    add_line(b, 'SC_Sat/1', 'Isc_goto/1', 'autorouting','on');
end

%% PV array temperature from the thermal analysis (47.3 C sunlit, -100 C held by RHUs in darkness)
tc = [mdl '/T_C'];
if strcmp(get_param(tc, 'BlockType'), 'Constant')
    pos = get_param(tc, 'Position');
    lh  = get_param(tc, 'LineHandles');
    dst = get_param(lh.Outport, 'DstPortHandle');
    delete_line(lh.Outport);  delete_block(tc);
    add_block('simulink/Sources/From Workspace', tc, 'VariableName','Tpv_sim', 'Interpolate','off', ...
        'OutputAfterFinalValue','Holding final value', 'Position', pos);
    ph = get_param(tc, 'PortHandles');
    for d = dst(:)', add_line(mdl, ph.Outport, d); end
end

%% thermal vault block
xm = 900;  ym = 650;
tb = [mdl '/Thermal Vault'];
add_block('simulink/User-Defined Functions/MATLAB Function', tb, 'Position', [xm+160 ym xm+330 ym+170]);
tf = find(sfroot, '-isa','Stateflow.EMChart', 'Path', tb);
tf.Script = strjoin({
    'function [T_vault, Q_gen, Q_leak, Q_rad, Q_heat, aging] = fcn(Vbat, Ibat, Isc, Tsink, th)'
    '% lumped thermal vault: battery pack + DAB + supercap share one temperature (same method as temp.xlsx LiIon_Vault)'
    'persistent T radOn'
    'if isempty(T), T = th.T0; radOn = 0; end'
    'Pb = abs(Vbat*Ibat);                                   % W through the battery'
    'Q_gen = Pb*(1/th.etaBatt - 1) + Pb*(1 - th.etaDab) + Isc^2*th.ESRsc;   % W of losses = heat'
    'Tk = T + 273.15;'
    'Q_leak = th.epsMLI*th.sigma*th.A*(Tk^4 - Tsink^4);     % W lost through the MLI'
    'if T > th.Ton, radOn = 1; elseif T < th.Toff, radOn = 0; end'
    'Q_rad = radOn*th.epsRad*th.sigma*th.Arad*(Tk^4 - Tsink^4);   % W rejected by the radiator'
    'Q_heat = th.Pheat*(T < th.Theat);                      % W heater, only if the vault gets cold'
    'T_vault = T;'
    'aging = exp(th.Ea/th.R*(1/th.Tref - 1/Tk));            % Li-ion aging rate vs 25 C'
    'T = T + th.dt*th.timeScale*(Q_gen + Q_heat - Q_leak - Q_rad)/(th.m*th.c);'
    'end'}', newline);
tp = find(tf, '-isa','Stateflow.Data', 'Name','th');
tp.Scope = 'Parameter';
tf.ChartUpdate = 'DISCRETE';
tf.SampleTime = 'th.dt';

ins = {'TV_Vbat','Vbat'; 'TV_Ibat','Ibattery'; 'TV_Isc','Isc_bus'};
for i = 1:3
    add_block('simulink/Signal Routing/From', [mdl '/' ins{i,1}], 'GotoTag', ins{i,2}, ...
        'Position', [xm ym+10+40*(i-1) xm+60 ym+30+40*(i-1)]);
    add_line(mdl, [ins{i,1} '/1'], ['Thermal Vault/' num2str(i)], 'autorouting','on');
end
add_block('simulink/Sources/From Workspace', [mdl '/TV_Tsink'], 'VariableName','Tsink_sim', 'Interpolate','off', ...
    'OutputAfterFinalValue','Holding final value', 'Position', [xm ym+130 xm+60 ym+150]);
add_line(mdl, 'TV_Tsink/1', 'Thermal Vault/4', 'autorouting','on');

names = {'Vault temperature (C)','Vault heat generated (W)','Vault MLI leak (W)', ...
    'Radiator heat out (W)','Vault heater (W)','Li-ion aging factor (x vs 25 C)'};
ph = get_param(tb, 'PortHandles');
for k = 1:6
    pp = get_param(ph.Outport(k), 'Position');
    t = add_block('simulink/Sinks/Terminator', [tb '_T' num2str(k)], 'Position', [pp(1)+40 pp(2)-7 pp(1)+54 pp(2)+7]);
    tq = get_param(t, 'PortHandles');
    add_line(mdl, ph.Outport(k), tq.Inport);
    set_param(ph.Outport(k), 'DataLogging','on', 'DataLoggingNameMode','Custom', 'DataLoggingName', names{k});
end

try
    set_param(mdl, 'SimulationCommand', 'update');  disp('Model compiles.');
catch err
    fprintf(2, 'Compile error: %s\n', err.message);
end
save_system(mdl);
disp('Thermal vault + PV temperature added. Backup: LunarMicrogrid_Full_before_thermal.slx');