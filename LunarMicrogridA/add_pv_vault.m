% add_pv_vault.m  (run once on LunarMicrogrid_Full, after adding the pvv section to LunarMicrogridA_Data and running it)
% adds a second thermal vault at the base of the PV arrays:
% PV converter losses + array drive motors (SADA) + drive electronics -> one lumped temperature
% louvered radiator opens above pvv.Tset, small heater holds pvv.Tset in darkness (same idea as temp.xlsx PV_Vault)

mdl = 'LunarMicrogrid_Full';
load_system(mdl);
pb = [mdl '/PV Vault'];
if getSimulinkBlockHandle(pb) ~= -1
    error('PV Vault is already in the model. Restore LunarMicrogrid_Full_before_pvvault.slx to start over.');
end
copyfile([mdl '.slx'], [mdl '_before_pvvault.slx']);   % backup

pos = get_param([mdl '/PV_MPPT_6module'], 'Position');
add_block('simulink/User-Defined Functions/MATLAB Function', pb, ...
    'Position', [pos(1) pos(4)+140 pos(1)+170 pos(4)+290]);
ch = find(sfroot, '-isa','Stateflow.EMChart', 'Path', pb);
ch.Script = strjoin({
    'function [T_pvv, Q_gen, Q_leak, Q_rad, Q_heat] = fcn(Pbus, G, Tsink, pvv)'
    '% lumped PV vault: converter + array drives + drive electronics share one temperature'
    'persistent T'
    'if isempty(T), T = pvv.Tset; end'
    'sun = double(G > 50);'
    'Q_gen = max(0,Pbus)*(1/pvv.eta - 1) + pvv.nArr*(pvv.Pmotor*sun + pvv.Pstby);   % W of heat'
    'h = pvv.dt*pvv.timeScale/pvv.nsub;   % s per sub-step (electronics react in ~minutes)'
    'Q_leak = 0; Q_rad = 0; Q_heat = 0;'
    'for k = 1:pvv.nsub'
    '    Tk = T + 273.15;'
    '    Q_leak = pvv.epsMLI*pvv.sigma*pvv.A*(Tk^4 - Tsink^4);                   % W through the MLI'
    '    f = min(1, max(0, (T - pvv.Tset)/pvv.band));                             % louvers open above Tset'
    '    Q_rad = f*pvv.epsRad*pvv.sigma*pvv.Arad*(Tk^4 - Tsink^4);               % W out the radiator'
    '    Q_heat = pvv.Pheat*min(1, max(0, (pvv.Tset - T)/pvv.band));              % W heater below Tset'
    '    T = T + h*(Q_gen + Q_heat - Q_leak - Q_rad)/(pvv.m*pvv.c);'
    'end'
    'T_pvv = T;'
    'end'}', newline);
p = find(ch, '-isa','Stateflow.Data', 'Name','pvv');
p.Scope = 'Parameter';
ch.ChartUpdate = 'DISCRETE';
ch.SampleTime = 'pvv.dt';

% inputs: PV bus power (PV block output 2), irradiance, sink temperature (same source as the battery vault)
pvH = get_param([mdl '/PV_MPPT_6module'], 'PortHandles');
irH = get_param([mdl '/Irradiance'], 'PortHandles');
tsH = get_param([mdl '/TV_Tsink'], 'PortHandles');
vbH = get_param(pb, 'PortHandles');
add_line(mdl, pvH.Outport(2), vbH.Inport(1), 'autorouting','on');
add_line(mdl, irH.Outport(1), vbH.Inport(2), 'autorouting','on');
add_line(mdl, tsH.Outport(1), vbH.Inport(3), 'autorouting','on');

names = {'PV vault temperature (C)','PV vault heat generated (W)','PV vault MLI leak (W)', ...
    'PV vault radiator out (W)','PV vault heater (W)'};
for k = 1:5
    pp = get_param(vbH.Outport(k), 'Position');
    t = add_block('simulink/Sinks/Terminator', [pb '_T' num2str(k)], 'Position', [pp(1)+40 pp(2)-7 pp(1)+54 pp(2)+7]);
    tq = get_param(t, 'PortHandles');
    add_line(mdl, vbH.Outport(k), tq.Inport);
    set_param(vbH.Outport(k), 'DataLogging','on', 'DataLoggingNameMode','Custom', 'DataLoggingName', names{k});
end

try
    set_param(mdl, 'SimulationCommand', 'update');  disp('Model compiles.');
catch err
    fprintf(2, 'Compile error: %s\n', err.message);
end
save_system(mdl);
disp('PV vault added. Backup: LunarMicrogrid_Full_before_pvvault.slx');
