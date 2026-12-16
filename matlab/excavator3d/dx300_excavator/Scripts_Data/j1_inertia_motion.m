% Reuse the sand setup but apply the full prescribed payload reaction.
if ~exist('payloadCase','var'), payloadCase='inertia'; end
assert(ismember(string(payloadCase),["gravity","translation","inertia"]));
baseScript=string(fileread(which('j1_sand_motion')));
baseScript=replace(extractBefore(baseScript,"simOut=sim("),"j1_sand.csv","j1_"+string(payloadCase)+".csv");
eval(char(baseScript));
soilFx=timeseries([0;W.Fx],[0;W.t]);
soilTy=timeseries([0;W.Ty],[0;W.t]);
soilTz=timeseries([0;W.Tz],[0;W.t]);
for pair = {"ForceX","TorqueY","TorqueZ"}
    suffix=char(pair{1});
    short=[suffix(1) lower(suffix(end))];
    ws=['soil' short 'WS']; ps=['PS_' short];
    set_param(bf,['Enable' suffix],'on');
    add_block([sys '/soilTxWS'],[sys '/' ws],'VariableName',['soil' short]);
    add_block([sys '/PS_Tx'],[sys '/' ps]);
    if strcmp(short,'Fx'), set_param([sys '/' ps],'Unit','kN'); end
    add_line(sys,[ws '/1'],[ps '/1']);
    ph=get_param(bf,'PortHandles'); ports=[ph.LConn ph.RConn];
    openPort=ports(arrayfun(@(h) get_param(h,'Line')==-1,ports));
    assert(isscalar(openPort));
    ph=get_param([sys '/' ps],'PortHandles');
    add_line(sys,ph.RConn(1),openPort(1));
end
simOut=sim(mdl,'StopTime',num2str(C.t(end)),'SimMechanicsOpenEditorOnUpdate','off');
logName=['j1_' payloadCase '_motion'];
clear payloadCase
dx300_export_motion_log
