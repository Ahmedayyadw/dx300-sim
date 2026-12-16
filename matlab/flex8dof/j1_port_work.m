function j1_port_work
% Inspect the same outputs from four saved complete-plant configurations.
% Integrate indicated chamber force over extension. No valve efficiency claim.
Excavator_Init_Params
he=[boomHEArea stickHEArea bucketHEArea];
re=[boomREArea stickREArea bucketREArea];
tags=["fluids_backup","displacement","rated","bound"];
axisNames=["Boom","Stick","Bucket"];
results=table;
for k=1:numel(tags)
    path=fullfile('runs',"j1_"+tags(k)+".mat");
    data=load(path,'simOut');
    logs=data.simOut.logsout_Excavator_Complete;
    pos=logs.get('PosSensors').Values;
    pres=logs.get('PressureSensors').Values;
    for j=1:3
        label=axisNames(j);
        stroke=pos.(label+"Pos");
        cap=pres.(label+"HEPr");
        rod=pres.(label+"REPr");
        fprintf('%s %s %s %s\n',tags(k),label,unitOf(stroke),unitOf(cap))
        assert(strcmpi(unitOf(stroke),'mm') && validBar(cap) && validBar(rod))
        assert(isequal(stroke.Time,cap.Time,rod.Time))
        x=double(stroke.Data(:));
        a=double(cap.Data(:));
        b=double(rod.Data(:));
        assert(all(isfinite([x a b]),'all') && all(diff(stroke.Time)>=0))
        % 1 bar mm^2 = 0.1 N. kN times m -> kJ.
        indicated=(a*he(j)-b*re(j))*1e-4;
        work=0.5*(indicated(2:end)+indicated(1:end-1)).*diff(x)/1000;
        results=[results;table(tags(k),label,x(1),x(end),max(x)-min(x),sum(abs(diff(x))),...
            max(a),max(b),sum(max(work,0)),sum(max(-work,0)),...
            'VariableNames',{'scenario','axis','start_mm','end_mm','range_mm','travel_mm',...
            'cap_peak_bar','rod_peak_bar','positive_kJ','negative_kJ'})]; %#ok<AGROW>
    end
    disp(results(end-2:end,:))
end
writetable(results,'rl/j1_port_work.csv')
end

function u=unitOf(channel)
u=channel.DataInfo.Units;
if isobject(u), u=u.Name; end
end

function valid=validBar(channel)
% Complete SLX has all ten pressure output converters set to bar.
u=unitOf(channel);
valid=isempty(u) || strcmpi(u,'bar');
end
