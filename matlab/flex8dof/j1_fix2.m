function j1_fix2
% Run the Lab 21 mirror at the three DC4 speeds, without editing the original.
cfg = jsondecode(fileread('configs/j1_checks.yaml')); % JSON subset of YAML
source = fileread(which('run_10_cycle'));
assert(count(source,'p.relief_swing = 275e5;') == 1);
source = strrep(source,'p.relief_swing = 275e5;', ...
    'p = matched(p,cfg.bucket_m); p.relief_swing = setting*1e5;');
do_plots = false;
results = [];
for setting = cfg.swing_bar(:)'
    for speed_factor = cfg.speeds(:)'
        eval(source);
        assert(p0.L(3)==cfg.bucket_m && p0.relief_swing==setting*1e5);
        demand = zeros(size(T)); target = demand;
        for ii=1:numel(T)
            state = X(ii,:)';
            cmd = cycle_tau(T(ii),state,with_payload(p0,PAY(ii)),ref,UB(ii));
            demand(ii) = cmd(1)/(p0.Dm*p0.ig*1e5);
            pos = cycle_eval(ref,T(ii)); target(ii) = pos(1);
        end
        results(end+1,:) = [setting speed_factor T(end) max(abs(pr(:,4))) ...
            trapz(T,double(abs(demand)>setting)) trapz(T,double(abs(pr(:,4))>setting)) ...
            max(abs(rad2deg(X(:,1)-target))) trapz(T,sum(max(Pw,0),2)) ...
            trapz(T,sum(max(-Pw,0),2)) max(FP(:,1)) max(FP(:,3))]; %#ok<AGROW>
    end
end
writetable(array2table(results,'VariableNames',{'setting_bar','speed','duration_s',...
    'swing_peak_bar','clipped_s','over_s','swing_error_deg','drive_kJ',...
    'negative_kJ','A_kN','B3_kN'}),'rl/j1_fix2_matlab.csv');
end

function p = matched(p,L)
p.L(3)=L;
p=with_payload(p,0);
m=diag(Mmat(p.q0,p));
p.D=diag(2*0.05*sqrt(diag(p.K).*m));
p.Kd=diag(2*0.9*sqrt(diag(p.Kp).*(diag(p.J)+m)));
end
