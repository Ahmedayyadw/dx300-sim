%% Design check 4 - how the cycle speed changes the forces
% The Lab 21 cycle at 0.5x, 1x and 1.5x speed (top speeds x s, accelerations x s^2), same waypoints.
% Prints peak pressures, peak pin forces, energy and the worst tracking error per speed.
% Python result (dx300sim/flex8dof_cycle.py, 14 Dec 2026):
%   speed  cycle   swing bar  boom/arm bar  A1 kN  B3 kN  arm cyl kN  E drive/negative kJ  track max deg
%   0.5x   45.2 s     58       186 / 144     506    156     130         398 / 240          1.4
%   1.0x   23.9 s    235       190 / 142     519    155     128         453 / 293          3.2
%   1.5x   16.7 s    287       199 / 192     545    225     173         615 / 453         17.5
% At 1.5x the swing motor reaches its 275 bar relief and the machine falls behind its path.
speeds = [0.5 1 1.5];  R = zeros(numel(speeds), 11);
for si = 1:numel(speeds)
    speed_factor = speeds(si);  do_plots = false;
    clear X FP pr;  run_10_cycle;
    trk = max(abs(rad2deg(X(:,1:4)) - rad2deg(cell2mat(arrayfun(@(t) cycle_eval(ref, t)', T, 'UniformOutput', false)))), [], 1);
    R(si,:) = [speeds(si), ref.T, max(abs(pr(:,4))), max(abs(pr(:,1))), max(abs(pr(:,2))), ...
               max(FP(:,1)), max(FP(:,3)), max(FP(:,4)), Ed, Er, max(trk)];
end
clear speed_factor;                                  % back to the default for run_10_cycle
fprintf('\nspeed  cycle   swing bar  boom/arm bar  A1 kN  B3 kN  arm cyl kN  E drive/negative kJ  track max deg\n');
fprintf('%4.1fx %6.1f s %8.0f %8.0f / %3.0f %7.0f %6.0f %9.0f %10.0f / %3.0f %12.1f\n', R');
if ~exist('show_plots', 'var') || show_plots
    figure('Name', 'DC4 speed', 'Color', 'w');
    subplot(1,3,1); plot(R(:,1), R(:,3:5), 'o-', 'LineWidth', 1.4); grid on; hold on;
    plot(R([1 end],1), [275 275], 'k--'); xlabel('speed factor'); ylabel('peak pressure [bar]');
    legend('swing', 'boom', 'arm', 'swing relief 275', 'Location', 'northwest');
    subplot(1,3,2); plot(R(:,1), R(:,6:8), 'o-', 'LineWidth', 1.4); grid on;
    xlabel('speed factor'); ylabel('peak force [kN]'); legend('A1', 'B3', 'arm cyl', 'Location', 'northwest');
    subplot(1,3,3); plot(R(:,1), R(:,9:10), 'o-', 'LineWidth', 1.4); grid on;
    xlabel('speed factor'); ylabel('energy per cycle [kJ]'); legend('drive', 'recoverable', 'Location', 'northwest');
end

if exist('light_figures', 'file'), light_figures; end
