function result = j1_evidence(folder)
% Independent MATLAB viewer and stroke check on shared archived poses.
% Input order matches tools.j1_movie.aligned. All dimensions in SI.
c = jsondecode(fileread('configs/j1_checks.yaml'));
p = dx300_params();
p.L(3) = c.bucket_m;
g = j1_linkage(p);
names = {'A','A2','B1','B3','C4','B2','C1','C2','C3','E1','D1','D2'};
file = fullfile(folder,'j1_matched.csv');
assert(~isfile(file))
result = table();
for i = 1:numel(c.soils)
    soil = string(c.soils{i});
    x = readmatrix(fullfile(folder,soil+".txt"));
    assert(size(x,2)==44 && all(diff(x(:,1))>0) && all(isfinite(x),'all'))
    lengths = zeros(size(x,1),3);
    errors = zeros(size(x,1),numel(names));
    for k = 1:size(x,1)
        q = x(k,2:5);
        pts = pin_positions(q,g);
        for j = 1:numel(names)
            v = pts.(names{j}) + [p.r0,p.z0];
            xyz = [v(1)*cos(q(1)),v(1)*sin(q(1)),v(2)];
            errors(k,j) = norm(xyz-x(k,8+3*(j-1)+(1:3)));
        end
        lengths(k,:) = [norm(pts.B1-pts.A2),arm_cyl(q(3),p),bucket_cyl(q(4),p)];
    end
    extension = lengths-[p.pins.Lclosed,p.pins_ab.L3_closed,p.pins_ab.L4_closed];
    assert(all(extension>=0 & extension<=p.cyl(:,3)','all'))
    samples = size(x,1);
    max_node_mm = 1000*max(errors,[],'all');
    max_length_mm = 1000*max(abs(lengths-x(:,6:8)),[],'all');
    assert(max(max_node_mm,max_length_mm)<1e-3)
    result = [result;table(soil,samples,max_node_mm,max_length_mm)]; %#ok<AGROW>
end
writetable(result,file)
end
