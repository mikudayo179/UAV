function d = func_dist_btuav(x, y)
% From the project team's formation scripts. See PROVENANCE.md.
    d = sqrt(sum((x-y).^2,2));
end
