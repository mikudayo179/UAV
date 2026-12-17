function check_metrics(plan,space)
% Reference values for the paired R2022b run, in metres.
expected=[0.207224744 0.197142585 -0.436589753 17.135032324
          1.319056969 1.309655115  1.009690966 17.300473729];
for d=2:3
    if d==2, s=plan; else, s=space; end
    xyz='xyz';
    arr=s.state;
    for k=1:3
        if k>1
            for a=1:d
                key=['p_vec',xyz(a)];
                if k==3, key=[key,'2']; end
                arr(:,:,a)=s.(key);
            end
        end
        % Column 1 is reserved for initialization. Update at t=0 is column 2.
        c=inf(size(arr,1),size(arr,2)-1);
        for i=1:numel(s.R)
            delta=arr(:,2:end,:)-reshape(s.C(i,:),1,1,d);
            c=min(c,sqrt(sum(delta.^2,3))-s.R(i));
        end
        assert(all(isfinite(c(:))));
        result(k)=min(c(:)); %#ok<AGROW>
        if k==3 && d==2, assert(isequal(find(any(c<0,2)),[26;31])); end
    end
    result(4)=norm(mean(s.Position(:,1:d),1)-s.Goal);
    fprintf('%dD: state %.9f, log %.9f, display %.9f, centroid error %.9f m\n',d,result);
    assert(all(abs(result-expected(d-1,:))<1e-6),'Reference mismatch. Check the RNG order and MATLAB version.');
end
end