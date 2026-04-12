function [pn, Tnorm] = normalization(nd, p)
    m = mean(p, 2);
    s = std(p, 0, 2);
    n = size(p, 2);

    if nd == 2
        T = [s(1), 0, m(1); 0, s(2), m(2); 0, 0, 1];
    else
        T = [s(1), 0, 0, m(1); 0, s(2), 0, m(2); 0, 0, s(3), m(3); 0, 0, 0, 1];
    end
    
    Tnorm = inv(T);
    p_HC = [p; ones(1, n)];
    pn = Tnorm * p_HC; 
    pn = pn(1:nd, :);

end

