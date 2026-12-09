function m = step_metrics(t, q)
% STEP_METRICS  Indicateurs d'echelon par rapport a la valeur finale (H27). q : Nx2 [rad].
%   valeur finale = moyenne des 0,5 dernieres secondes
%   montee 10-90 %, etablissement a +-2 %, depassement relatif a la valeur finale
    N  = size(q,1);  dt = t(2) - t(1);
    nf = round(0.5/dt);
    qf = mean(q(end-nf+1:end,:), 1);
    m.rise_time = nan(1,2);  m.settle_time = nan(1,2);  m.overshoot_pct = nan(1,2);
    for j = 1:2
        y   = q(:,j);
        i10 = find(y >= 0.1*qf(j), 1, 'first');
        i90 = find(y >= 0.9*qf(j), 1, 'first');
        if isempty(i10) || isempty(i90), m.rise_time(j) = Inf;
        else, m.rise_time(j) = t(i90) - t(i10); end
        last = find(abs(y - qf(j)) > 0.02*abs(qf(j)), 1, 'last');
        if isempty(last),      m.settle_time(j) = 0;
        elseif last == N,      m.settle_time(j) = Inf;
        else,                  m.settle_time(j) = t(last+1); end
        m.overshoot_pct(j) = max(0, (max(y) - qf(j)) / qf(j)) * 100;
    end
    m.qfinal_deg = rad2deg(qf);
end