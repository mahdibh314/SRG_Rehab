function hp = haptic_params()
% HAPTIC_PARAMS  Parametres du signal haptique VIRTUEL (HYPOTHESES H29, absents du CdC).
hp.Kh       = [0.05 0.05];     % raideur de rendu [N.m/rad]
hp.Bh       = [0.005 0.005];   % amortissement de rendu [N.m.s/rad]
hp.tau_hmax = 0.04;            % saturation du signal affiche [N.m]
hp.Ts_p     = 0.02;            % capteur de pression virtuel : 50 Hz (CdC section 8)
end