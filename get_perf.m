function perf = get_perf(env, general_K, general_L)

    krk = general_K' * env.R * general_K;
    A_cl = [env.A - env.B * general_K, env.B * general_K;
            env.zeros_Q, env.A - general_L * env.C];
    Q_cl = [env.Q + krk, -krk;
            -krk, krk];

    eigenvalue_K = eig(env.A - env.B * general_K);
    eigenvalue_L = eig(env.A - general_L * env.C);
    eigenvalues = [eigenvalue_K(:); eigenvalue_L(:)];

    if any(abs(eigenvalues) > 1)
        perf = env.outlier;
        return;
    end

    try
        general_S = dlyap(A_cl', Q_cl);
    catch
        perf = env.outlier;
        return;
    end
    try
        general_Omega = dlyap(A_cl, env.Y);
    catch
        perf = env.outlier;
        return;
    end

    perf_S = trace(general_S * env.Y);
    perf_Omega = trace(general_Omega * Q_cl);
    
    if abs(perf_S) > 1e4 || abs(perf_Omega) > 1e4
        perf = env.outlier;
        return;
    end

    if abs(perf_S - perf_Omega) < 1e-6
        perf = perf_S;
    else
        fprintf('perf_S = %f, perf_Omega = %f\n', perf_S, perf_Omega);
        error('error perf');
    end
end