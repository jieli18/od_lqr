function norm_grad_ctr = get_norm_grad_ctr(env, general_K, general_L)

    krk = general_K' * env.R * general_K;
    A_cl = [env.A - env.B * general_K, env.B * general_K;
            env.zeros_Q, env.A - general_L * env.C];
    Q_cl = [env.Q + krk, -krk;
            -krk, krk];

    eigenvalue_K = eig(env.A - env.B * general_K);
    eigenvalue_L = eig(env.A - general_L * env.C);
    eigenvalues = [eigenvalue_K(:); eigenvalue_L(:)];

    if any(abs(eigenvalues) > 1)
        norm_grad_ctr = env.outlier;
        return;
    end

    try
        general_S = dlyap(A_cl', Q_cl);
    catch
        norm_grad_ctr = env.outlier;
        return;
    end
    try
        general_Omega = dlyap(A_cl, env.Y);
    catch
        norm_grad_ctr = env.outlier;
        return;
    end

    diff = env.R * general_K * env.F_bar - env.B_hat' * general_S * A_cl;
    grad_ctr = 2 * diff * general_Omega * env.F_bar';

    norm_grad_ctr = norm(grad_ctr, 2);
end