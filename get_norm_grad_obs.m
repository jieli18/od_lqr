function norm_grad_obs = get_norm_grad_obs(env, general_K, general_L)

    krk = general_K' * env.R * general_K;
    A_cl = [env.A - env.B * general_K, env.B * general_K;
            env.zeros_Q, env.A - general_L * env.C];
    Q_cl = [env.Q + krk, -krk;
            -krk, krk];

    eigenvalue_K = eig(env.A - env.B * general_K);
    eigenvalue_L = eig(env.A - general_L * env.C);
    eigenvalues = [eigenvalue_K(:); eigenvalue_L(:)];

    if any(abs(eigenvalues) > 1)
        norm_grad_obs = env.outlier;
        return;
    end

    try
        general_S = dlyap(A_cl', Q_cl);
    catch
        norm_grad_obs = env.outlier;
        return;
    end
    try
        general_Omega = dlyap(A_cl, env.Y);
    catch
        norm_grad_obs = env.outlier;
        return;
    end

    grad_obs = 2 * env.F_hat * general_S * A_cl * general_Omega * env.C_hat';
    norm_grad_obs = norm(grad_obs, 2);
end