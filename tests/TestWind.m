classdef TestWind < matlab.unittest.TestCase
    %TESTWIND  1-cosine gust shape and Dryden turbulence statistics.

    properties
        C
    end

    methods (TestClassSetup)

        function setup(tc)
            root = fileparts(fileparts(mfilename('fullpath')));
            addpath(fullfile(root, 'src'));
            tc.C = quadwind.util.config();
        end

    end

    methods (Test)

        function gustHasTheOneMinusCosineShape(tc)
            G = struct('start_s', 12, 'rise_s', 1, 'hold_s', 3, 'fall_s', 1, 'amplitude', 9);
            t = [11.99, 12, 12.5, 13, 15, 16.5, 17, 20];
            expected = [0, 0, 4.5, 9, 9, 4.5, 0, 0];
            tc.verifyEqual(quadwind.wind.gust(t, G), expected, 'AbsTol', 1e-12);
        end

        function drydenFiltersHaveVarianceSigmaSquared(tc)
            % The spectra integrate to sigma^2; with white noise of intensity pi the
            % stationary variance of each filter must be exactly sigma^2.
            D = quadwind.wind.dryden_params(tc.C.wind, 'moderate');
            names = {'u', 'v', 'w'};
            for a = 1:3
                F = quadwind.wind.dryden_filter(D.sigma(a), D.L(a), D.V, names{a});
                n = size(F.A, 1);
                P = reshape(-(kron(eye(n), F.A) + kron(F.A, eye(n))) \ ...
                    reshape(F.B * F.q * F.B', [], 1), n, n);
                tc.verifyEqual(F.C * P * F.C', D.sigma(a)^2, 'RelTol', 1e-9);
                [~, ~, Pd] = quadwind.wind.discretise(F, 1e-3);
                tc.verifyEqual(F.C * Pd * F.C', D.sigma(a)^2, 'RelTol', 1e-6);
            end
        end

        function drydenFiltersFollowTheMilSpectra(tc)
            % With white noise of intensity pi, |H(j w)|^2 of each filter is its one-sided
            % spectrum per rad/s. It must equal the MIL-F-8785C forms
            % Phi_u = sigma^2 (2 L / (pi V)) / (1 + (L w / V)^2) and
            % Phi_v = Phi_w = sigma^2 (L / (pi V)) (1 + 3 (L w / V)^2) / (1 + (L w / V)^2)^2.
            D = quadwind.wind.dryden_params(tc.C.wind);
            names = {'u', 'v', 'w'};
            for a = 1:3
                F = quadwind.wind.dryden_filter(D.sigma(a), D.L(a), D.V, names{a});
                c = D.sigma(a)^2 * D.L(a) / (pi * D.V);
                for w = D.V / D.L(a) * logspace(-2, 2, 9)
                    H = F.C * ((1i * w * eye(size(F.A, 1)) - F.A) \ F.B);
                    x = D.L(a) * w / D.V;
                    if a == 1
                        phi = 2 * c / (1 + x^2);
                    else
                        phi = c * (1 + 3 * x^2) / (1 + x^2)^2;
                    end
                    tc.verifyEqual(abs(H)^2, phi, 'RelTol', 1e-9);
                end
            end
        end

        function generatedTurbulenceHasTheMilSpectrum(tc)
            % Averaged periodogram of a long generated record of the vertical turbulence
            % (300 segments of 120 s) against the one-sided spectrum, in three bands
            % around the corner frequency V / L_w.
            D = quadwind.wind.dryden_params(tc.C.wind);
            h = 0.05;
            segment = 2400;
            count = 300;
            W = quadwind.wind.make(tc.C.wind, 0, 3, segment * count * h, h);
            Y = fft(reshape(W.turb(3, 1:segment * count), segment, count));
            estimate = mean(abs(Y).^2, 2) * h / (pi * segment);
            w = 2 * pi * (0:segment - 1)' / (segment * h);
            x = D.L(3) * w / D.V;
            phi = D.sigma(3)^2 * D.L(3) / (pi * D.V) * (1 + 3 * x.^2) ./ (1 + x.^2).^2;
            for band = [0.3, 1, 3; 1, 3, 10] * D.V / D.L(3)
                sel = w >= band(1) & w < band(2);
                tc.verifyEqual(mean(estimate(sel)), mean(phi(sel)), 'RelTol', 0.2);
            end
        end

        function generatedVerticalTurbulenceHasTheRightSpread(tc)
            cfg = tc.C.wind;
            cfg.mean_wind_m_per_s = 5;
            D = quadwind.wind.dryden_params(cfg);
            W = quadwind.wind.make(cfg, 0, 7, 3000, 0.01);
            tc.verifyEqual(std(W.turb(3, :)), D.sigma(3), 'RelTol', 0.2);
        end

        function noTurbulenceWithoutSeed(tc)
            W = quadwind.wind.make(tc.C.wind, 6, NaN, 30, 1e-3);
            tc.verifyEqual(nnz(W.turb), 0);
            w = quadwind.wind.at(W, 14);
            tc.verifyEqual(w, W.mean + 6 * W.gustDir, 'AbsTol', 1e-12);
        end

        function sameSeedSameWind(tc)
            W1 = quadwind.wind.make(tc.C.wind, 3, 101, 5, 1e-3);
            W2 = quadwind.wind.make(tc.C.wind, 3, 101, 5, 1e-3);
            tc.verifyEqual(W1.turb, W2.turb);
        end

    end
end
