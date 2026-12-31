# 5. Verification

Known-truth checks first: the vehicle, wind, path, controllers, limits, scores and figure helpers are tested against answers that do not come from the code under test. The experiment scripts themselves are covered by the run check only. The tests are in `tests/` (`matlab.unittest`) and run with every `run_all` and on every push.

| Test class | Test | Known truth it checks |
| --- | --- | --- |
| TestVehicle | hoverIsAnEquilibrium | at hover thrust every derivative is zero |
| | allocationGivesThrustAndTorques | the allocation matrix is invertible, and the dynamics turn its thrust and torques into the expected linear and angular accelerations |
| | torqueFreeBodyKeepsEnergyAndMomentum | with no rotor turning, a spinning body keeps its rotational energy and its angular momentum in the world frame, and RK4 agrees with `ode45` |
| | motorFollowsFirstOrderLag | a speed-up step against the exponential with the up time constant, and a slow-down step with the down time constant |
| | handLinearisationMatchesNumericalJacobian | the hand-derived hover model against a numerical Jacobian of the nonlinear model |
| TestWind | gustHasTheOneMinusCosineShape | the gust at chosen times against the formula |
| | drydenFiltersHaveVarianceSigmaSquared | the stationary variance of each continuous and discretised filter equals `sigma^2` |
| | drydenFiltersFollowTheMilSpectra | `|H(j omega)|^2` of each filter equals the MIL-F-8785C spectrum at nine frequencies (relative 1e-9) |
| | generatedTurbulenceHasTheMilSpectrum | the averaged periodogram of 10 hours of generated vertical turbulence is within 20 % of the spectrum in three bands |
| | generatedVerticalTurbulenceHasTheRightSpread | the spread of a long generated record against `sigma_w` |
| | noTurbulenceWithoutSeed, sameSeedSameWind | still air without a seed; one seed always gives the same wind |
| TestTrajectory | startsAtRest | zero speed, acceleration and jerk at the start |
| | derivativesAgreeWithFiniteDifferences | the analytic derivatives against finite differences |
| | feedforwardAtRestIsHover | at rest the feedforward is the hover thrust on every motor |
| | feedforwardAloneFliesThePathBriefly | the feedforward alone, in still air, keeps the vehicle near the path for a short time |
| | stressRuleFindsTheTargetShare | the lap period found by bisection gives the wanted peak motor share |
| TestRiccati | textbookExample79VerticalGain | the vertical gain of Astrom and Murray's Example 7.9 from the closed form |
| | altitudeAndYawGainsMatchClosedForm | this vehicle's altitude and yaw gains against the double-integrator closed form |
| | discreteSolutionSatisfiesItsEquation | the residual of the discrete Riccati equation |
| | discreteTendsToContinuous | the discrete gain approaches the continuous one as the sample time shrinks |
| | motorInputDesignIsTheSameController | the design on motor thrusts equals the design on thrust and torques |
| TestControllers | pidPolesAreWherePlaced | the gain formulas put the position loop's poles where they were placed (on that loop's own model; the poles of the whole design are tabulated in `reports/design/closed_loop_poles.csv`) |
| | mpcEqualsLqrWhenNoBoundIsActive | the MPC's first move equals the LQR command when no bound is active |
| | mpcKeepsEveryMotorInsideItsRange | every MPC command stays within `[0, f_max]` when bounds are active |
| | everyControllerRecoversToHover | from 0.3 m east and 0.2 m low, each controller returns to within 5 cm of hover in 6 s |
| | desaturationKeepsPriorities | the desaturation keeps roll and pitch torque before yaw and always lands inside the range |
| TestMetrics | scoreUsesItsOwnTimeWindows | the scores of a ten-step flight worked out by hand |
| | pairedIntervalOfEqualDifferencesIsAPoint, pairedIntervalHasTheWidthOfTheStandardError | the bootstrap interval is a point for equal differences, and close to 1.96 standard errors for 1 to 100 |
| | wilsonIntervalMatchesKnownValues | the interval of a share for 5 of 10 and 0 of 300 |
| | flightMarksLimitsAndCutsAndFreezesTheIntegral | five known motor commands give the known limit and cut marks, and the integral stands still at a limit |
| TestResume | freshCopyFliesEverythingAgain, interruptedRunGoesOn, changedCodeOrForceFliesAgain, tableMissingFromTheCheckpointIsNotOurs | saved flights are deleted or kept as they should be |
| | stepAfterAFailedOneIsNotMarkedDone, startingAStepRemovesItsMarkerAndTheSavedCopy | a step that may have read incomplete tables, or was interrupted, runs again |
| | settingsChangeTheFlightHashAndDrawingDoesNot | which files decide whether flights are flown again |
| TestReport | resizeGivesTheExactSize, resizeKeepsAFlatColour, paletteFitsAGifAndHoldsTheStyleColours, paletteKeepsExtraColours, poseMatrixPlacesAndFlattensTheModel, spinAndArrowMatrices | the figure helpers that need no display |
| TestReport | digestsMatchKnownValues, colladaReaderAppliesNodesUnitAndMaterials, sdfPoseTurnsRollThenPitchThenYaw, sdfModelPlacesEveryVisual | the file hashes (against known MD5, SHA-256 and git values) and the readers of the simulator model's files, on small files the tests write: nested node transforms, units, up axis, material colours and textures, pose order, mesh scale and which parts turn with which rotor |

The tolerance of each check is in its test and, where it is not rounding error, the reason is in a comment.

## Smoke runs

Before the full run, `run_all('quick')` runs every step on tuning seeds only (seeds 1 and 2), so the scoring seeds stay unseen. The smoke runs check that every step works and found two things that changed the plan: on the normal path no motor reached its limit, which led to the stress case ([DECISIONS](DECISIONS.md) D15), and at 0.95 of the limit the motors still did not saturate, which set the headline at 1.00. The first two smoke runs came before this rule and flew seeds 101 and 102 from the first scoring block, so the scoring seeds were moved to 201 to 230 before the full run (D12). Smoke-run numbers are not results and are not reported.

## Run check

Every run ends with `run_check.txt` next to its results and a last log line `RUN CHECK: PASS` or `RUN CHECK: FAIL`. It checks that every step finished, every test passed, every expected table, figure and README picture exists (the animation under 8 MB, the social preview at 1280 x 640), and two known truths of the still-air flight: no motor command reaches a limit, and the MPC's RMSE equals the LQR's to 1e-9 m, because with no bound active the two give the same command. It also reports how often `quadprog` returned no solution.

The results of the full run's test step are in `reports/tests/test_results.csv`.
