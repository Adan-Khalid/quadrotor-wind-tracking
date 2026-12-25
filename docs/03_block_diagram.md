# 3. Block diagram

One closed loop, shared by all three controllers. Only the controller block changes.

```mermaid
flowchart LR
    T["Figure of eight<br/>+traj (p, v, a, jerk, snap)"] --> FF["Flatness feedforward<br/>attitude, rates, thrust, torques<br/>motor thrusts f_ff (N)"]
    FF --> C["Controller, 100 Hz<br/>PID, LQR or MPC<br/>+ctrl"]
    S["Full state<br/>p, v, q, ω, rotor speeds"] --> C
    C --> SAT["Motor limits<br/>0 ≤ f_k ≤ f_max (N)"]
    SAT --> M["Motors<br/>first-order lag<br/>τ up 12.5 ms, down 25 ms"]
    W["Wind<br/>mean + Dryden + 1-cosine gust<br/>+wind (m/s)"] --> P
    M --> P["Rigid body, RK4 at 1 kHz<br/>thrust, rotor drag, rolling moment<br/>+vehicle, +sim"]
    P --> S
    P --> SC["Scores<br/>RMSE, worst gust error,<br/>saturation share, compute time<br/>+metrics"]
```

| Block | Package | Inputs (units) | Outputs (units) | Rate |
|---|---|---|---|---|
| Figure of eight | `+traj` | time (s) | position (m) and its first four derivatives | precomputed at 100 Hz |
| Feedforward | `+traj` | path derivatives | attitude (rad), body rates (rad/s), thrust (N), torques (N m), motor thrusts (N) | precomputed at 100 Hz |
| Controller | `+ctrl` | state, reference | motor thrust commands (N) | 100 Hz, held between steps |
| Motor limits | `+sim` | commands (N) | limited commands (N), saturation flag | 100 Hz |
| Motors | `+vehicle` | rotor speed command (rad/s) | rotor speed (rad/s) | continuous, RK4 at 1 kHz |
| Wind | `+wind` | time (s), seed | air velocity in the world frame (m/s) | sampled at 1 kHz |
| Rigid body | `+vehicle`, `+sim` | rotor speeds, wind | position, velocity, attitude, body rates | RK4 at 1 kHz |
| Scores | `+metrics` | flight log | four scores per flight | after each flight |

The position integral used by all three controllers stops while any motor sits at a limit, so no controller winds up its integrator during the gust (DECISIONS D7).
