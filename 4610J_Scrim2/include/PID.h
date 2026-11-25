#pragma once

// Generalized PID (2.1.1): target-agnostic -- callers compute their own error
// each loop and feed it to compute(). Exit behavior is built in through
// settle_error / settle_time / timeout (timeout = 0 disables the time limit).
class PID {
public:
    float error = 0;                // Current calculated error (target - current position/angle)
    float kp = 0.8;                   // Proportional: increase if sluggish/stops short, cut in half if oscillating
    float ki = .05;                   // Integral: increase slightly for steady-state drift, 0 to disable windup risk
    float kd = .45;                   // Derivative: increase to suppress overshoot, decrease if jittery/sluggish
    float starti = 3.0;               // Error distance threshold where integral accumulation kicks in
    float settle_error = 0.4;         // Target error band width considered "at goal" (match sensor noise/slop)
    float settle_time = 50;          // Time in ms error must remain inside settle_error (e.g., 50-100ms)
    float timeout = 2500;              // Max safety time in ms before forcing exit (e.g., 2000-3000ms)
    
    // Internal state tracking don't manually tweak these live
    float accumulated_error = 0;    
    float previous_error = 0;       
    float output = 0;               
    float time_spent_settled = 0;   
    float time_spent_running = 0;   

    // Full constructor
    PID(float error, float kp, float ki, float kd, float starti, float settle_error, float settle_time, float timeout);

    // Simplified constructor
    PID(float error, float kp, float ki, float kd, float starti);

    // Call every loop tick with current error, returns power output
    float compute(float error);

    // Returns true if target is reached/settled or timeout expired
    bool is_settled();

    // Clears accumulated state so the controller can be reused for the next move.
    void reset();
};
















/*
Clear derivatives/integrals: 
Set $k_i = 0$, $k_d = 0$, starti = 0.Tune $k_p$: Raise $k_p$ until the mechanism oscillates stably back and forth across the target, then cut $k_p$ in half.Tune $k_d$: Raise $k_d$ until overshoot flattens out and the stop feels sharp. If you get high-frequency jitter/vibration, $k_d$ is too high.Tune $k_i$ & starti: Set starti to a tight error band (e.g., within 5–10% of target range). Raise $k_i gently until final drift/deadband error closes to zero.Call reset(): Always invoke reset() before starting a new movement profile so stale accumulated_error doesn't throw off initial power.*/


/*
What to watch for
Stops short / takes too long to reach target → increase kp
Overshoots and oscillates → decrease kp or increase kd
Feels jittery near the target → decrease kd
Moves well initially but crawls/stalls near the target → consider a small ki

*/