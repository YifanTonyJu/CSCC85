# PID Controller Auto-Tuning and Evaluation

## 1. Objective

The objective of this programming exercise is to implement and calibrate a PID controller that allows a simulated Mars rover to maintain a near-constant speed under different operating conditions.

The rover is affected by terrain elevation, gravity, rover mass, available engine torque, and changes in driving direction. The controller must continuously adjust the engine control input to minimize deviations from the target speed.

The controller uses the discrete PID equation:

    U = Kp * err + Ki * integral + Kd * der_err

where:

- `U` is the engine control input, limited to `[-1, 1]`.
- `err` is the target speed minus the current speed.
- `integral` is the accumulated speed error.
- `der_err` is the change in speed error between consecutive steps.
- `Kp`, `Ki`, and `Kd` are the proportional, integral, and derivative gains.

The goal is to identify gains that provide good overall performance across different simulation conditions rather than optimizing for only one specific scenario.

## 2. PID Controller Implementation

The PID controller was implemented in the designated section of the professor's original `Driving_around_MARS.m` program.

### 2.1 Speed Error

At each simulation step, the controller calculates the difference between the target speed and the magnitude of the current velocity:

```matlab
err = Tgt_speed - norm(v);
```

### 2.2 Integral Term

The integral term uses a fixed-length history of the most recent 100 speed errors:

```matlab
int_err = [int_err(2:end), err];
integral = sum(int_err);
```

The error history is initialized with zeros before the simulation loop:

```matlab
int_err = zeros(1, 100);
```

This implements a finite-window discrete approximation of the integral term.

### 2.3 Derivative Term

The derivative term is approximated using the difference between the current and previous errors:

```matlab
der_err = err - old_err;
old_err = err;
```

Before the simulation loop, the previous error is initialized as:

```matlab
old_err = Tgt_speed - norm(v);
```

### 2.4 Control Input

The PID control input is calculated as:

```matlab
U = Kp * err + Ki * integral + Kd * der_err;
```

The output is then limited to the range permitted by the simulation:

```matlab
U = max(-1, min(1, U));
```

The original simulation handles the delayed application of this control input to the rover's engine.

The controller uses differences and sums per simulation step, without introducing an additional time-step scaling factor.

## 3. Automated Testing Framework

To evaluate PID gains efficiently, a separate testing function, `Driving_around_MARS_Test.m`, was implemented.

The testing function reproduces the relevant controller and simulation dynamics without rendering the graphical interface at every step.

This allows many parameter combinations to be evaluated automatically.

### 3.1 Test Parameters

The testing framework supports different:

- Initial rover positions
- Target speeds
- Rover masses
- Maximum turning angles
- Maximum engine torques
- Random seeds
- PID gains

A specified random seed is used before each trial:

```matlab
rng(seed, 'twister');
```

This makes repeated trials reproducible under the same parameters and random seed.

### 3.2 Performance Metrics

The testing framework records the following metrics.

**Final RMS Error**

The RMS speed error over the final 26 recorded velocity samples, matching the indexing used in the original program:

    FinalRMS = sqrt(mean((V(end-25:end) - TargetSpeed).^2))

Although the original program describes this as the RMS over the past 25 steps, the actual indexing includes 26 samples.

**Steady-State RMS Error**

The RMS speed error over the second half of the simulation.

This provides an additional measure of sustained performance.

**Settling Steps Estimate**

An estimate based on whether the speed error remains within 0.5 m/s of the target speed.

This is an evaluation metric used by the automated testing framework, not a settling-time requirement specified by the professor.

**Oscillation Metric**

The average absolute difference between consecutive speed samples in the second half of the simulation.

This provides a simple measure of speed variation.

**Failure Status**

A trial is marked as failed if the rover leaves the map, the simulation cannot complete the requested number of steps, or the recorded speeds contain non-finite values.

### 3.3 Failure Handling

Failed trials receive the following fixed metric penalties:

| Metric           | Penalty |
| ---------------- | ------: |
| Final RMS        |       5 |
| Steady-state RMS |       5 |
| Settling steps   |     200 |
| Oscillation      |       1 |

These penalties are included in the mean metrics used to calculate evaluation scores.

The failure rate is also used as the primary sorting key when ranking candidates.

These evaluation rules were designed for the automated tuning process and were not specified by the professor.

## 4. Four-Stage Auto-Tuning Process

The PID gains were selected through a four-stage automated tuning process implemented in `PID_Auto_Tuning.m`.

All automated trials used 200 simulation steps.

Candidates were ranked first by failure rate and then by their stage-specific evaluation scores, both in ascending order.

### 4.1 Stage 1: Broad Grid Search

The first stage explored the following parameter ranges:

| Parameter | Range        | Step Size |
| --------- | ------------ | --------- |
| Kp        | 0.05 to 0.50 | 0.05      |
| Ki        | 0 to 0.010   | 0.001     |
| Kd        | 0.1 to 1.5   | 0.1       |

The total number of candidates was:

    10 * 11 * 15 = 1650

Each candidate was evaluated using 12 simulation scenarios and two random seeds:

    12 * 2 = 24 trials per candidate

The random seeds were:

    [1, 42]

The Stage 1 score was:

    Score = MeanFinalRMS

The 20 highest-ranked candidates were selected for Stage 2.

### 4.2 Stage 2: Local Fine Grid Search

The second stage performed a finer search around the 20 candidates selected in Stage 1.

For each candidate, a local neighborhood was generated using the following offsets:

| Parameter | Offset Range     | Step Size |
| --------- | ---------------- | --------- |
| Kp        | -0.02 to +0.02   | 0.01      |
| Ki        | -0.001 to +0.001 | 0.0005    |
| Kd        | -0.04 to +0.04   | 0.02      |

Each center generated up to:

    5 * 5 * 5 = 125 combinations

Parameter values were restricted to minimum values of 0.001 for Kp and Kd, and 0 for Ki.

Duplicate combinations were removed after rounding the parameter values to six decimal places.

The resulting search contained 1,425 unique candidate combinations.

Each candidate was evaluated using 12 scenarios and three random seeds:

    12 * 3 = 36 trials per candidate

The random seeds were:

    [1, 10, 42]

The Stage 2 score was:

    Score = 0.6 * MeanFinalRMS
          + 0.4 * MeanSteadyRMS

The 10 highest-ranked candidates were selected for Stage 3.

### 4.3 Stage 3: Comprehensive Screening

The third stage evaluated the 10 candidates selected in Stage 2.

Each candidate was tested using 12 scenarios and five random seeds:

    12 * 5 = 60 trials per candidate

The random seeds were:

    [1, 10, 42, 100, 2026]

A combined evaluation score was introduced:

    Score =
        0.4 * (MeanFinalRMS / 0.5)
      + 0.3 * (MeanSteadyRMS / 0.5)
      + 0.2 * (MeanSettlingSteps / 200)
      + 0.1 * (MeanOscillation / 0.5)

The fixed reference values were:

| Metric           | Reference Value |
| ---------------- | --------------: |
| Final RMS        |             0.5 |
| Steady-state RMS |             0.5 |
| Settling steps   |             200 |
| Oscillation      |             0.5 |

These reference values were kept unchanged between Stages 3 and 4.

The weights and reference values were selected as part of our tuning methodology rather than specified by the professor.

The five highest-ranked candidates were selected for Stage 4.

### 4.4 Stage 4: Robustness Evaluation

The final stage evaluated the five remaining candidates across a broader range of simulation conditions.

The parameters were:

| Parameter                   | Values                             |
| --------------------------- | ---------------------------------- |
| Initial position            | (0.3, 0.3), (0.5, 0.5), (0.7, 0.7) |
| Target speed (m/s)          | 5, 10, 15                          |
| Rover mass (kg)             | 20, 50, 80                         |
| Maximum turning angle (rad) | 0.005, 0.01, 0.02                  |
| Maximum engine torque (N·m) | 1.0, 1.5, 2.5                      |
| Random seed                 | 1, 10, 42, 100, 2026               |

The total number of trials per candidate was:

    3 * 3 * 3 * 3 * 3 * 5 = 1215

Each trial used 200 simulation steps.

The same normalized evaluation score from Stage 3 was used.

Candidates were sorted first by failure rate and then by evaluation score.

The highest-ranked candidate was selected as the final PID controller.

### 4.5 Summary of the Four Stages

| Stage     | Candidates | Trials per Candidate | Total Trials |
| --------- | ---------: | -------------------: | -----------: |
| Stage 1   |      1,650 |                   24 |       39,600 |
| Stage 2   |      1,425 |                   36 |       51,300 |
| Stage 3   |         10 |                   60 |          600 |
| Stage 4   |          5 |                1,215 |        6,075 |
| **Total** |            |                      |   **97,575** |

The candidate counts and trial totals above describe the recorded four-stage tuning process.

## 5. Selected PID Parameters

The final selected gains were:

    Kp = 0.16
    Ki = 0
    Kd = 0.42

Because Ki is zero, the selected controller is effectively a proportional-derivative (PD) controller.

The proportional term responds to the current speed error, while the derivative term responds to changes in that error.

The integral term was implemented and evaluated, but the final selection favored Ki = 0 based on overall performance in the tested conditions.

The gains were selected using the automated evaluation results rather than a single simulation run.

## 6. Comprehensive Testing Results

The selected controller was evaluated across 1,215 scenarios in Stage 4.

Each scenario used 200 simulation steps.

The recorded results were:

| Metric                |   Result |
| --------------------- | -------: |
| Total trials          |    1,215 |
| Failed trials         |        0 |
| Mean final RMS        | 0.371266 |
| Mean steady-state RMS | 0.354304 |
| Worst final RMS       | 7.878899 |
| Final RMS < 0.3       |   71.19% |
| Final RMS < 0.5       |   89.96% |

The original program describes RMS values below 0.5 as acceptable and values below 0.3 as very good.

The selected controller achieved a final RMS below 0.5 in approximately 90% of the tested trials.

However, the worst-case result indicates that the controller does not perform equally well under every operating condition.

## 7. Validation Using the Original Simulation

In addition to automated testing, the selected gains were validated using the original graphical simulation, `Driving_around_MARS.m`.

### 7.1 Initial GUI Validation

Eleven different test cases were evaluated using a fixed random seed and 200 simulation steps.

All eleven cases produced a final RMS below 0.5.

These tests provided an additional check that the automated testing framework and the original simulation produced consistent behavior.

For the standard scenario with random seed 42, the automated test and original simulation both produced a final RMS of 0.379214 after 200 steps.

### 7.2 Standard Scenario: 500 Steps

The following parameters were tested:

| Parameter             | Value      |
| --------------------- | ---------- |
| Initial position      | (0.5, 0.5) |
| Target speed          | 10 m/s     |
| Rover mass            | 50 kg      |
| Maximum turning angle | 0.01       |
| Maximum engine torque | 2.5        |
| Random seed           | 42         |

The final RMS after 500 steps was:

    0.404459

The controller maintained acceptable performance over this longer simulation.

### 7.3 High-Speed Scenario: 500 Steps

The following parameters were tested:

| Parameter             | Value      |
| --------------------- | ---------- |
| Initial position      | (0.3, 0.3) |
| Target speed          | 15 m/s     |
| Rover mass            | 80 kg      |
| Maximum turning angle | 0.02       |
| Maximum engine torque | 1.5        |
| Random seed           | 42         |

The final RMS after 500 steps was:

    0.066605

This scenario demonstrated very good performance, with the rover maintaining a speed close to the target value.

### 7.4 Final Program Validation

After the temporary 500-step limit was removed, the original continuous simulation loop was restored.

The program was run again using the selected PID gains and the standard scenario.

The program operated normally, and the observed RMS reached approximately:

    0.189341

The velocity plot showed the rover's speed fluctuating around the target of 10 m/s, without obvious sustained divergence during the observed interval.

This confirmed that the controller continued to operate normally after the original simulation loop was restored.

## 8. Integral Gain Comparison and Limitations

A difficult scenario was identified during longer simulation testing.

The parameters were:

| Parameter             | Value      |
| --------------------- | ---------- |
| Initial position      | (0.7, 0.7) |
| Target speed          | 5 m/s      |
| Rover mass            | 80 kg      |
| Maximum turning angle | 0.01       |
| Maximum engine torque | 2.5        |
| Random seed           | 42         |
| Simulation length     | 500 steps  |

With the selected gains:

    Kp = 0.16
    Ki = 0
    Kd = 0.42

the final RMS was:

    1.274637

This indicates that the controller can experience a sustained speed error under certain conditions.

### 8.1 Integral Gain Experiment

To investigate whether the integral term could improve this scenario, several small integral gains were tested while keeping Kp and Kd unchanged.

| Ki     | Final RMS |
| ------ | --------: |
| 0      |  1.274637 |
| 0.0005 |  4.460632 |
| 0.001  |  0.097025 |
| 0.005  |  2.233895 |

Ki = 0.001 substantially improved this particular scenario.

However, performance in one scenario was not considered sufficient to select the final controller.

### 8.2 Comprehensive Ki Comparison

An additional comparison was performed using the same 1,215 test conditions from Stage 4.

The compared controllers used:

    Kp = 0.16
    Kd = 0.42

Only Ki was changed.

| Metric                |   Ki = 0 | Ki = 0.001 |
| --------------------- | -------: | ---------: |
| Failed trials         |        0 |          0 |
| Mean final RMS        | 0.371266 |   0.481103 |
| Mean steady-state RMS | 0.354304 |   0.687690 |
| Worst final RMS       | 7.878899 |  15.800898 |
| Final RMS < 0.3       |   71.19% |     56.87% |
| Final RMS < 0.5       |   89.96% |     84.28% |

Although Ki = 0.001 improved the difficult 500-step scenario, it performed worse overall in the 1,215-trial comparison.

Therefore, Ki = 0 was retained.

The difficult scenario remains a known limitation of the selected controller.

Its exact physical cause was not determined by the experiments performed.

## 9. Conclusion

A discrete PID controller was implemented and calibrated using a four-stage automated tuning process.

The final selected parameters were:

    Kp = 0.16
    Ki = 0
    Kd = 0.42

The selected controller achieved a final RMS below 0.5 in 89.96% of the 1,215 comprehensive test trials.

No simulation failures were recorded in that evaluation.

Additional tests using the professor's original graphical simulation confirmed that the selected gains generally provide good speed control across a variety of tested conditions.

Although some difficult scenarios produced larger sustained errors, the selected gains provided better overall performance than the tested alternative with Ki = 0.001.

The final controller therefore prioritizes overall performance across the evaluated conditions rather than optimizing for a single scenario.
