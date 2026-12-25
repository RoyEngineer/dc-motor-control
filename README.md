# DC motor speed control under sensor noise

**How much voltage activity buys a smaller tracking error?** In 100 paired simulations, PSO tuning reduced median integrated absolute error by **4.5%** relative to the baseline PID. Median total voltage variation increased by **94.2%**. The single-move MPC used the smoothest voltage commands and took longer to settle.

[Technical report (PDF)](report.pdf) · [Two-minute demo (MP4)](demo.mp4) · [MATLAB study](study.m) · [Simulink model](MotorLoop.slx)

![Applied voltage over a 0.6 second window with identical measurement noise](noise.png)

| Controller | Nominal settling time | Median noisy IAE | Median noisy voltage variation |
|---|---:|---:|---:|
| Filtered PID | 0.49 s | 0.23703 rad | 724.74 V |
| PSO-PID | 0.44 s | 0.22648 rad | 1407.21 V |
| Single-move MPC | 0.84 s | 0.28984 rad | 59.09 V |

The 2% settling times come from S01. The medians come from [100 new noise sequences](noise.csv) shared by the three controllers. Voltage variation sums absolute increments over six seconds and depends on the sample rate. It cannot measure energy consumption.

## Load rejection

![Speed response to a load applied at 2 seconds and removed at 4 seconds](load.png)

The PSO training case uses a 0.04 N·m pulse. The optimized controller recovers faster here. On a separate 12 V test, the difference between the largest and smallest IAE falls below 1% of baseline IAE. The supply limits what higher gains can achieve.

## Reproduce

Open the repository in MATLAB R2025b with Control System Toolbox. Running the study replaces the generated CSV files. Simulink is needed only for the model check.

~~~matlab
study
out = sim('MotorLoop');
T = readtable('S02.csv');
assert(max(abs(out.omega - T.PSO)) < 1e-8)
~~~

To regenerate the standalone PSO-PID load test, close MotorLoop and run **build_model**. This overwrites MotorLoop.slx. MATLAB implements all three controllers. The Simulink cross-check covers only PSO-PID in S02.

- **study.m** uses 10 ms samples, exact zero-order hold, conditional integration and fixed random seeds (241 for tuning, 812 for scenarios, 440 for additional noise). The scalar MPC solution requires no optimization toolbox.
- **metrics.csv** contains 327 controller runs. S01–S08 cover step response, training pulse, sinusoidal tracking, noise, resistance, inertia, reduced voltage and delay. S09 contains 100 parameter pairs. S10 combines load, uncertainty, delay and noise.
- **S01.csv through S10.csv** store the first trial of each scenario. Columns with u and a prefixes give applied volts and armature amps. Speed is in rad/s. The batchSeconds field includes MATLAB overhead and is shared across a batch. It cannot establish real-time feasibility.
- **gains.csv** lists PID then PSO-PID, with columns Kp, Ki, Kd and Tf. **convergence.csv** records the best objective per iteration.
- **python verify.py** recomputes IAE and TV from the stored traces and checks paired results using the Python standard library.
- **python visuals.py** renders the figures and silent video with ReportLab, Pillow, Poppler (pdftoppm), Times New Roman and FFmpeg. Set FONT_REGULAR to the Times New Roman .ttf path outside Windows. Use --figures-only to skip video rendering. The report uses the vector files [load.pdf](load.pdf) and [noise.pdf](noise.pdf). Run **pdflatex report.tex** twice with IEEEtran to rebuild the report. Narrative values in the report and video describe the supplied run and require updating if the experiment changes.

## Scope

This simulation uses the [University of Michigan CTMS motor](https://ctms.engin.umich.edu/CTMS/index.php?example=MotorSpeed&section=SystemModeling). Only PSO-PID received an offline swarm search. The comparison uses one swarm seed, a restricted MPC horizon and an ideal drive without current or thermal protection. The results do not establish hardware performance or a universal controller ranking.
