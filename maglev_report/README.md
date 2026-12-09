# Analysis and Control Design of a Magnetic Levitation System (ECP Model 730)

ENGR 6131 – Linear Systems, Concordia University (Gina Cody School of Engineering and Computer Science)
Term project, submitted December 9, 2026, to Dr. Kash Khorasani.

**Team:** Yiorgio Mathioudakis (40351382), Nassiha Zoumarou-Wallis (40338305), Michael Burlachenko (40353937)\*

\*Michael Burlachenko was part of the project team but was absent for medical reasons.

## Project summary
Two levitated magnets on the ECP Model 730 apparatus are modelled, linearized about their operating point (magnet 1 at +2 cm, magnet 2 at −2 cm) and controlled using two approaches:

- **Classical:** PIDF controller with a prefilter (τ = 0.02 s), one loop per magnet.
- **Modern:** state feedback by pole placement (ζ = 0.7, ωn = √P ≈ 21.9 rad/s), with full-order and reduced-order observers.

The analysis covers the transfer matrix, controllability and observability, and the controllable, observable and Jordan canonical forms. The two designs are compared on step, square-wave and sinusoidal references, with sensor noise and a ±10% mass variation. A bonus comparison (Task 16) measures control smoothness: peak effort, slew, total variation, and RMS and peak acceleration.

## Environment
- MATLAB R2023a with the Control System Toolbox.
- Run on Concordia's ENCS computing servers over SSH.
- Simulink was not used: the graphical editor was impractical over the remote connection. All simulations are scripted with `lsim`.
- The loop block diagrams were drawn in LaTeX (TikZ) in `block_diagrams.tex`.

## Repository contents
- MATLAB scripts for each project task: model, open-loop analysis, classical design, state feedback, observers and the smoothness comparison.
- `task16_bonus_smoothness.m`: the Task 16 smoothness comparison, also listed in Appendix F of the report.
- `block_diagrams.tex`: source of the block diagrams (Figures 8, 12 and 14 of the report).
- Exported figures used in the report.

## Submitted version
The version submitted with the report is tagged `v1.0-submission`.