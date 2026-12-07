# Results and verification

The CSV tables contain rounded simulation results transcribed from the October 2026 EC380 assignment report (Tables 5 and 6). The nominal row also appears in Table 4.

As part of portfolio preparation, an independent AI-assisted JavaScript implementation of the same forward-Euler recurrence was evaluated. It reproduced the peak altitude, overshoot, settling time and final tracking error for the three mass cases, as well as the persistent-wind errors and terminal thrust to the displayed precision. The pulse-wind deviation from the nominal trajectory was independently recalculated as 0.0181699 m (0.0182 m rounded).

These checks validate the numerical recurrence in the tested scenarios, not physical flight performance. The extracted MATLAB script itself has not yet been executed as part of this portfolio preparation. Run it locally to regenerate the original six plots and console output. No physical drone was built or flown in this work.
