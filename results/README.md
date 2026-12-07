# Results and verification

The CSV tables contain rounded simulation results transcribed from the October 2026 EC380 assignment report (Tables 5 and 6). The nominal row also appears in Table 4.

As part of portfolio preparation, an independent AI-assisted JavaScript implementation of the same forward-Euler recurrence was evaluated. It reproduced the peak altitude, overshoot, settling time and final tracking error for the three mass cases, as well as the persistent-wind errors and terminal thrust to the displayed precision. The pulse-wind deviation from the nominal trajectory was independently recalculated as 0.0181699 m (0.0182 m rounded).

These checks validate the numerical recurrence in the tested scenarios, not physical flight performance. The author subsequently executed the extracted MATLAB script locally in December 2026. The uploaded [console log](simulation_output.txt) and six PNG figures document that run and reproduce the reported numerical results. The original CSV tables remain unchanged. No physical drone was built or flown in this work.
