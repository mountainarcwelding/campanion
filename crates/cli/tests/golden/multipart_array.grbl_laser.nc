(job)
G21
G90
G17
M4 S0
(GENERIC OUTPUT: no machine profile.)
(Not checked against any machine.)
(Review before running. Use at operator's discretion.)
(toolpath cut)
(tool 1)
G0 X0.7 Y4.8
M4 S800
G3 X0.9 Y5 I0 J0.2 F300
G1 X0.9 Y9
G2 X1 Y9.1 I0.1 J0
G1 X9 Y9.1
G2 X9.1 Y9 I0 J-0.1
G1 X9.1 Y1
G2 X9 Y0.9 I-0.1 J0
G1 X1 Y0.9
G2 X0.9 Y1 I0 J0.1
G1 X0.9 Y5
G3 X0.7 Y5.2 I-0.2 J0
M5
(toolpath cut)
(tool 1)
G0 X20.7 Y4.8
M4 S800
G3 X20.9 Y5 I0 J0.2
G1 X20.9 Y9
G2 X21 Y9.1 I0.1 J0
G1 X29 Y9.1
G2 X29.1 Y9 I0 J-0.1
G1 X29.1 Y1
G2 X29 Y0.9 I-0.1 J0
G1 X21 Y0.9
G2 X20.9 Y1 I0 J0.1
G1 X20.9 Y5
G3 X20.7 Y5.2 I-0.2 J0
M5
M30
