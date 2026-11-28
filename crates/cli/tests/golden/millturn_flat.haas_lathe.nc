%
O00001
N10 (millturn_flat.lathe)
N20 G21 G18 G40 G80
(GENERIC OUTPUT: no machine profile.)
(Not checked against any machine.)
(Review before running. Use at operator's discretion.)
N30 G18
N40 G98
N50 (toolpath od_flat)
N60 T0101
N70 M154
N80 G28 H0.
N90 G0 X44. Z-10. C90.
N100 M14
N110 P1800 M133
N120 G19
N130 G1 X44. Y-12.718 Z-10. F120
N140 X36. Z-10.
N150 X36. Y12.718 Z-10.
N160 G0 X44. Z-10.
N170 X44. Y0. Z-10.
N180 M135
N190 M15
N200 G18
N210 M155
N220 G53 G0 X0
N230 G53 G0 Z0
N240 M30
%
