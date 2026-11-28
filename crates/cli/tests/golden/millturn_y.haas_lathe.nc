%
O00001
N10 (millturn_y)
N20 G21 G18 G40 G80
(GENERIC OUTPUT: no machine profile.)
(Not checked against any machine.)
(Review before running. Use at operator's discretion.)
N30 G18
N40 G98
N50 (toolpath across)
N60 T0101
N70 M154
N80 G28 H0.
N90 G0 X0. Z2. C30.
N100 G17
N110 X0. Y-4. Z2.
N120 P2500 M133
N130 G1 X0. Z-1. F180
N140 X-16. Z-1.
N150 X-16. Y4. Z-1.
N160 X16. Z-1.
N170 X16. Y-4. Z-1.
N180 X0. Z-1.
N190 G0 X0. Z2.
N200 M135
N210 G18
N220 M155
N230 G53 G0 X0
N240 G53 G0 Z0
N250 M30
%
