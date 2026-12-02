function [A,B,C,D] = rwip_ss(p, Ts, k, Ra, signo_km)
It = p(1); bb = p(2); IR = p(3); bm = p(4); km = p(5);
a = k/It;  b = bb/It;
c = (bm*Ra + km^2)/(It*Ra);
r = (It + IR)/IR;
g = signo_km*km/(Ra*It);
A = [0 1 0; -a -b c; a b -c*r];
B = [0; -g; g*r];
C = [1 0 0];
D = 0;
end