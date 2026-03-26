syms t real

xd = [0.4*t;
      0.4*sin(pi*t);
      0.6*cos(pi*t)];

b1d = [cos(pi*t);
       sin(pi*t);
       0];
 % xd = [0;
 %       0;
 %       0.];
 % 
 % b1d = [1;
 %        0;
 %        0];
xd_1dot = diff(xd,t);
xd_2dot = diff(xd_1dot,t);
xd_3dot = diff(xd_2dot,t);
xd_4dot = diff(xd_3dot,t);

b1d_1dot = diff(b1d,t);
b1d_2dot = diff(b1d_1dot,t);

matlabFunction(xd,b1d,xd_1dot,xd_2dot,xd_3dot,xd_4dot,b1d_1dot,b1d_2dot, ...
    'File','trajectory_auto', ...
    'Vars',t);