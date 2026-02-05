function T = T_para_mdh(theta,d,a,alpha)
alpha=alpha/pi;
T=[cos(theta),-sin(theta),0,a;
    cospi(alpha)*sin(theta),cos(theta)*cospi(alpha),-sinpi(alpha),-d*sinpi(alpha);
    sinpi(alpha)*sin(theta),sinpi(alpha)*cos(theta),cospi(alpha),d*cospi(alpha);
    0,0,0,1];
end
