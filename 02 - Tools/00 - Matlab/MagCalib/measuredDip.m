function dip = measuredDip(m, acc)
%MEASUREDDIP  Angle of the magnetic field below the horizon (deg), mean over the samples.
%
%   dip = measuredDip(m, acc)     m, acc: 3xN in body axes
%
%   acc points up at rest; in slow rotations its mean error is small.

ok  = all(isfinite(m), 1) & sqrt(sum(acc.^2, 1)) > 0.5;
m   = m(:,ok);  acc = acc(:,ok);
up  = sum(m .* acc, 1) ./ (sqrt(sum(m.^2, 1)) .* sqrt(sum(acc.^2, 1)));
dip = -asind(max(-1, min(1, mean(up))));
end
