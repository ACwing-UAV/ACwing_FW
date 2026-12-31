function testMagCalib()
%TESTMAGCALIB  calibMagAxes and magCheck on a synthetic log: map, offset and sign of the field.
%   Run in this folder, in MATLAB or Octave.

here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..', 'FiltersComparison', 'IEKF_originalVersion'), fullfile(here, '..', 'MagCalib'));
M = diag([-1 1 1]);  h = [-20; 35; 8];              % left-handed, as the real sensor
fs = 240; N = 30*fs; t = (0:N-1)/fs;
w = [0.9*sin(0.5*t); 0.7*cos(0.31*t); 1.1*sin(0.23*t + 1)]; w(:, t < 2) = 0;
B = [20; 0; -40]; R = eye(3); mb = zeros(3,N); acc = zeros(3,N);
for k = 1:N
    if k > 1, R = R * expSO3(w(:,k)/fs); end
    mb(:,k) = R.' * B;  acc(:,k) = R.' * [0;0;1];
end
L = struct('seq', 0:N-1, 't_us', round(t*1e6), 'gyro', w, 'acc', acc, 'bias', zeros(3,N), ...
           'flags', 1 + 2*(mod(0:N-1, 5) == 0 | mod(0:N-1, 5) == 2), 'mag', M.' * (mb + h), 'init', []);
f = [tempname() '.mat'];
c = onCleanup(@() delete(f));

save(f, 'L');                                        % raw field
out = calibMagAxes(f);
assert(isequal(out.M, M) && max(abs(out.hardIronBody - h)) < 0.2 && out.ratio > 3);
assert(abs(out.dip - atan2d(40, 20)) < 1);

out = calibMagAxes(f, [], [], [], -60);              % wrong hemisphere: the opposite map, with a warning
assert(isequal(out.M, -M) && max(abs(out.hardIronBody + h)) < 0.2);

L.mag = -mb; save(f, 'L');                           % firmware 0.49 and older: every sign reversed
out = magCheck(f);
assert(strcmp(out.verdict, 'reversed'));
out = calibMagAxes(f, [], -M, -h);
assert(isequal(out.M, M) && max(abs(out.hardIronBody - h)) < 0.2);

L.mag = mb; save(f, 'L');
out = magCheck(f);
assert(strcmp(out.verdict, 'ok'));
fprintf('\ntestMagCalib: passed\n');
end
