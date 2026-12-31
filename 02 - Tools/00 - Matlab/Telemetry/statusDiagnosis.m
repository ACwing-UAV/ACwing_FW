function msg = statusDiagnosis(S)
%STATUSDIAGNOSIS  Translates a STATUS packet into the first broken link of the chain
%   IMU -> interrupt -> bus -> FIFO -> compass -> calibration -> filter.
codes = containers.Map({-1,-2,-3,-4,-5}, ...
    {'bus error towards the LSM6DSV16X (wires, power)', ...
     'wrong LSM6DSV16X WHO_AM_I (right sensor?)', ...
     'compass behind the IMU does not answer', ...
     'time-out of the compass behind the IMU', ...
     'invalid arguments'});
if S.imu_init == 1
    msg = 'IMU: initialisation in progress or stuck';
elseif S.imu_init < 0
    msg = ['IMU: ' codes(S.imu_init)];
elseif S.irq_count == 0
    msg = 'IMU OK but no INT1 interrupts: INT1 wire (PE0)';
elseif S.bus_err > 0 && S.n_gyro == 0
    msg = 'Interrupts OK but FIFO reads fail: wires of the SPI';
elseif S.n_gyro == 0
    msg = 'Reads OK but no gyro data in the FIFO: FIFO configuration';
elseif S.n_mag == 0
    msg = 'Gyro/acc OK but no compass data: compass on I2C2 (PB10, PB11)';
elseif ~S.running
    msg = sprintf('Data OK, calibration %d/100: keep the board STILL (restarts if it moves)', S.calib_count);
else
    msg = 'Filter running: STATE packets should be arriving';
end
end
