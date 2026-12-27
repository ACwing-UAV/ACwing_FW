/**
 * @file  declination.h
 * @brief Magnetic declination at a place: the compass gives the magnetic north, the GNSS the true one. No HAL.
 */
#ifndef DECLINATION_H
#define DECLINATION_H

/** rad, + = the magnetic north is east of the true one. Bilinear in a table of the World Magnetic Model; beyond 70 deg of
 *  latitude the value at 70 deg, which can be wrong by tens of degrees */
float declination(float lat_deg, float lon_deg);

#endif /* DECLINATION_H */
