#!/usr/bin/env python3
"""Writes declination_table.h from the World Magnetic Model (WMM, public domain). Run again every five years.

    pip install pygeomag
    python3 gen_declination.py 2027.5 > declination_table.h        # the middle of the years it will be used
"""
import sys
from pygeomag import GeoMag

STEP, LAT = 10, 70


def model(year):
    g = GeoMag(coefficients_file="wmm/WMM_2025.COF")
    return lambda lat, lon: g.calculate(glat=lat, glon=lon, alt=0, time=year).d


def main():
    year = float(sys.argv[1])
    decl = model(year)
    rows = [[round(10 * decl(la, lo)) for lo in range(-180, 180, STEP)] for la in range(-LAT, LAT + 1, STEP)]
    print(f"""/* Made by gen_declination.py: do not edit. WMM 2025, date {year}, height 0. Declination in 0.1 deg, + = the compass
 * points east of the true north. Rows: latitude -{LAT} .. {LAT}, columns: longitude -180 .. 170, step {STEP} deg. */
#ifndef DECLINATION_TABLE_H
#define DECLINATION_TABLE_H
#include <stdint.h>
#define DECL_STEP {STEP}
#define DECL_LAT  {LAT}
#define DECL_ROWS {len(rows)}
#define DECL_COLS {len(rows[0])}
static const int16_t k_decl[DECL_ROWS][DECL_COLS] = {{""")
    for r in rows:
        print("    { " + ", ".join(str(v) for v in r) + " },")
    print("};\n#endif")


if __name__ == "__main__":
    main()
