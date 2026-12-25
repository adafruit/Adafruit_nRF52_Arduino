/*
  Copyright (c) 2014 Arduino.  All right reserved.

  This library is free software; you can redistribute it and/or
  modify it under the terms of the GNU Lesser General Public
  License as published by the Free Software Foundation; either
  version 2.1 of the License, or (at your option) any later version.

  This library is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
  See the GNU Lesser General Public License for more details.

  You should have received a copy of the GNU Lesser General Public
  License along with this library; if not, write to the Free Software
  Foundation, Inc., 51 Franklin St, Fifth Floor, Boston, MA  02110-1301  USA
*/

#ifndef _WIRING_CONSTANTS_
#define _WIRING_CONSTANTS_

#ifdef __cplusplus
extern "C"{
#endif // __cplusplus

#define LOW             (0x0)
#define HIGH            (0x1)

#define INPUT                 (0x0)
#define OUTPUT                (0x1)
#define INPUT_PULLUP          (0x2)
#define INPUT_PULLDOWN        (0x3)
#define INPUT_PULLUP_SENSE    (0x4)
#define INPUT_PULLDOWN_SENSE  (0x5)
#define INPUT_SENSE_HIGH      (0x6)
#define INPUT_SENSE_LOW       (0x7)
#define OUTPUT_S0S1           OUTPUT
#define OUTPUT_H0S1           (0x8)
#define OUTPUT_S0H1           (0x9)
#define OUTPUT_H0H1           (0xA)
#define OUTPUT_D0S1           (0xB)
#define OUTPUT_D0H1           (0xC)
#define OUTPUT_S0D1           (0xD)
#define OUTPUT_H0D1           (0xE)

#define PI 3.1415926535897932384626433832795
#define HALF_PI 1.5707963267948966192313216916398
#define TWO_PI 6.283185307179586476925286766559
#define DEG_TO_RAD 0.017453292519943295769236907684886
#define RAD_TO_DEG 57.295779513082320876798154814105
#define EULER 2.718281828459045235360287471352

#define SERIAL  0x0
#define DISPLAY 0x1

enum BitOrder {
	LSBFIRST = 0,
	MSBFIRST = 1
};

// moved to WInterrupts.h
////      LOW 0
////      HIGH 1
//#define CHANGE 2
//#define FALLING 3
//#define RISING 4
//
//#define DEFAULT 1
//#define EXTERNAL 0

// Kept for sketches only: lwIP has its own err_t, so leave the name to it when the build can include err.h, either
// as stock lwIP or from the lwIP Arduino library. The core and bundled libraries must use uint32_t instead.
#if !__has_include(<lwip/err.h>) && !__has_include(<lwip/include/lwip/err.h>)
typedef uint32_t err_t;
#endif

enum
{
  ERROR_NONE = 0
};

#ifdef __cplusplus
} // extern "C"
#endif // __cplusplus

#endif /* _WIRING_CONSTANTS_ */
