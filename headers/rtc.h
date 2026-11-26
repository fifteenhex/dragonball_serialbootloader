/*
 * MC68VZ328 real-time clock (MC68VZ328 User's Manual, chapter 13)
 */
#ifndef RTC_H
#define RTC_H

#define RTCTIME		0xFFFFFB00
#define RTCALRM		0xFFFFFB04
#define WATCHDOG	0xFFFFFB0A
#define RTCCTL		0xFFFFFB0C
#define RTCISR		0xFFFFFB0E
#define RTCIENR		0xFFFFFB10
#define STPWCH		0xFFFFFB12
#define DAYR		0xFFFFFB1A
#define DAYALARM	0xFFFFFB1C

#define WATCHDOG_EN	0x0001
#define WATCHDOG_ISEL	0x0002
#define WATCHDOG_INTF	0x0080

#endif
