#ifndef __TYPES_H
#define __TYPES_H

// IWDG1 and IWDG2 are macros defined elsewhere so use different names.
typedef enum {
	POR,
	M4_FAULT,
	M7_FAULT,
	M4_WATCHDOG_TRIG,
	M7_WATCHDOG_TRIG,
	M4_UPDATE,
	M7_UPDATE,
} bl_entry_cause_t;

#endif
