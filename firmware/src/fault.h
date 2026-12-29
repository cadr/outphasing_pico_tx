// HardFault handler with a reset breadcrumb (fault.c): any HardFault, including a
// stack overflow caught by the MSPLIM stack guards, forces an immediate watchdog
// reset; the next boot prints a NOTE naming the core and the fault.
#ifndef FAULT_H
#define FAULT_H

#include <stdbool.h>
#include <stdint.h>

void fault_capture(void);          // at boot, before anything else: take and clear the record
void fault_print_note(void);       // "NOTE: last reset was forced by the HardFault handler: ..."

#endif
