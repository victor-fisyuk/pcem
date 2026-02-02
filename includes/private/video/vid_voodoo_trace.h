#ifndef _VID_VOODOO_TRACE_H_
#define _VID_VOODOO_TRACE_H_

#include <stdint.h>

extern int voodoo_trace_enabled;

void voodoo_trace_write(uint32_t addr, uint32_t data, uint32_t mask);
void voodoo_trace_read(uint32_t addr, uint32_t data, uint32_t mask);
void voodoo_trace_reset(void);
void voodoo_trace_close(void);

#endif /* _VID_VOODOO_TRACE_H_ */
