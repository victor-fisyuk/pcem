#include <stdio.h>
#include <stdint.h>
#include "ibm.h"
#include "vid_voodoo_regs.h"
#include "vid_voodoo_trace.h"

#define TRACE_FILENAME "voodoo_trace.txt"

int voodoo_trace_enabled = 0;
static FILE *trace_file = NULL;

static void voodoo_trace_init(void) {
        pclog("voodoo_trace_init\n");
        trace_file = fopen(TRACE_FILENAME, "w");
        if (trace_file) {
                fprintf(trace_file, "# Voodoo PCI trace\n");
                fprintf(trace_file, "# Format: PCI WRITE ADDR DATA MASK or PCI READ ADDR DATA MASK\n");
                fflush(trace_file);
        }
}

static int voodoo_trace_ensure_file(void) {
        if (!voodoo_trace_enabled)
                return 0;

        if (!trace_file) {
                voodoo_trace_init();
                if (!trace_file)
                        return 0;
        }

        return 1;
}

void voodoo_trace_write(uint32_t addr, uint32_t data, uint32_t mask) {
        if (!voodoo_trace_ensure_file())
                return;

        fprintf(trace_file, "PCI WRITE 0x%08x 0x%08x 0x%08x\n", addr, data, mask);
}

void voodoo_trace_read(uint32_t addr, uint32_t data, uint32_t mask) {
        /* Skip status register - polled frequently, would flood trace */
        if ((addr & 0x3fc) == SST_status)
                return;

        if (!voodoo_trace_ensure_file())
                return;

        fprintf(trace_file, "PCI READ  0x%08x 0x%08x 0x%08x\n", addr, data, mask);
}

void voodoo_trace_reset(void) {
        pclog("voodoo_trace_reset\n");
}

void voodoo_trace_close(void) {
        pclog("voodoo_trace_close\n");
        if (trace_file) {
                fclose(trace_file);
                trace_file = NULL;
        }
}
