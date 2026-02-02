#ifndef VID_VOODOO_FPGA_BRIDGE_H
#define VID_VOODOO_FPGA_BRIDGE_H

#include <stdint.h>
#include <stdio.h>

/* Magic number to identify bridge instances vs regular voodoo_t */
#define VOODOO_FPGA_BRIDGE_MAGIC 0x46504741  /* "FPGA" */

/* Forward declaration */
struct mem_mapping_t;

/* Bridge state structure
 * Note: The full structure is defined in the .c file to avoid header dependencies.
 * Only the magic field is checked for type identification.
 */
typedef struct voodoo_fpga_bridge_t {
        uint32_t magic;          /* Must be VOODOO_FPGA_BRIDGE_MAGIC - MUST BE FIRST */
        /* Other fields defined in implementation */
} voodoo_fpga_bridge_t;

/* Initialization/cleanup */
void *voodoo_fpga_bridge_init(void);
void voodoo_fpga_bridge_close(void *p);

/* Type check - returns 1 if p is a bridge instance, 0 otherwise */
int voodoo_fpga_bridge_is_instance(void *p);

/* PCI read/write forwarded to FPGA testbench */
uint32_t voodoo_fpga_bridge_readl(uint32_t addr, void *p);
void voodoo_fpga_bridge_writel(uint32_t addr, uint32_t val, void *p);
uint16_t voodoo_fpga_bridge_readw(uint32_t addr, void *p);
void voodoo_fpga_bridge_writew(uint32_t addr, uint16_t val, void *p);

/* PCI configuration space access */
uint8_t voodoo_fpga_bridge_pci_read(int func, int addr, void *p);
void voodoo_fpga_bridge_pci_write(int func, int addr, uint8_t val, void *p);

/* Status info for PCEm status display */
void voodoo_fpga_bridge_add_status_info(char *s, int max_len, void *p);

#endif /* VID_VOODOO_FPGA_BRIDGE_H */
