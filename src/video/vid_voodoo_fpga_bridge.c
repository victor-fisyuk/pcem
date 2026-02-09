/*
 * Voodoo FPGA Bridge
 *
 * Forwards all Voodoo PCI read/write operations to an external FPGA testbench
 * via shared memory ring buffer for high performance.
 */

#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include <fcntl.h>
#include <unistd.h>
#include <time.h>
#include <sys/mman.h>
#include "ibm.h"
#include "mem.h"
#include "pci.h"
#include "vid_voodoo_fpga_bridge.h"
#include <pcem/voodoo_fpga_bridge_protocol.h>

#define DEBUG_LOG_PATH "/tmp/voodoo_fpga_bridge.log"
#define DEBUG_LOG_ENABLED 0  /* Set to 1 to enable debug logging */

/* Debug log file */
static FILE *debug_log = NULL;

static void debug_log_init(void) {
#if DEBUG_LOG_ENABLED
        if (!debug_log) {
                debug_log = fopen(DEBUG_LOG_PATH, "w");
                if (debug_log) {
                        setvbuf(debug_log, NULL, _IONBF, 0);  /* Unbuffered */
                        fprintf(debug_log, "=== FPGA Bridge Debug Log ===\n");
                }
        }
#endif
}

static void debug_log_write(const char *fmt, ...) {
        va_list args;
        if (debug_log) {
                va_start(args, fmt);
                vfprintf(debug_log, fmt, args);
                va_end(args);
        }
}

/* 3dfx Voodoo Graphics PCI IDs */
#define VOODOO_VENDOR_ID  0x121a
#define VOODOO_DEVICE_ID  0x0001  /* Voodoo Graphics */

/* Internal full bridge structure (extends the public one) */
typedef struct voodoo_fpga_bridge_internal_t {
        uint32_t magic;          /* Must be VOODOO_FPGA_BRIDGE_MAGIC - MUST BE FIRST */

        /* Shared memory */
        voodoo_fpga_bridge_channel_t *channel;   /* Channel pointer */
        int channel_fd;              /* Shared memory file descriptor */

        /* Memory mapping (enabled/disabled based on PCI config from RTL) */
        mem_mapping_t mapping;   /* Memory mapping for MMIO */

        /* Cached PCI config values from RTL (for memory mapping control) */
        uint32_t pci_addr;       /* Cached memBaseAddr from RTL */
        int pci_enable;          /* Cached pci_enable from RTL */

        /* DAC detection is now handled by RTL (register_file.sv) */
        /* The RTL implements:
         *   - dacData write handling with manufacturer ID detection
         *   - fbiInit2 read remap when initEnable[2] is set
         * See rtl/register_file.sv SST_dacData case and fbiInit2 read logic */

        /* Cached status register (updated on each read) */
        uint32_t last_status;

        /* Statistics (reset each second like vid_voodoo.c) */
        uint64_t wr_count;       /* Writes per period */
        uint64_t rd_count;       /* Reads per period */
        uint64_t status_reads;   /* Status polls per period */
} voodoo_fpga_bridge_internal_t;

/* Forward declaration */
static void voodoo_fpga_bridge_recalc_mapping(voodoo_fpga_bridge_internal_t *bridge);

/* Update memory mapping based on pci_enable and pci_addr */
static void voodoo_fpga_bridge_recalc_mapping(voodoo_fpga_bridge_internal_t *bridge) {
        debug_log_write("recalc_mapping: pci_enable=%d pci_addr=0x%08x\n",
                        bridge->pci_enable, bridge->pci_addr);
        if (bridge->pci_enable && bridge->pci_addr) {
                /* pci_addr is already the 16MB-aligned base (only top byte is set) */
                debug_log_write("recalc_mapping: enabling at base=0x%08x\n", bridge->pci_addr);
                printf("FPGA Bridge: Enabling mapping at 0x%08x (size 0x01000000)\n", bridge->pci_addr);
                mem_mapping_set_addr(&bridge->mapping, bridge->pci_addr, 0x01000000);
                debug_log_write("recalc_mapping: mem_mapping_set_addr returned\n");
        } else {
                debug_log_write("recalc_mapping: disabling\n");
                printf("FPGA Bridge: Disabling mapping (enable=%d addr=0x%08x)\n",
                       bridge->pci_enable, bridge->pci_addr);
                mem_mapping_disable(&bridge->mapping);
        }
}

void *voodoo_fpga_bridge_init(void) {
        voodoo_fpga_bridge_internal_t *bridge = calloc(1, sizeof(voodoo_fpga_bridge_internal_t));
        if (!bridge)
                return NULL;

        /* Initialize debug log */
        debug_log_init();
        debug_log_write("voodoo_fpga_bridge_init() called\n");

        bridge->magic = VOODOO_FPGA_BRIDGE_MAGIC;
        bridge->channel_fd = -1;

        printf("Voodoo FPGA Bridge: Connecting to testbench...\n");
        printf("  Shared memory: %s\n", VOODOO_FPGA_BRIDGE_CHANNEL_NAME);

        /* Create shared memory (PCEm is the creator) */
        shm_unlink(VOODOO_FPGA_BRIDGE_CHANNEL_NAME);  /* Remove stale channel if exists */
        bridge->channel_fd = shm_open(VOODOO_FPGA_BRIDGE_CHANNEL_NAME, O_CREAT | O_RDWR, 0600);
        if (bridge->channel_fd < 0) {
                fprintf(stderr, "FPGA Bridge: Failed to create shared memory\n");
                free(bridge);
                return NULL;
        }

        if (ftruncate(bridge->channel_fd, sizeof(voodoo_fpga_bridge_channel_t)) != 0) {
                fprintf(stderr, "FPGA Bridge: Failed to set shared memory size\n");
                close(bridge->channel_fd);
                free(bridge);
                return NULL;
        }

        bridge->channel = (voodoo_fpga_bridge_channel_t *)mmap(NULL, sizeof(voodoo_fpga_bridge_channel_t),
                                           PROT_READ | PROT_WRITE, MAP_SHARED,
                                           bridge->channel_fd, 0);
        if (bridge->channel == MAP_FAILED) {
                fprintf(stderr, "FPGA Bridge: Failed to map shared memory\n");
                close(bridge->channel_fd);
                free(bridge);
                return NULL;
        }

        /* Initialize shared memory */
        memset(bridge->channel, 0, sizeof(voodoo_fpga_bridge_channel_t));
        bridge->channel->magic = VOODOO_FPGA_BRIDGE_CHANNEL_MAGIC;
        atomic_store(&bridge->channel->pcem_connected, 1);
        atomic_store(&bridge->channel->pcem_session_id, (uint32_t)time(NULL));  /* Unique per PCEm start */

        debug_log_write("channel init: magic=0x%08x cmd_head=%u cmd_tail=%u\n",
                        bridge->channel->magic,
                        atomic_load(&bridge->channel->cmd_head),
                        atomic_load(&bridge->channel->cmd_tail));
        printf("Voodoo FPGA Bridge: Shared memory created!\n");
        printf("  Ring buffer size: %d commands\n", CMD_RING_SIZE);
        printf("  Waiting for testbench to connect...\n");

        /* Register PCI device */
        debug_log_write("init: calling pci_add\n");
        pci_add(voodoo_fpga_bridge_pci_read, voodoo_fpga_bridge_pci_write, bridge);
        debug_log_write("init: pci_add returned\n");

        /* Register memory mapping (initially disabled, enabled when PCI BAR is configured) */
        debug_log_write("init: calling mem_mapping_add\n");
        printf("Voodoo FPGA Bridge: Registering memory mapping...\n");
        mem_mapping_add(&bridge->mapping, 0, 0, NULL, voodoo_fpga_bridge_readw, voodoo_fpga_bridge_readl,
                        NULL, voodoo_fpga_bridge_writew, voodoo_fpga_bridge_writel, NULL,
                        MEM_MAPPING_EXTERNAL, bridge);
        printf("Voodoo FPGA Bridge: Memory mapping registered\n");

        printf("Voodoo FPGA Bridge: PCI device registered\n");

        /* Initialize status to idle state: FIFO empty (0xffff free), not in retrace */
        bridge->last_status = (0xffff << 12) | 0x3f | 0x40;

        debug_log_write("init: complete, returning bridge=%p\n", (void*)bridge);

        return bridge;
}

void voodoo_fpga_bridge_close(void *p) {
        voodoo_fpga_bridge_internal_t *bridge = (voodoo_fpga_bridge_internal_t *)p;

        if (!bridge)
                return;

        printf("Voodoo FPGA Bridge: Closing connection\n");

        mem_mapping_remove(&bridge->mapping);

        /* Clean up shared memory */
        if (bridge->channel) {
                atomic_store(&bridge->channel->pcem_connected, 0);
                munmap(bridge->channel, sizeof(voodoo_fpga_bridge_channel_t));
                bridge->channel = NULL;
        }
        if (bridge->channel_fd >= 0) {
                close(bridge->channel_fd);
                shm_unlink(VOODOO_FPGA_BRIDGE_CHANNEL_NAME);
                bridge->channel_fd = -1;
        }

        free(bridge);
}

int voodoo_fpga_bridge_is_instance(void *p) {
        voodoo_fpga_bridge_internal_t *bridge;

        if (!p)
                return 0;

        bridge = (voodoo_fpga_bridge_internal_t *)p;
        return (bridge->magic == VOODOO_FPGA_BRIDGE_MAGIC);
}

/* Wait for testbench to connect with timeout. Returns 1 on success, 0 on timeout. */
static int wait_for_testbench(voodoo_fpga_bridge_internal_t *bridge) {
        int timeout_ms = 30000;  /* 30 second timeout */
        while (!bridge->channel || !atomic_load(&bridge->channel->testbench_connected)) {
                if (--timeout_ms <= 0)
                        return 0;
                usleep(1000);  /* 1ms */
        }
        return 1;
}

/* Direct PCI config transaction - forwards to RTL via shared memory */
static uint8_t pci_config_transaction(voodoo_fpga_bridge_channel_t *channel, uint8_t cfg_addr,
                                      uint8_t wdata, int is_write) {
        /* Set up request */
        atomic_store(&channel->pci_cfg_addr, cfg_addr);
        atomic_store(&channel->pci_wdata, wdata);
        atomic_store(&channel->pci_done, 0);
        atomic_thread_fence(memory_order_release);
        atomic_store(&channel->pci_request, is_write ? PCI_REQ_CONFIG_WRITE : PCI_REQ_CONFIG_READ);

        /* Wait for testbench to complete */
        while (!atomic_load(&channel->pci_done)) {
                usleep(1);
        }
        atomic_thread_fence(memory_order_acquire);  /* Ensure pci_rdata is visible */

        return (uint8_t)(atomic_load(&channel->pci_rdata) & 0xff);
}

/* PCI configuration space read - forwards to RTL */
uint8_t voodoo_fpga_bridge_pci_read(int func, int addr, void *p) {
        voodoo_fpga_bridge_internal_t *bridge = (voodoo_fpga_bridge_internal_t *)p;

        if (func)
                return 0xff;

        if (!wait_for_testbench(bridge)) {
                debug_log_write("pci_read: timeout waiting for testbench, addr=0x%02x\n", addr);
                return 0xff;
        }

        return pci_config_transaction(bridge->channel, (uint8_t)addr, 0, 0);
}

/* PCI configuration space write - forwards to RTL */
void voodoo_fpga_bridge_pci_write(int func, int addr, uint8_t val, void *p) {
        voodoo_fpga_bridge_internal_t *bridge = (voodoo_fpga_bridge_internal_t *)p;

        if (func)
                return;

        if (!wait_for_testbench(bridge)) {
                debug_log_write("pci_write: timeout waiting for testbench, addr=0x%02x val=0x%02x\n", addr, val);
                return;
        }

        pci_config_transaction(bridge->channel, (uint8_t)addr, val, 1);
        debug_log_write("pci_config_write: addr=0x%02x val=0x%02x\n", addr, val);

        /* Update local cache and memory mapping based on what we just wrote */
        switch (addr) {
        case 0x04:  /* Command register - bit 1 = memory space enable */
                bridge->pci_enable = (val & 0x02) ? 1 : 0;
                printf("FPGA Bridge: PCI enable=%d\n", bridge->pci_enable);
                voodoo_fpga_bridge_recalc_mapping(bridge);
                break;
        case 0x13:  /* BAR0 high byte - sets 16MB-aligned base address */
                bridge->pci_addr = val << 24;
                printf("FPGA Bridge: PCI addr=0x%08x\n", bridge->pci_addr);
                voodoo_fpga_bridge_recalc_mapping(bridge);
                break;
        }
}

/* SST register offsets */
#define SST_STATUS           0x000
#define SST_FBIINIT0         0x210
#define SST_FBIINIT1         0x214
#define SST_FBIINIT2         0x218
#define SST_FBIINIT3         0x21c
#define SST_FBIINIT4         0x200
#define SST_VIDEODIMENSIONS  0x098
#define SST_BACKPORCH        0x0a0
#define SST_HSYNC            0x0b0
#define SST_VSYNC            0x0b4
#define SST_CLUTDATA         0x0c0
#define SST_DACDATA          0x22c

/* Check if address is a direct-write register (should bypass FIFO)
 * Direct-write registers need immediate PCI access, not ring buffer */
static int is_direct_write_addr(uint32_t addr) {
        uint32_t offset = addr & 0xfff;
        switch (offset) {
        /* FBI Init registers - immediate configuration */
        case SST_FBIINIT0:
        case SST_FBIINIT1:
        case SST_FBIINIT2:
        case SST_FBIINIT3:
        case SST_FBIINIT4:
        /* Display timing registers - immediate effect */
        case SST_VIDEODIMENSIONS:
        case SST_BACKPORCH:
        case SST_HSYNC:
        case SST_VSYNC:
        /* DAC/CLUT registers - immediate hardware control */
        case SST_CLUTDATA:
        case SST_DACDATA:
                return 1;
        default:
                return 0;
        }
}

/* Direct PCI transaction - immediate, not buffered
 * Used for: ALL reads, direct-write registers */
static uint32_t pci_direct_transaction(voodoo_fpga_bridge_channel_t *channel, uint32_t addr,
                                       uint32_t wdata, int request_type) {
        /* Set up request */
        atomic_store(&channel->pci_addr, addr);
        atomic_store(&channel->pci_wdata, wdata);
        atomic_store(&channel->pci_done, 0);
        atomic_thread_fence(memory_order_release);
        atomic_store(&channel->pci_request, request_type);

        /* Wait for testbench to complete */
        while (!atomic_load(&channel->pci_done)) {
                usleep(1);
        }
        atomic_thread_fence(memory_order_acquire);  /* Ensure pci_rdata is visible */

        return atomic_load(&channel->pci_rdata);
}

void voodoo_fpga_bridge_writel(uint32_t addr, uint32_t val, void *p) {
        voodoo_fpga_bridge_internal_t *bridge = (voodoo_fpga_bridge_internal_t *)p;

        if (!bridge || !bridge->channel)
                return;

        addr &= 0xffffff;

        /* DAC detection is now handled by RTL - dacData writes go directly to RTL
         * which implements manufacturer ID detection and fbiInit2 read remap */

        /* Wait for testbench to connect before sending commands */
        if (!atomic_load(&bridge->channel->testbench_connected)) {
                debug_log_write("writel: testbench not connected, discarding addr=0x%06x\n", addr);
                return;
        }

        /* Check if this is a direct-write register or FIFO command
         * Direct-writes (fbiInit*, video timing, DAC/CLUT) use immediate PCI
         * FIFO commands (LFB, texture, rendering registers) use ring buffer
         *
         * Address decode (same as RTL):
         *   bit 23 (0x800000): Texture memory -> ring buffer
         *   bit 22 (0x400000): Framebuffer -> ring buffer
         *   else: Register space -> check if direct-write
         */
        int use_direct_pci = 0;
        if (!(addr & 0x800000) && !(addr & 0x400000)) {
                /* Register space - check if direct-write register */
                use_direct_pci = is_direct_write_addr(addr);
        }

        if (use_direct_pci) {
                /* Direct PCI write - immediate, bypasses FIFO */
                pci_direct_transaction(bridge->channel, addr, val, PCI_REQ_WRITE32);
                debug_log_write("direct write32: addr=0x%06x val=0x%08x\n", addr, val);
        } else {
                /* FIFO command - queue to ring buffer */
                voodoo_fpga_bridge_cmd_t cmd;
                cmd.cmd = CMD_WRITE32;
                cmd.flags = 0;
                cmd.reserved = 0;
                cmd.addr = addr;
                cmd.data = val;

                /* Block until we can push - never drop commands */
                while (!voodoo_fpga_bridge_cmd_push(bridge->channel, &cmd)) {
                        usleep(10);
                }
                debug_log_write("fifo write32: addr=0x%06x val=0x%08x\n", addr, val);
        }

        atomic_fetch_add(&bridge->channel->total_writes, 1);
        bridge->wr_count++;
}

uint32_t voodoo_fpga_bridge_readl(uint32_t addr, void *p) {
        voodoo_fpga_bridge_internal_t *bridge = (voodoo_fpga_bridge_internal_t *)p;
        uint32_t result = 0xffffffff;

        if (!bridge || !bridge->channel)
                return result;

        addr &= 0xffffff;

        /* fbiInit2 read with DAC remap is now handled by RTL (register_file.sv)
         * RTL returns dac_readdata when initEnable[2] is set */

        /* Wait for testbench to connect before sending commands */
        if (!atomic_load(&bridge->channel->testbench_connected)) {
                return 0xffffffff;  /* Testbench not ready */
        }

        /* Status register - read from shared memory (non-blocking)
         * Testbench continuously updates rtl_status with actual RTL value */
        if ((addr & 0xfff) == SST_STATUS) {
                bridge->status_reads++;
                result = atomic_load(&bridge->channel->rtl_status);
                bridge->last_status = result;
                return result;
        }

        /* Non-status reads use direct PCI interface */
        result = pci_direct_transaction(bridge->channel, addr, 0, PCI_REQ_READ32);
        bridge->last_status = result;

        atomic_fetch_add(&bridge->channel->total_reads, 1);
        bridge->rd_count++;

        return result;
}

void voodoo_fpga_bridge_writew(uint32_t addr, uint16_t val, void *p) {
        voodoo_fpga_bridge_internal_t *bridge = (voodoo_fpga_bridge_internal_t *)p;

        if (!bridge || !bridge->channel)
                return;

        /* Wait for testbench to connect before sending commands */
        if (!atomic_load(&bridge->channel->testbench_connected)) {
                return;
        }

        addr &= 0xffffff;

        /* 16-bit writes are only for framebuffer (LFB) - always use ring buffer */
        voodoo_fpga_bridge_cmd_t cmd;
        cmd.cmd = CMD_WRITE16;
        cmd.flags = 0;
        cmd.reserved = 0;
        cmd.addr = addr;
        cmd.data = val;

        /* Block until we can push */
        while (!voodoo_fpga_bridge_cmd_push(bridge->channel, &cmd)) {
                usleep(10);
        }
        atomic_fetch_add(&bridge->channel->total_writes, 1);
}

uint16_t voodoo_fpga_bridge_readw(uint32_t addr, void *p) {
        voodoo_fpga_bridge_internal_t *bridge = (voodoo_fpga_bridge_internal_t *)p;
        uint32_t result;

        if (!bridge || !bridge->channel)
                return 0xffff;

        /* Wait for testbench to connect before sending commands */
        if (!atomic_load(&bridge->channel->testbench_connected)) {
                return 0xffff;
        }

        addr &= 0xffffff;

        /* ALL reads use direct PCI interface */
        result = pci_direct_transaction(bridge->channel, addr, 0, PCI_REQ_READ16);
        atomic_fetch_add(&bridge->channel->total_reads, 1);

        return (uint16_t)(result & 0xffff);
}

void voodoo_fpga_bridge_add_status_info(char *s, int max_len, void *p) {
        voodoo_fpga_bridge_internal_t *bridge = (voodoo_fpga_bridge_internal_t *)p;
        char status_line[512];

        if (!bridge || bridge->magic != VOODOO_FPGA_BRIDGE_MAGIC || !bridge->channel)
                return;

        snprintf(status_line, sizeof(status_line), "Voodoo FPGA Bridge\n");
        strncat(s, status_line, max_len);

        uint32_t head = atomic_load(&bridge->channel->cmd_head);
        uint32_t tail = atomic_load(&bridge->channel->cmd_tail);
        uint32_t ring_entries = (head - tail) & CMD_RING_MASK;
        uint32_t ring_free = (CMD_RING_SIZE - 1) - ring_entries;
        int tb_connected = atomic_load(&bridge->channel->testbench_connected);

        /* Extract status fields from cached last_status (from actual RTL reads) */
        uint32_t st = bridge->last_status;
        int pci_fifo = st & 0x3f;
        int v_retrace = (st >> 6) & 1;
        int fbi_busy = (st >> 7) & 1;
        int trex_busy = (st >> 8) & 1;
        int sst_busy = (st >> 9) & 1;
        int disp_buffer = (st >> 10) & 3;
        int mem_fifo = (st >> 12) & 0xffff;
        int swaps = (st >> 28) & 7;

        snprintf(status_line, sizeof(status_line),
                "  Testbench: %s\n"
                "  Ring buffer: %u used, %u free\n"
                "  RTL Status: 0x%08X\n"
                "    PCI FIFO free: %d, Mem FIFO free: %d, Swaps: %d\n"
                "    V-Retrace: %d, FBI: %d, TMU: %d, SST-1: %d, Displayed buffer: %d\n"
                "  %llu writes/sec, %llu reads/sec, %llu status reads/sec\n",
                tb_connected ? "Connected" : "Waiting...",
                ring_entries, ring_free,
                st,
                pci_fifo, mem_fifo, swaps,
                v_retrace, fbi_busy, trex_busy, sst_busy, disp_buffer,
                (unsigned long long)bridge->wr_count,
                (unsigned long long)bridge->rd_count,
                (unsigned long long)bridge->status_reads);
        strncat(s, status_line, max_len);

        /* Reset counters (same pattern as vid_voodoo.c) */
        bridge->wr_count = bridge->rd_count = bridge->status_reads = 0;
}
