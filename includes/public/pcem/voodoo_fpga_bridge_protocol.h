/**
 * voodoo_fpga_bridge_protocol.h - Shared memory bridge protocol
 *
 * Lock-free ring buffer for high-performance PCEm <-> RTL communication.
 * Uses atomic operations for thread-safe producer/consumer pattern.
 *
 * Compatible with both C and C++.
 */

#ifndef VOODOO_FPGA_BRIDGE_PROTOCOL_H
#define VOODOO_FPGA_BRIDGE_PROTOCOL_H

#include <stdint.h>

#define VOODOO_FPGA_BRIDGE_CHANNEL_NAME "/voodoo_fpga_bridge"
#define CMD_RING_SIZE 65536   // Must be power of 2
#define CMD_RING_MASK (CMD_RING_SIZE - 1)

// Command types for ring buffer (FIFO commands only)
#define CMD_WRITE32  0x01
#define CMD_WRITE16  0x02
#define CMD_NOP      0x00

// Direct PCI request types (immediate, not buffered)
#define PCI_REQ_IDLE          0x00
#define PCI_REQ_WRITE32       0x01
#define PCI_REQ_WRITE16       0x02
#define PCI_REQ_READ32        0x03
#define PCI_REQ_READ16        0x04
#define PCI_REQ_CONFIG_READ   0x05  // PCI config space read (byte)
#define PCI_REQ_CONFIG_WRITE  0x06  // PCI config space write (byte)

// Magic number for validation
#define VOODOO_FPGA_BRIDGE_CHANNEL_MAGIC 0x564F4F44  // "VOOD"

// Command structure (12 bytes, naturally aligned)
typedef struct {
    uint8_t  cmd;        // Command type
    uint8_t  flags;      // Reserved
    uint16_t reserved;   // Padding
    uint32_t addr;       // 24-bit address (upper 8 bits ignored)
    uint32_t data;       // Write data or read result
} voodoo_fpga_bridge_cmd_t;

#ifdef __cplusplus
// C++ version using std::atomic

#include <atomic>

// Shared memory layout (C++ version)
struct voodoo_fpga_bridge_channel_t {
    // Magic number for validation
    uint32_t magic;

    // Command ring buffer (PCEm -> Testbench) for FIFO writes only
    std::atomic<uint32_t> cmd_head;    // Written by PCEm (producer)
    std::atomic<uint32_t> cmd_tail;    // Written by Testbench (consumer)
    uint32_t cmd_pad[14];              // Cache line padding
    voodoo_fpga_bridge_cmd_t cmd_ring[CMD_RING_SIZE];

    // Statistics
    std::atomic<uint64_t> total_writes;
    std::atomic<uint64_t> total_reads;

    // Connection status
    std::atomic<uint32_t> testbench_connected;
    std::atomic<uint32_t> pcem_connected;
    std::atomic<uint32_t> pcem_session_id;    // Changes each PCEm start, used to detect stale channel

    // RTL status register (written by testbench, read by PCEm - non-blocking)
    std::atomic<uint32_t> rtl_status;         // Actual SST_STATUS from RTL

    // Direct PCI interface (immediate, not buffered)
    // Used for: non-status reads, direct-write registers (fbiInit*, DAC, video timing)
    // Ring buffer is used only for FIFO commands (LFB, texture, rendering registers)
    std::atomic<uint32_t> pci_addr;           // PCI address
    std::atomic<uint32_t> pci_wdata;          // Write data
    std::atomic<uint32_t> pci_rdata;          // Read data (response)
    std::atomic<uint32_t> pci_request;        // 0=idle, 1-4=memory, 5=cfg_read, 6=cfg_write
    std::atomic<uint32_t> pci_done;           // 1=transaction complete

    // PCI config space access (for CONFIG_READ/CONFIG_WRITE requests)
    std::atomic<uint32_t> pci_cfg_addr;       // Config register address (8-bit, in low byte)
};

// Helper macros for ring buffer operations
#define RING_SPACE(head, tail) (((tail) - (head) - 1) & CMD_RING_MASK)
#define RING_COUNT(head, tail) (((head) - (tail)) & CMD_RING_MASK)

// Inline helpers for lock-free operations (C++ version)
static inline int voodoo_fpga_bridge_cmd_push(voodoo_fpga_bridge_channel_t *channel, const voodoo_fpga_bridge_cmd_t *cmd) {
    uint32_t head = channel->cmd_head.load(std::memory_order_relaxed);
    uint32_t tail = channel->cmd_tail.load(std::memory_order_acquire);

    if (RING_SPACE(head, tail) == 0) {
        return 0;  // Ring full
    }

    channel->cmd_ring[head & CMD_RING_MASK] = *cmd;
    channel->cmd_head.store((head + 1) & CMD_RING_MASK, std::memory_order_release);
    return 1;
}

static inline int voodoo_fpga_bridge_cmd_pop(voodoo_fpga_bridge_channel_t *channel, voodoo_fpga_bridge_cmd_t *cmd) {
    uint32_t tail = channel->cmd_tail.load(std::memory_order_relaxed);
    uint32_t head = channel->cmd_head.load(std::memory_order_acquire);

    if (head == tail) {
        return 0;  // Ring empty
    }

    *cmd = channel->cmd_ring[tail & CMD_RING_MASK];
    channel->cmd_tail.store((tail + 1) & CMD_RING_MASK, std::memory_order_release);
    return 1;
}

#else
// C version using _Atomic

#include <stdatomic.h>

// Shared memory layout (C version)
typedef struct {
    // Magic number for validation
    uint32_t magic;

    // Command ring buffer (PCEm -> Testbench) for FIFO writes only
    _Atomic uint32_t cmd_head;    // Written by PCEm (producer)
    _Atomic uint32_t cmd_tail;    // Written by Testbench (consumer)
    uint32_t cmd_pad[14];         // Cache line padding
    voodoo_fpga_bridge_cmd_t cmd_ring[CMD_RING_SIZE];

    // Statistics
    _Atomic uint64_t total_writes;
    _Atomic uint64_t total_reads;

    // Connection status
    _Atomic uint32_t testbench_connected;
    _Atomic uint32_t pcem_connected;
    _Atomic uint32_t pcem_session_id;    // Changes each PCEm start, used to detect stale channel

    // RTL status register (written by testbench, read by PCEm - non-blocking)
    _Atomic uint32_t rtl_status;         // Actual SST_STATUS from RTL

    // Direct PCI interface (for non-status reads)
    _Atomic uint32_t pci_addr;           // PCI address
    _Atomic uint32_t pci_wdata;          // Write data
    _Atomic uint32_t pci_rdata;          // Read data (response)
    _Atomic uint32_t pci_request;        // 0=idle, 1-4=memory, 5=cfg_read, 6=cfg_write
    _Atomic uint32_t pci_done;           // 1=transaction complete

    // PCI config space access (for CONFIG_READ/CONFIG_WRITE requests)
    _Atomic uint32_t pci_cfg_addr;       // Config register address (8-bit, in low byte)
} voodoo_fpga_bridge_channel_t;

// Helper macros for ring buffer operations
#define RING_SPACE(head, tail) (((tail) - (head) - 1) & CMD_RING_MASK)
#define RING_COUNT(head, tail) (((head) - (tail)) & CMD_RING_MASK)

// Inline helpers for lock-free operations (C version)
static inline int voodoo_fpga_bridge_cmd_push(voodoo_fpga_bridge_channel_t *channel, const voodoo_fpga_bridge_cmd_t *cmd) {
    uint32_t head = atomic_load_explicit(&channel->cmd_head, memory_order_relaxed);
    uint32_t tail = atomic_load_explicit(&channel->cmd_tail, memory_order_acquire);

    if (RING_SPACE(head, tail) == 0) {
        return 0;  // Ring full
    }

    channel->cmd_ring[head & CMD_RING_MASK] = *cmd;
    atomic_store_explicit(&channel->cmd_head, (head + 1) & CMD_RING_MASK, memory_order_release);
    return 1;
}

static inline int voodoo_fpga_bridge_cmd_pop(voodoo_fpga_bridge_channel_t *channel, voodoo_fpga_bridge_cmd_t *cmd) {
    uint32_t tail = atomic_load_explicit(&channel->cmd_tail, memory_order_relaxed);
    uint32_t head = atomic_load_explicit(&channel->cmd_head, memory_order_acquire);

    if (head == tail) {
        return 0;  // Ring empty
    }

    *cmd = channel->cmd_ring[tail & CMD_RING_MASK];
    atomic_store_explicit(&channel->cmd_tail, (tail + 1) & CMD_RING_MASK, memory_order_release);
    return 1;
}

#endif // __cplusplus

#endif // VOODOO_FPGA_BRIDGE_PROTOCOL_H
