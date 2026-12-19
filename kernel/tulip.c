//
// A driver for qemu's "tulip" DEC 21143 NIC.
//
// see: Digital Semiconductor 21143 PCI/CardBus 10/100-Mb/s Ethernet
//      LAN Controller Hardware Reference Manual
//

#include "types.h"
#include "param.h"
#include "memlayout.h"
#include "riscv.h"
#include "spinlock.h"
#include "proc.h"
#include "defs.h"

// DEC 21143 CSR register indices.
// In QEMU's Tulip emulation (hw/net/tulip.c), each 32-bit CSR is spaced at an
// 8-byte stride (byte offset = n * 8), and MMIO accesses must be 32-bit wide
// (.impl.min_access_size = 4, .impl.max_access_size = 4). Indexing a
// `volatile uint32 *` base by `CSR_IDX(n) = n * 2` emits 32-bit lw/sw at n * 8.
#define CSR_IDX(n) ((n) * 2)

#define CSR0 0 // Bus Mode Register (offset 0x00)
#define CSR1 1 // Transmit Poll Demand Register (offset 0x08)
#define CSR2 2 // Receive Poll Demand Register (offset 0x10)
#define CSR3 3 // Receive List Base Address Register (offset 0x18)
#define CSR4 4 // Transmit List Base Address Register (offset 0x20)
#define CSR5 5 // Status Register, write-1-to-clear (offset 0x28)
#define CSR6 6 // Operation Mode Register (offset 0x30)
#define CSR7 7 // Interrupt Enable Register (offset 0x38)

// CSR5 (Status Register) bit definitions (write-1-to-clear).
#define CSR5_TI  (1U << 0)  // Transmit Interrupt
#define CSR5_TPS (1U << 1)  // Transmit Process Stopped
#define CSR5_TU  (1U << 2)  // Transmit Buffer Unavailable
#define CSR5_RI  (1U << 6)  // Receive Interrupt
#define CSR5_RU  (1U << 7)  // Receive Buffer Unavailable
#define CSR5_RPS (1U << 8)  // Receive Process Stopped
#define CSR5_AIS (1U << 15) // Abnormal Interrupt Summary
#define CSR5_NIS (1U << 16) // Normal Interrupt Summary

// CSR6 (Operation Mode Register) bit definitions.
#define CSR6_SR  (1U << 1)  // Start/Stop Receive
#define CSR6_PR  (1U << 6)  // Promiscuous Mode
#define CSR6_ST  (1U << 13) // Start/Stop Transmission
#define CSR6_MB1 (1U << 25) // Reserved, must be 1 per DEC 21143 spec

// CSR7 (Interrupt Enable Register) bit definitions (mirror CSR5).
#define CSR7_TIE (1U << 0)  // Transmit Interrupt Enable
#define CSR7_RIE (1U << 6)  // Receive Interrupt Enable
#define CSR7_NIE (1U << 16) // Normal Interrupt Enable

// Transmit descriptor bits (DEC 21143 Figure 4-7).
#define TDES0_OWN       (1U << 31) // 1 = NIC owns descriptor, 0 = CPU owns
#define TDES1_TBS1_MASK 0x7ffU     // Buffer 1 byte count (bits 10:0, max 2047)
#define TDES1_TER       (1U << 25) // Transmit End of Ring
#define TDES1_FS        (1U << 29) // First Segment
#define TDES1_LS        (1U << 30) // Last Segment
#define TDES1_IC        (1U << 31) // Interrupt on Completion

// Receive descriptor bits (DEC 21143 Figure 4-2).
#define RDES0_OWN       (1U << 31) // 1 = NIC owns descriptor, 0 = CPU owns
#define RDES0_FL_SHIFT  16         // Frame Length field shift (bits 29:16)
#define RDES0_FL_MASK   0x3fffU    // 14-bit Frame Length mask
#define RDES1_RBS1_MASK 0x7ffU     // Buffer 1 byte count (bits 10:0, max 2047)
#define RDES1_RER       (1U << 25) // Receive End of Ring

// Driver ring configuration.
#define TX_RING_SIZE 16
#define RX_RING_SIZE 16
#define RX_BUF_SIZE  1020 // Multiple of 4; fits in 11-bit RDES1 RBS1 field.
#define ETH_FCS_LEN  4    // Trailing Ethernet CRC/FCS bytes counted in RDES0 FL.

// DEC 21143 DMA descriptor (16 bytes: 4 x uint32).
// Matches Figure 4-2 (receive) and Figure 4-7 (transmit).
// buf_addr2 (RDES3/TDES3) is unused in ring mode; TER/RER handle wrap-around.
struct tulip_desc {
  volatile uint32 status; // RDES0 / TDES0 (OWN bit in bit 31)
  uint32 control;         // RDES1 / TDES1 (flags and buffer 1 size)
  uint32 buf_addr1;       // RDES2 / TDES2 (physical address of buffer 1)
  uint32 buf_addr2;       // RDES3 / TDES3 (unused in ring mode)
};

// Base pointer to the Tulip's memory-mapped CSRs (32-bit view at 0x40000000).
static volatile uint32 *regs;

// Descriptor rings, 16-byte aligned for DMA access.
static struct tulip_desc tx_ring[TX_RING_SIZE] __attribute__((aligned(16)));
static struct tulip_desc rx_ring[RX_RING_SIZE] __attribute__((aligned(16)));

// Kernel pointers to the packet buffers currently attached to each ring slot.
static char *tx_bufs[TX_RING_SIZE];
static char *rx_bufs[RX_RING_SIZE];

// Spinlocks protecting TX and RX ring state independently.
// Never hold either lock while calling net_rx(): net_rx() -> arp_rx() calls
// tulip_xmit(), which acquires tx_lock.
static struct spinlock tx_lock;
static struct spinlock rx_lock;

// Next descriptor indices for TX submission and RX completion.
static int tx_idx;
static int rx_idx;

//
// called by pci_init().
// csrs is the memory address at which the
// tulip's 16 command and status registers (CSRs) are mapped.
//
void
tulip_init(volatile uint64 *csrs)
{
  // Your code here.
}


//
// buf contains an ethernet frame.
// tulip_xmit() should ask the tulip NIC to transmit the packet.
// the tulip driver should kfree(buf) when it's done.
//
void
tulip_xmit(char *buf, int len)
{
  // Your code here.
}
