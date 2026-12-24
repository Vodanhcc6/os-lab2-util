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
  regs = (volatile uint32 *)csrs;

  initlock(&tx_lock, "tulip_tx");
  initlock(&rx_lock, "tulip_rx");
  tx_idx = 0;
  rx_idx = 0;

  // Clear both descriptor rings before programming hardware base registers.
  memset(tx_ring, 0, sizeof(tx_ring));
  memset(rx_ring, 0, sizeof(rx_ring));
  memset(tx_bufs, 0, sizeof(tx_bufs));
  memset(rx_bufs, 0, sizeof(rx_bufs));

  // Mark end of the TX ring (TER). All TX descriptors start with OWN = 0
  // (owned by CPU) until tulip_xmit() fills and hands them to the NIC.
  tx_ring[TX_RING_SIZE - 1].control = TDES1_TER;

  // Populate the RX ring with fresh page buffers and hand ownership (OWN = 1)
  // to the NIC so it is ready to receive as soon as CSR6 starts the receiver.
  for (int i = 0; i < RX_RING_SIZE; i++) {
    char *buf = kalloc();
    if (buf == 0)
      panic("tulip_init: kalloc");

    rx_bufs[i] = buf;
    rx_ring[i].buf_addr1 = (uint32)(uint64)buf;
    rx_ring[i].buf_addr2 = 0;
    rx_ring[i].control = (uint32)(RX_BUF_SIZE & RDES1_RBS1_MASK) |
                         ((i == RX_RING_SIZE - 1) ? RDES1_RER : 0);
    rx_ring[i].status = RDES0_OWN;
  }

  // Ensure descriptor ring contents are visible in RAM before exposing their
  // physical base addresses to the NIC via CSR3 and CSR4.
  __sync_synchronize();

  // Program RX (CSR3) and TX (CSR4) descriptor ring base addresses.
  regs[CSR_IDX(CSR3)] = (uint32)(uint64)rx_ring;
  regs[CSR_IDX(CSR4)] = (uint32)(uint64)tx_ring;

  // Enable normal interrupts: receive (RIE) and transmit (TIE) under NIE.
  regs[CSR_IDX(CSR7)] = CSR7_NIE | CSR7_RIE | CSR7_TIE;

  // Start transmit (ST) and receive (SR) engines in promiscuous mode (PR),
  // with DEC 21143 reserved must-be-1 bit 25 (MB1) set.
  regs[CSR_IDX(CSR6)] = CSR6_MB1 | CSR6_ST | CSR6_SR | CSR6_PR;
  __sync_synchronize();
}


//
// buf contains an ethernet frame of length len bytes.
// Enqueues the frame onto the TX descriptor ring and returns 0 immediately
// without blocking. Returns -1 if the TX ring is full or len is invalid.
// Note: always takes ownership of buf and calls kfree(buf) when done (or
// immediately on error/drop) because starter net.c callers ignore the return
// value and do not free buf themselves.
//
int
tulip_xmit(char *buf, int len)
{
  if (len <= 0 || len > (int)TDES1_TBS1_MASK) {
    kfree(buf);
    return -1;
  }

  acquire(&tx_lock);

  struct tulip_desc *desc = &tx_ring[tx_idx];
  if (desc->status & TDES0_OWN) {
    // Ring is full: the NIC has not finished transmitting this slot yet.
    // Never sleep/block here because tulip_xmit() may be called from interrupt
    // context (e.g., tulip_intr() -> net_rx() -> arp_rx() -> tulip_xmit()).
    release(&tx_lock);
    kfree(buf);
    return -1;
  }

  // Detach any completed prior buffer in this slot so it can be freed safely
  // after releasing tx_lock.
  char *old_buf = tx_bufs[tx_idx];
  tx_bufs[tx_idx] = buf;

  // Populate descriptor address and control fields while CPU still owns it.
  // TDES1_IC requests a transmit interrupt on completion so tulip_intr() can
  // also reclaim the final transmitted buffers even when no more packets follow.
  desc->buf_addr1 = (uint32)(uint64)buf;
  desc->buf_addr2 = 0;

  uint32 ctrl = ((uint32)len & TDES1_TBS1_MASK) |
                TDES1_FS | TDES1_LS | TDES1_IC;
  if (tx_idx == TX_RING_SIZE - 1)
    ctrl |= TDES1_TER;
  desc->control = ctrl;

  // Ensure packet bytes, buf_addr1, and control are visible in RAM before
  // handing descriptor ownership to the NIC via TDES0_OWN.
  __sync_synchronize();
  desc->status = TDES0_OWN;

  tx_idx = (tx_idx + 1) % TX_RING_SIZE;

  // Ensure OWN is published before ringing the Transmit Poll Demand doorbell.
  __sync_synchronize();
  regs[CSR_IDX(CSR1)] = 1;

  release(&tx_lock);

  if (old_buf != 0)
    kfree(old_buf);

  return 0;
}

//
// Reclaim all completed TX buffers (OWN == 0 with a saved buffer pointer).
// Called from tulip_intr() so even the final transmitted packets are freed
// promptly instead of remaining pinned until the TX ring wraps around.
//
static void
tulip_reclaim_tx(void)
{
  char *to_free[TX_RING_SIZE];
  int nfree = 0;

  acquire(&tx_lock);
  for (int i = 0; i < TX_RING_SIZE; i++) {
    if (tx_bufs[i] != 0 && (tx_ring[i].status & TDES0_OWN) == 0) {
      to_free[nfree++] = tx_bufs[i];
      tx_bufs[i] = 0;
    }
  }
  release(&tx_lock);

  for (int i = 0; i < nfree; i++)
    kfree(to_free[i]);
}

//
// Interrupt handler for Tulip IRQ 33, called from devintr() in kernel/trap.c.
//
void
tulip_intr(void)
{
  // Read and acknowledge all currently set status bits FIRST (write-1-to-clear)
  // so that new interrupts raised while we drain the rings are not lost.
  uint32 status = regs[CSR_IDX(CSR5)];
  regs[CSR_IDX(CSR5)] = status | CSR5_RI | CSR5_TI;

  // Reclaim any completed TX descriptors (handles final packets cleanly).
  tulip_reclaim_tx();

  // Drain all received frames owned by the CPU (OWN == 0).
  // Neither tx_lock nor rx_lock is held while calling net_rx(), because
  // net_rx() -> arp_rx() calls tulip_xmit() (which acquires tx_lock).
  acquire(&rx_lock);
  while ((rx_ring[rx_idx].status & RDES0_OWN) == 0) {
    // Ensure NIC DMA writes to the buffer and RDES0 length are visible before
    // reading them.
    __sync_synchronize();

    struct tulip_desc *desc = &rx_ring[rx_idx];
    uint32 rdes0 = desc->status;
    int len = (int)((rdes0 >> RDES0_FL_SHIFT) & RDES0_FL_MASK);
    char *old_buf = rx_bufs[rx_idx];

    char *new_buf = kalloc();
    if (new_buf == 0) {
      // Out of memory: drop this frame and re-arm the existing buffer so the
      // RX ring never stalls or exposes a NULL DMA address to the NIC.
      desc->buf_addr1 = (uint32)(uint64)old_buf;
      desc->buf_addr2 = 0;
      desc->control = (uint32)(RX_BUF_SIZE & RDES1_RBS1_MASK) |
                      ((rx_idx == RX_RING_SIZE - 1) ? RDES1_RER : 0);
      __sync_synchronize();
      desc->status = RDES0_OWN;
      rx_idx = (rx_idx + 1) % RX_RING_SIZE;
      continue;
    }

    // Install fresh buffer and return descriptor ownership to the NIC.
    rx_bufs[rx_idx] = new_buf;
    desc->buf_addr1 = (uint32)(uint64)new_buf;
    desc->buf_addr2 = 0;
    desc->control = (uint32)(RX_BUF_SIZE & RDES1_RBS1_MASK) |
                    ((rx_idx == RX_RING_SIZE - 1) ? RDES1_RER : 0);
    __sync_synchronize();
    desc->status = RDES0_OWN;

    rx_idx = (rx_idx + 1) % RX_RING_SIZE;

    // Release rx_lock before handing the frame to the network stack.
    release(&rx_lock);

    // QEMU's tulip_receive() includes the 4-byte Ethernet CRC/FCS in RDES0 FL;
    // strip it before passing the frame to net_rx(), or drop runt frames.
    if (len > ETH_FCS_LEN) {
      net_rx(old_buf, len - ETH_FCS_LEN);
    } else {
      kfree(old_buf);
    }

    acquire(&rx_lock);
  }
  release(&rx_lock);

  // Wake the receiver in case it ran out of descriptors (Receive Poll Demand).
  __sync_synchronize();
  regs[CSR_IDX(CSR2)] = 1;
}
