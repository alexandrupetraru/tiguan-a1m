#ifndef A1M_GATEWAY_SLOT_H
#define A1M_GATEWAY_SLOT_H

// Bench overlay for the pinned H725 Panda. Called under process_can's critical
// section, after normal forwarding and safety decisions. Never create a frame.
#define GW_CLOCK_ID 0x0A5U
#define GW_MAX_AHEAD 8U

static bool gateway_clock(const CANPacket_t *p) {
  // can_rx keeps the original bus in forwarded packets. Host packets instead
  // have bus == destination. Both parts of the time service use the same ID.
  return (p->bus == 0U) && (p->extended == 0U) && (p->addr == GW_CLOCK_ID) &&
         (p->returned == 0U) && (p->rejected == 0U) && (p->fd != 0U) &&
         (GET_LEN(p) == 16U) && ((p->data[0] == 0x20U) || (p->data[0] == 0x28U));
}

static bool gateway_lower_priority(uint32_t addr, bool extended) {
  // An extended ID loses to a standard data frame with the same base ID.
  return extended ? ((addr >> 18U) >= GW_CLOCK_ID) : (addr > GW_CLOCK_ID);
}

// FIFO remains authoritative. Select only the last entry and only when *all*
// older frames (including the hardware FIFO) have lower arbitration priority.
// Falling back leaves the original queue, capacity and order intact.
static bool gateway_take_tail(can_ring *q, uint8_t dest, uint32_t fifo_header, CANPacket_t *out) {
  uint32_t r = q->r_ptr;
  uint32_t w = q->w_ptr;
  bool take = false;
  if ((dest == 2U) && (r != w)) {
    uint32_t last = (w == 0U) ? (q->fifo_size - 1U) : (w - 1U);
    uint32_t ahead = (last >= r) ? (last - r) : ((q->fifo_size - r) + last);
    bool xtd = (fifo_header & (1UL << 30U)) != 0U;
    uint32_t addr = (fifo_header & 0x1FFFFFFFU) >> (xtd ? 0U : 18U);
    if ((ahead <= GW_MAX_AHEAD) && gateway_clock(&q->elems[last]) && gateway_lower_priority(addr, xtd)) {
      take = true;
      for (uint32_t i = 0U; i < ahead; i++) {
        const CANPacket_t *p = &q->elems[r];
        if (!gateway_lower_priority(p->addr, p->extended != 0U)) {
          take = false;
          break;
        }
        r = ((r + 1U) == q->fifo_size) ? 0U : (r + 1U);
      }
      if (take) {
        *out = q->elems[last];
        q->w_ptr = last;
      }
    }
  }
  return take;
}

// Do not allow another 0xA5 into the ordinary slot while the first is
// outstanding. Dedicated completion wakes process_can even if the FIFO is empty.
static bool gateway_wait(const can_ring *q, bool outstanding) {
  return outstanding && (q->r_ptr != q->w_ptr) && (q->elems[q->r_ptr].extended == 0U) &&
         (q->elems[q->r_ptr].addr == GW_CLOCK_ID);
}

#endif
