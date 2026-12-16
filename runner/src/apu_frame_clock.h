#pragma once
#include <stdint.h>

#define RTL_MASTER_CYCLES_PER_FRAME 357368ull
#define RTL_APU_CYCLES_PER_FRAME 17088ull

/* Reset to the first vblank: the beam starts at V=0 and the first NMI comes
 * at V=225 (overscan is off after reset), 225 lines of 1364 master clocks. */
#define RTL_MASTER_CYCLES_TO_FIRST_VBLANK (225ull * 1364ull)
#define RTL_APU_CYCLES_TO_FIRST_VBLANK                                    \
  (RTL_MASTER_CYCLES_TO_FIRST_VBLANK * RTL_APU_CYCLES_PER_FRAME /         \
   RTL_MASTER_CYCLES_PER_FRAME)

/* A host iteration can include an NMI-disabled loader spanning many hardware
 * frames. Keep its elapsed time when beginning the following iteration. */
typedef struct RtlApuFrameClock {
  uint64_t start_master, start_guest, next_guest, last_duration;
} RtlApuFrameClock;

static inline void rtl_apu_clock_begin(RtlApuFrameClock *clock, uint64_t master) {
  clock->start_master = master;
  clock->start_guest = clock->next_guest;
}

static inline uint64_t rtl_apu_clock_now(const RtlApuFrameClock *clock,
                                        uint64_t master) {
  /* RESET may initialize CPU state inside the first host iteration. */
  uint64_t within = master >= clock->start_master ? master - clock->start_master : 0;
  return clock->start_guest + within * RTL_APU_CYCLES_PER_FRAME /
                               RTL_MASTER_CYCLES_PER_FRAME;
}

static inline uint64_t rtl_apu_clock_finish(RtlApuFrameClock *clock,
                                           uint64_t master) {
  uint64_t end = rtl_apu_clock_now(clock, master);
  /* WAI still advances a hardware frame. The first frame after reset (no
   * frame finished yet, last_duration 0) ends at the first vblank instead:
   * a beam runner stops it at V=225, and a whole field there credited the
   * SPC with 2413 cycles that never elapsed. */
  uint64_t minimum = clock->start_guest +
      (clock->last_duration ? RTL_APU_CYCLES_PER_FRAME
                            : RTL_APU_CYCLES_TO_FIRST_VBLANK);
  if (end < minimum) end = minimum;
  clock->last_duration = end - clock->start_guest;
  clock->next_guest = end;
  /* Leave the current origin intact: raster IRQs can still touch APU ports
   * between the completed game iteration and the next clock_begin. */
  return end;
}

/* The same clock for a host whose master clock follows the beam (the beam
 * frame driver): every iteration ends at the next V=225 by that clock, parked
 * and WAI time included, so the elapsed master time is the hardware's and
 * needs no floor. The whole-field minimum of rtl_apu_clock_finish credited the
 * SPC a frame's remainder whenever an iteration ended a few clocks short of a
 * field after one that overshot it, and the floor of each iteration dropped
 * the fraction of an SPC cycle: FF6's SPC ran 16821 cycles ahead of
 * master x 17088 / 357368 by frame 38970, and a co-simulated SPC on the exact
 * ratio acknowledged sound commands in another phase. Here the fraction is
 * carried in *rem (units of 1/357368 SPC cycle; host accounting, 0 after a
 * reset or a load) and only the first iteration after reset keeps its floor
 * at the first vblank. */
static inline uint64_t rtl_apu_clock_now_carry(const RtlApuFrameClock *clock,
                                               uint64_t master, uint64_t rem) {
  uint64_t within = master >= clock->start_master ? master - clock->start_master : 0;
  return clock->start_guest +
         (within * RTL_APU_CYCLES_PER_FRAME + rem) / RTL_MASTER_CYCLES_PER_FRAME;
}

static inline uint64_t rtl_apu_clock_finish_carry(RtlApuFrameClock *clock,
                                                  uint64_t master, uint64_t *rem) {
  uint64_t within = master >= clock->start_master ? master - clock->start_master : 0;
  uint64_t num = within * RTL_APU_CYCLES_PER_FRAME + *rem;
  uint64_t end = clock->start_guest + num / RTL_MASTER_CYCLES_PER_FRAME;
  *rem = num % RTL_MASTER_CYCLES_PER_FRAME;
  if (!clock->last_duration &&
      end < clock->start_guest + RTL_APU_CYCLES_TO_FIRST_VBLANK) {
    end = clock->start_guest + RTL_APU_CYCLES_TO_FIRST_VBLANK;
    *rem = 0;
  }
  clock->last_duration = end - clock->start_guest;
  if (!clock->last_duration)
    clock->last_duration = 1; /* a frame has finished */
  clock->next_guest = end;
  /* *rem now belongs to `end`, so the origin moves there too: a port access
   * between this and the next clock_begin (a raster IRQ) continues from the
   * completed frame instead of counting the fraction twice. */
  clock->start_master = master;
  clock->start_guest = end;
  return end;
}
