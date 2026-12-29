// bonobo.cpp -- for the Copico-Bonobo v2.4 -- strick@yak.net
//
// SPDX-License-Identifier: MIT

// HINT: $ minicom -b 115200 -D /dev/ttyACM0

#include <hardware/clocks.h>
#include <hardware/pio.h>
#include <hardware/structs/systick.h>
#include <hardware/timer.h>
#include <pico/stdlib.h>
#include <pico/time.h>
#include <setjmp.h>
#include <stdio.h>

jmp_buf restart_jmp_buf;

// Bonobo 2.4 GPIO Pin Assignments
// outputs:
#define G_LED 25
#define G_CART 6  // only effective is SPOON=0
#define G_NMI 7   // only effective is SPOON=0

// data bus:
#define G_D_BEGIN 8
#define G_D_SIZE 8
#define G_D_LIMIT (G_D_BEGIN + G_D_SIZE)

// outputs:
#define G_DIR 16    // data bus direction. 0=toCoco 1=toPico
#define G_HALT 17   // only effective if SPOON=0
#define G_SLENB 18  // only effective if SPOON=0
#define G_SPOON 19  // 0=drives CART, NMI, HALT, and SLENB to coco

// inputs:
#define G_RESET 20
#define G_ECLK 21
#define G_WC 22
#define G_RC 26
#define G_WD 27
#define G_RD 28

extern "C" {
extern int stdio_usb_in_chars(char* buf, int length);
}

#define LIKELY(x) __builtin_expect(!!(x), 1)
#define UNLIKELY(x) __builtin_expect(!!(x), 0)
#define FORCE_INLINE inline __attribute__((always_inline))

typedef unsigned char byte;
typedef unsigned int word;

#include "_loados.decb.h"

#include "bootdata.h"
//
#include "spoon.pio.h"
#include "vector.pio.h"
//
#include "control.pio.h"
#include "read.pio.h"
#include "status.pio.h"
#include "write.pio.h"

struct repeating_timer TimerData;

// For USB Serial: PutByte & TryGetByte.

void PutByte(byte x) { putchar_raw(x); }

bool TryGetByte(byte* ptr) {
  int rc = stdio_usb_in_chars((char*)ptr, 1);
  return (rc != PICO_ERROR_NO_DATA);
}

// For GPIO owned by the pico's ARM core (that is, this C++ code).

void InPin(int pin) {
  gpio_set_dir(pin, GPIO_IN);
  gpio_init(pin);
  gpio_set_dir(pin, GPIO_IN);
}

void OutPin(int pin, uint value) {
  // None of these are time sensitive,
  // but we really don't want spurious interrupts!
  // so we are paranoidly setting the value,
  // while changing the direction and ownership.

  gpio_put(pin, value);
  gpio_set_dir(pin, GPIO_OUT);
  gpio_put(pin, value);

  gpio_init(pin);  // GPIO needs to own the output pin.

  gpio_put(pin, value);
  gpio_set_dir(pin, GPIO_OUT);
  gpio_put(pin, value);
}

// SetLED for fun

void SetLED(bool x) { gpio_put(G_LED, x); }

// FIFO Operations

// Keep trying until you get a 32-bit word from the input FIFO of specified state machine.
uint FifoWaitAndGet(PIO pio, uint sm) {
  while (pio_sm_is_rx_fifo_empty(pio, sm)) continue;

  return pio_sm_get(pio, sm);
}

// Try pulling a 32 bit word from the specified state machine's input FIFO.
// Return true if we got one, or false if the FIFO was empty.
bool TryFifoGet(PIO pio, uint sm, byte* octet_ptr) {
  if (pio_sm_is_rx_fifo_empty(pio, sm)) return false;

  *octet_ptr = pio_sm_get(pio, sm);
  return true;
}

void FifoPut(PIO pio, uint sm, uint x) { pio_sm_put(pio, sm, x); }

void FifoWaitAndPut(PIO pio, uint sm, uint x) {
  while (pio_sm_is_tx_fifo_full(pio, sm)) continue;
  FifoPut(pio, sm, x);
}

template <uint N>
class CircBuf {
 private:
  byte buf[N];
  uint nextIn, nextOut;

 public:
  void Reset() { nextIn = nextOut = 0; }

  CircBuf() { Reset(); }

  uint NumBytesBuffered() {
    if (nextOut <= nextIn) {
      return nextIn - nextOut;
    } else {
      return N + nextIn - nextOut;
    }
  }

  byte Take() {
    byte z = buf[nextOut];
    ++nextOut;
    if (nextOut == N) nextOut = 0;
    return z;
  }

  void Put(byte x) {
    buf[nextIn] = x;
    ++nextIn;
    if (nextIn == N) nextIn = 0;
  }
};
CircBuf<90000> McpBuf;

// Portal state machines split across PIO0 (outputs: status, read) and
// PIO1 (inputs only: control, write) so each PIO block has plenty of room
// for multi-WAIT edge debouncing.
constexpr uint smS = 0, smR = 1;  // on pio0 (drive GD0..7 + G_DIR)
constexpr uint smC = 0, smW = 1;  // on pio1 (read-only)

void StopPortals() {
  pio_sm_set_enabled(pio0, smS, false);
  pio_sm_set_enabled(pio0, smR, false);
  pio_sm_set_enabled(pio1, smC, false);
  pio_sm_set_enabled(pio1, smW, false);

  pio_clear_instruction_memory(pio0);
  pio_clear_instruction_memory(pio1);

  pio_sm_restart(pio0, smS);
  pio_sm_restart(pio0, smR);
  pio_sm_restart(pio1, smC);
  pio_sm_restart(pio1, smW);
}

void StartPortals() {
  pio_sm_restart(pio0, smS);
  pio_sm_restart(pio0, smR);
  pio_sm_restart(pio1, smC);
  pio_sm_restart(pio1, smW);
  pio_clear_instruction_memory(pio0);
  pio_clear_instruction_memory(pio1);

  const uint offsetS = pio_add_program(pio0, &status_pio_program);
  status_pio_init(pio0, smS, offsetS);

  const uint offsetR = pio_add_program(pio0, &read_pio_program);
  read_pio_init(pio0, smR, offsetR);

  const uint offsetC = pio_add_program(pio1, &control_pio_program);
  control_pio_init(pio1, smC, offsetC);

  const uint offsetW = pio_add_program(pio1, &write_pio_program);
  write_pio_init(pio1, smW, offsetW);

  printf("Portal prog offsets: C=%d(p1), S=%d(p0), R=%d(p0), W=%d(p1)\n",
         offsetC, offsetS, offsetR, offsetW);

  pio_sm_set_enabled(pio0, smS, true);
  pio_sm_set_enabled(pio0, smR, true);
  pio_sm_set_enabled(pio1, smC, true);
  pio_sm_set_enabled(pio1, smW, true);
}

void Panic() {
  printf("\nPanic!\nLONGJMP\n");

  // New: Restart on Panic.
  longjmp(restart_jmp_buf, 1);

  // Old: Triple Blinks to indicate Panic.
  while (true) {
    // Triple blinking, a second apart.
    SetLED(1);
    sleep_ms(200);
    SetLED(0);
    sleep_ms(200);
    SetLED(1);
    sleep_ms(200);
    SetLED(0);
    sleep_ms(200);
    SetLED(1);
    sleep_ms(200);

    SetLED(0);
    sleep_ms(1000);
  }
}

bool TimerCallback(repeating_timer_t* rt) {
  // NMI is Edge-Triggered, so exact timing is not important.
  gpio_put(G_SPOON, 0);
  gpio_put(G_NMI, 0);
  sleep_us(1);
  gpio_put(G_NMI, 1);
  gpio_put(G_SPOON, 1);
  return true;
}

bool timer_is_running;
void TimerStart(uint micros) {
  //---- thanks https://forums.raspberrypi.com/viewtopic.php?t=349809 ----//
  //-- systick_hw->csr |= 0x00000007;  //Enable timer with interrupt
  //-- systick_hw->rvr = 0x00ffffff;         //Set the max counter value (when
  // the timer reach 0, it's set to this value)
  //-- exception_set_exclusive_handler(SYSTICK_EXCEPTION, SysTickINT);
  ////Interrupt

  // ( pico-sdk/src/common/pico_time/include/pico/time.h )
  // Note: typedef bool (*repeating_timer_callback_t)(repeating_timer_t *rt);
  // Note: static inline bool add_repeating_timer_ms(int32_t delay_ms,
  // repeating_timer_callback_t callback, void *user_data, repeating_timer_t
  // *out)

  //       round 1000000 / 60
  // 16667

  //       round 1000000 / 2000
  // 500

  if (micros) {
    // micros is positive -- set the timer.
    if (!timer_is_running) { // idempotent
        OutPin(G_CART, 1);
        OutPin(G_NMI, 1);
        OutPin(G_HALT, 1);
        OutPin(G_SPOON, 1);
        alarm_pool_init_default();
        add_repeating_timer_us(micros, TimerCallback, nullptr, &TimerData);
        timer_is_running = true;
    }
  } else {
    // micros is 0 -- cancel the timer.
    if (timer_is_running) { // idempotent
        cancel_repeating_timer(&TimerData);
        timer_is_running = false;
    }
  }
}

byte xfer_buffer[555];  // Max is supposed to be 64-ish.

void OperatePortals() {
  int count = 0;
  uint num_bytes_from_coco = 0;
  uint rx_got = 0;
  uint rx_extra = 0;
  uint tx_idx = 0;
  uint tx_len = 0;
  byte last_cmd = 0;
  absolute_time_t last_cmd_time = get_absolute_time();
  bool warned_smS = false;

  auto pump_fifos = [&]() {
    while (tx_idx < tx_len && !pio_sm_is_tx_fifo_full(pio0, smR)) {
      pio_sm_put(pio0, smR, xfer_buffer[tx_idx++]);
    }
    while (!pio_sm_is_rx_fifo_empty(pio1, smW)) {
      byte b = (byte)pio_sm_get(pio1, smW);
      if (rx_got < num_bytes_from_coco) {
        xfer_buffer[rx_got++] = b;
      } else {
        rx_extra++;
      }
    }
  };

  while (true) {
    byte octet;

    bool reset = gpio_get(G_RESET);
    if (reset == false) {  // Active Low
      printf("\nOperate got RESET\n");
      break;
    }

    pump_fifos();

    ////////////// From MCP
    // Attempt to get a byte from the MCP.
    // If we get one, add it to the McpBuf.
    if (TryGetByte(&octet)) {
      McpBuf.Put(octet);
    }

    if (count > 0 && !warned_smS && !pio_sm_is_tx_fifo_empty(pio0, smS) &&
        absolute_time_diff_us(last_cmd_time, get_absolute_time()) > 100000) {
      warned_smS = true;
      printf("[WARN: smS 'b' unread >100ms, last_cmd=%u smS=%u smR=%u tx=%u/%u smW=%u rx=%u/%u]\n",
             last_cmd, pio_sm_get_tx_fifo_level(pio0, smS),
             pio_sm_get_tx_fifo_level(pio0, smR), tx_idx, tx_len,
             pio_sm_get_rx_fifo_level(pio1, smW), rx_got, num_bytes_from_coco);
    }
    ////////////// From COCO

    if (TryFifoGet(pio1, smC, &octet)) {  // octet <- byte via Control Write
      pump_fifos();
      const byte cmd_octet = octet;
      last_cmd = cmd_octet;
      last_cmd_time = get_absolute_time();
      warned_smS = false;

      if (1 <= cmd_octet && cmd_octet <= 100) {
        // COCO READS n BYTES FROM MCP.
        uint n = cmd_octet;

        uint buffered;
        bool warned_wait = false;
        absolute_time_t wait_start = get_absolute_time();
        do {
          if (gpio_get(G_RESET) == false) {
            printf("\nOperate got RESET while waiting for %d bytes (have %d)\n", n, McpBuf.NumBytesBuffered());
            return;
          }
          if (TryGetByte(&octet)) {
            McpBuf.Put(octet);
          }
          buffered = McpBuf.NumBytesBuffered();
          if (!warned_wait && buffered < n &&
              absolute_time_diff_us(wait_start, get_absolute_time()) > 100000) {
            warned_wait = true;
            printf("[WARN: stalled >100ms waiting for %u bytes, have %u]\n", n, buffered);
          }
        } while (buffered < n);

        if (tx_idx < tx_len || !pio_sm_is_tx_fifo_empty(pio0, smR)) {
          printf("[WARN: smR leftover before cmd=%u: tx=%u/%u fifo=%u]\n",
                 cmd_octet, tx_idx, tx_len, pio_sm_get_tx_fifo_level(pio0, smR));
          pio_sm_clear_fifos(pio0, smR);
        }

        for (uint i = 0; i < n; i++) {
          xfer_buffer[i] = McpBuf.Take();
        }
        tx_idx = 0;
        tx_len = n;
        pump_fifos();  // Prime smR TX FIFO BEFORE pushing 'b'!

      } else if (101 <= cmd_octet && cmd_octet <= 200) {
        // COCO WRITES n BYTES TO MCP.
        uint n = cmd_octet - 100;

        if (num_bytes_from_coco != 0) {
          printf(
              "Got octet %d but num_bytes_from_coco is %d and it should be "
              "zero.\n",
              cmd_octet, num_bytes_from_coco);
          Panic();
        }

        if (rx_extra > 0 || !pio_sm_is_rx_fifo_empty(pio1, smW)) {
          printf("[WARN: smW leftover before cmd=%u: extra=%u fifo=%u]\n",
                 cmd_octet, rx_extra, pio_sm_get_rx_fifo_level(pio1, smW));
          pio_sm_clear_fifos(pio1, smW);
        }

        num_bytes_from_coco = n;
        rx_got = 0;
        rx_extra = 0;

      } else if (cmd_octet == 250) {
        // QUERY SIZE OF MCP IN BUFFER
        if (tx_idx < tx_len || !pio_sm_is_tx_fifo_empty(pio0, smR)) {
          printf("[WARN: smR leftover before cmd=250: tx=%u/%u fifo=%u]\n",
                 tx_idx, tx_len, pio_sm_get_tx_fifo_level(pio0, smR));
          pio_sm_clear_fifos(pio0, smR);
        }

        uint size = McpBuf.NumBytesBuffered();

        xfer_buffer[0] = (byte)(size >> 8);
        xfer_buffer[1] = (byte)(size >> 0);
        tx_idx = 0;
        tx_len = 2;
        pump_fifos();  // Prime smR TX FIFO BEFORE pushing 'b'!

      } else if (cmd_octet == 251) {
        // PUSH num_bytes_from_coco TO MCP.
        pump_fifos();

        if (!(1 <= num_bytes_from_coco && num_bytes_from_coco <= 100)) {
          printf("Got octet %d (PUSH) but num_bytes_from_coco is %d\n", cmd_octet,
                 num_bytes_from_coco);
          Panic();
        }
        if (rx_got != num_bytes_from_coco || rx_extra != 0) {
          printf("[WARN: PUSH got=%u/%u extra=%u smW_pc=%u g_wd=%d]\n",
                 rx_got, num_bytes_from_coco, rx_extra,
                 pio_sm_get_pc(pio1, smW), gpio_get(G_WD));
        }

        // First byte of the group is 128 plus the size of the payload.
        // Followed by that many payload bytes.
        PutByte(128 + num_bytes_from_coco);
        // Now send that many data bytes.
        for (uint i = 0; i < num_bytes_from_coco; i++) {
          PutByte(xfer_buffer[i]);
        }
        num_bytes_from_coco = 0;
        rx_got = 0;
        rx_extra = 0;

      } else if (cmd_octet == 252) {
        // Bonobo Presence Query
        McpBuf.Reset();
        tx_idx = tx_len = 0;
        rx_got = rx_extra = num_bytes_from_coco = 0;

      } else if (cmd_octet == 249) {
        // Start the 2000 Hz Timer
        TimerStart(500 /* 2000 Hz */);

      } else if (cmd_octet == 248) {
        // Start the Programmable Timer,
        // First, use command 102 to write 2 bytes to the xfer_buffer.
        pump_fifos();
        if (rx_got != num_bytes_from_coco || rx_extra != 0) {
          printf("[WARN: cmd=248 got=%u/%u extra=%u smW_pc=%u g_wd=%d buf=%02x %02x]\n",
                 rx_got, num_bytes_from_coco, rx_extra,
                 pio_sm_get_pc(pio1, smW), gpio_get(G_WD),
                 xfer_buffer[0], xfer_buffer[1]);
        }
        uint micros = (((uint)xfer_buffer[0]) << 8) + (uint)xfer_buffer[1];
        TimerStart(micros);
        num_bytes_from_coco = 0;
        rx_got = 0;
        rx_extra = 0;

      } else {
        printf("\n[%d] Panic: bad command byte %d\n", count, cmd_octet);
        Panic();
      }  // what octet

      if (!pio_sm_is_tx_fifo_empty(pio0, smS)) {
        printf("[WARN: smS fifo non-empty after cmd=%d]\n", cmd_octet);
      }
      FifoPut(pio0, smS, 'b');  // Good Status is 'b' for bonobo.

      count++;
    }  // if TryFifoGet -> octet
  } // while true
} // OperatePortals

void SpoonFeed(PIO pio) {
  constexpr uint sm = 0;  // Only uses sm0.

  bool reset;
  bool led = false;
  do {
    led = !led;
    SetLED(led);      // toggle the LED
    sleep_ms(50);  // every 50 ms

    // wait for RESET to activate
    reset = gpio_get(G_RESET);
  } while (reset == true);
  printf("SpoonFeed: Got reset.\n");

  // void pio_sm_set_pins_with_mask (PIO pio, uint sm, uint32_t pin_values,
  // uint32_t pin_mask) Lower HALT and SPOON to 0.
  pio_sm_set_pins_with_mask(pio, sm, /*values*/ 0x5u << 16,
                            /*mask*/ 0xFu << 16);

  sleep_ms(100);
  printf(" Debounced. ");

  do {
    // wait for RESET to finish
    sleep_ms(50);
    reset = gpio_get(G_RESET);
  } while (reset == false);
  printf(" Reset gone. ");

  sleep_ms(400);  // Time for other hardware to reset.
  printf(" Slept.\n");

  ///////////////////////////////
  //
  //  Spoon feed Reset Vector.

  pio_clear_instruction_memory(pio);
  const uint offsetVectorProgram = pio_add_program(pio, &vector_pio_program);
  vector_program_init(pio, sm, offsetVectorProgram);

  // FF=outputs $8888=reset_vector 00=inputs
  pio_sm_put(pio, sm, 0x008888FF);
  pio_sm_set_enabled(pio, sm, true);   // Run.
  sleep_us(20);                        // long enough.
  pio_sm_set_enabled(pio, sm, false);  // Stop.

  ///////////////////////////////
  //
  //  smF  (for six-byte fetch sequences)

  pio_clear_instruction_memory(pio);
  const uint offsetSpoonProgram = pio_add_program(pio, &spoon_pio_program);
  spoon_program_init(pio, sm, offsetSpoonProgram);

  // TODO: fix the data to work on COCO1 & 2.
  const unsigned short* startF = COCO3_INIT_DATA;
  const unsigned short* limitF =
      (const unsigned short*)((char*)COCO3_INIT_DATA + sizeof COCO3_INIT_DATA);

  for (const unsigned short* p = startF; p < limitF; p += 2) {
    uint addr = p[0];
    uint value = p[1];  // one-byte value to put at addr.
    uint w1 = ((value & 0xFF) << 24) | 0xCCFF;  // CC = LDD immediate
    uint w2 =
        ((addr & 0xFF) << 16) | (addr & 0xFF00) | 0xF7;  // F7 = STB extended
    pio_sm_put(pio, sm, w1);
    pio_sm_put(pio, sm, w2);

    pio_sm_exec(pio, sm,
                offsetSpoonProgram);    // Jump to start of spoon_pio_program
    pio_sm_set_enabled(pio, sm, true);  // Run.
    sleep_us(20);  // long enough for unhalting & two instructions.
    pio_sm_set_enabled(pio, sm, false);  // Stop.
  }

  // The big table PairsOfWords contains pairs of words (representing two
  // opcodes each) premade ready for shoving into the FIFO of sm with
  // pio_sm_put.
  const unsigned int* start2 = PairsOfWords;
  const unsigned int* limit2 =
      (const unsigned int*)((char*)PairsOfWords + sizeof PairsOfWords);

  for (const unsigned int* p = start2; p < limit2; p += 2) {
    pio_sm_put(pio, sm, p[0]);
    pio_sm_put(pio, sm, p[1]);

    pio_sm_exec(pio, sm,
                offsetSpoonProgram);    // Jump to start of spoon_pio_program
    pio_sm_set_enabled(pio, sm, true);  // Run.
    sleep_us(20);  // long enough for unhalting & two instructions.
    pio_sm_set_enabled(pio, sm, false);  // Stop.
  }

  // void pio_sm_set_pins_with_mask (PIO pio, uint sm, uint32_t pin_values,
  // uint32_t pin_mask) Raise HALT and SPOON to 1.
  pio_sm_set_pins_with_mask(pio, sm, /*values*/ 0xFu << 16,
                            /*mask*/ 0xFu << 16);

}  // SpoonFeed

void InitializePins(PIO pio) {
  constexpr bool IN = false;  // pin directions
  constexpr bool OUT = true;
  uint sm = 0;
  pio_sm_restart(pio, sm);

  // Always inputs: GPIO can own them.
  InPin(G_RESET);  // reset
  InPin(G_ECLK);   // E clock
  InPin(G_WC);     // Write Control
  InPin(G_RC);     // Read Control == Status
  InPin(G_WD);     // Write Data
  InPin(G_RD);     // Read Data

  // GPIO Outputs.  Not used by PIO.
  OutPin(G_LED, 1);
  OutPin(G_CART, 1);
  OutPin(G_NMI, 1);

  // Owned by PIO: Data Bus.
  for (uint pin = 8; pin < 16; pin++) {
    pio_gpio_init(pio, pin);
  }
  pio_sm_set_consecutive_pindirs(pio, sm, /*begin*/ 8, /*size*/ 8, IN);

  // Owned by PIO: Side Sets (Spoon, Dir, Halt, Slenb)
  for (uint pin = 16; pin < 20; pin++) {
    pio_gpio_init(pio, pin);
  }

  pio_sm_set_consecutive_pindirs(pio, sm, /*begin*/ 16, /*size*/ 4, OUT);

  // Quickly HALT before Coco goes too crazy.
  // void pio_sm_set_pins_with_mask (PIO pio, uint sm, uint32_t pin_values,
  // uint32_t pin_mask)
  pio_sm_set_pins_with_mask(pio, sm, 0x5u << 16, 0xFu << 16);
} // InitializePins

int main2() {
  McpBuf.Reset();

  const PIO pio = pio0;  // Only use pio0.

  InitializePins(pio);

  stdio_usb_init();
  printf("*** HELLO BONOBO\n");

  // Debugging: Put a distinctive pattern in xfer_buffer, to see if it is
  // changed.
  for (uint i = 0; i < sizeof xfer_buffer; i++) {
    xfer_buffer[i] =
        (byte)(i ^ 8);  // counts 8 to 15, then 0 to 7, then 24 to 31...
  }

  while (true) {
    InitializePins(pio);
    SpoonFeed(pio);

    StartPortals();
    OperatePortals();
    StopPortals();
  }
}  // main2

int main() {
  int x = setjmp(restart_jmp_buf);
  if (x) printf("\n*** RESTART\n");
  main2();
}
