// CAN bootloader for the B-G431B-ESC1 (STM32G431CB). Lives in the first 8 KB
// of flash; the application starts at APP_BASE. Protocol: PROTOCOL.md
// ("Bootloader"). Bare-metal, HSI16, polling FDCAN1 @ 500 kbit classic CAN.
//
// Boot flow: RAM magic RUN -> jump to app before touching any peripheral.
// Otherwise announce on CAN and listen BOOT_WINDOW_MS for a PING; stay in the
// bootloader when one arrives, when the app asked for it (magic STAY) or when
// no valid app is present. A valid app requires a sane vector table; the host
// writes the vector block last, so an interrupted update never boots.
//
// Board identity (motor id, termination) lives in the config page at the end
// of flash, written only here (SETCFG, addressed by a hash of the 96-bit UID)
// and read by the app too. No valid config -> ID_UNASSIGNED.

#include <stdint.h>
#include <stddef.h>
#include "stm32g4xx.h"

#define BL_VERSION 2

#define FLASH_PAGE      2048u
#define APP_BASE        0x08002000u
#define CFG_ADDR        (FLASH_BASE + 126u * 1024u)  // last page
#define APP_END         CFG_ADDR
#define APP_SIZE        (APP_END - APP_BASE)
#define RAM_START       0x20000000u
#define RAM_END         0x20008000u

#define MAGIC_ADDR      (*(volatile uint32_t*)RAM_START)  // outside BL .data/.bss
#define MAGIC_STAY      0xB007CA11u   // app -> bootloader: stay for an update
#define MAGIC_RUN       0xA9905EEDu   // bootloader -> itself: jump to app

#define BOOT_WINDOW_MS  200u
#define IDLE_TIMEOUT_MS 60000u        // stay mode, valid app, no traffic -> app
#define ANNOUNCE_MS     1000u

#define ID_CMD_BASE     0x700u
#define ID_DATA_BASE    0x740u
#define ID_RSP_BASE     0x780u
#define ID_BCAST        0x7C0u        // every node, app or bootloader

#define ID_UNASSIGNED   63u
#define CFG_MAGIC       0x47464345u   // "ECFG"
#define CFG_TERM        0x01u
#define SLOT_MS         4u            // DISCOVER reply spread: 64 slots

enum { OP_PING = 0x01, OP_ERASE = 0x02, OP_COMMIT = 0x03, OP_CRC = 0x04,
       OP_RUN = 0x05, OP_DISCOVER = 0x06, OP_SETCFG = 0x07 };
enum { ST_OK = 0, ST_BADOP = 1, ST_RANGE = 2, ST_CRC = 3, ST_LOST = 4,
       ST_NOT_ERASED = 5, ST_FLASH = 6, ST_NOAPP = 7 };

#define BLOCK_MAX 256u

// read by the app (hello byte 7)
__attribute__((section(".blinfo"), used))
const uint32_t bl_info[4] = {0x444C4243u /* "CBLD" */, BL_VERSION, APP_BASE, 0};

extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack;

static volatile uint32_t ms;
static uint8_t motor_id = ID_UNASSIGNED;
static uint8_t cfg_flags;         // CFG_* bits of a valid config
static uint8_t cfg_valid;
static uint32_t uid_hash;
static uint8_t disc_pending;
static uint32_t disc_due;
static uint8_t blk[BLOCK_MAX];
static uint32_t blk_len;
static uint8_t blk_bad;           // overflow or FIFO overrun since last reset

void* memcpy(void* d, const void* s, size_t n) {
  uint8_t* dp = d; const uint8_t* sp = s;
  while (n--) *dp++ = *sp++;
  return d;
}
void* memset(void* d, int c, size_t n) {
  uint8_t* dp = d;
  while (n--) *dp++ = (uint8_t)c;
  return d;
}

static uint32_t rd32(const uint8_t* p) {
  return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24);
}
static uint32_t rd24(const uint8_t* p) { return p[0] | (p[1] << 8) | (p[2] << 16); }
static void wr32(uint8_t* p, uint32_t v) {
  p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24;
}

static int app_valid(void) {
  const uint32_t* v = (const uint32_t*)APP_BASE;
  uint32_t sp = v[0], pc = v[1];
  return sp > RAM_START && sp <= RAM_END && (sp & 3) == 0 &&
         (pc & 1) && pc >= APP_BASE && pc < APP_END;
}

__attribute__((noreturn)) static void start_app(void) {
  const uint32_t* v = (const uint32_t*)APP_BASE;
  SCB->VTOR = APP_BASE;
  __asm volatile("msr msp, %0\n bx %1" ::"r"(v[0]), "r"(v[1]));
  __builtin_unreachable();
}

// ---------------- CAN (FDCAN1, fixed G4 message RAM layout) ----------------
#define MRAM          SRAMCAN_BASE
#define MRAM_FLS      (MRAM + 0x000u)  // 28 std filters x 1 word
#define MRAM_RF0      (MRAM + 0x0B0u)  // 3 elements x 18 words
#define MRAM_TXB      (MRAM + 0x278u)  // 3 elements x 18 words
#define MRAM_ELEM     72u
#define MRAM_SIZE     0x350u

static void can_init(void) {
  RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN | RCC_AHB2ENR_GPIOCEN;
  RCC->CCIPR = (RCC->CCIPR & ~RCC_CCIPR_FDCANSEL) | (2u << RCC_CCIPR_FDCANSEL_Pos);
  RCC->APB1ENR1 |= RCC_APB1ENR1_FDCANEN;
  (void)RCC->APB1ENR1;

  // PC11 transceiver SHDN low = on, PC14 termination per config, PC6 LED
  GPIOC->ODR &= ~((1u << 11) | (1u << 14) | (1u << 6));
  if (cfg_flags & CFG_TERM) GPIOC->ODR |= 1u << 14;
  GPIOC->MODER = (GPIOC->MODER & ~((3u << 22) | (3u << 28) | (3u << 12))) |
                 (1u << 22) | (1u << 28) | (1u << 12);

  // PA11 RX, PB9 TX: AF9
  GPIOA->AFR[1] = (GPIOA->AFR[1] & ~(0xFu << 12)) | (9u << 12);
  GPIOA->MODER = (GPIOA->MODER & ~(3u << 22)) | (2u << 22);
  GPIOB->AFR[1] = (GPIOB->AFR[1] & ~(0xFu << 4)) | (9u << 4);
  GPIOB->OSPEEDR |= 2u << 18;
  GPIOB->MODER = (GPIOB->MODER & ~(3u << 18)) | (2u << 18);

  FDCAN1->CCCR |= FDCAN_CCCR_INIT;
  while (!(FDCAN1->CCCR & FDCAN_CCCR_INIT)) {}
  FDCAN1->CCCR |= FDCAN_CCCR_CCE;
  FDCAN1->CCCR &= ~(FDCAN_CCCR_FDOE | FDCAN_CCCR_BRSE | FDCAN_CCCR_DAR);

  // 16 MHz kernel, brp 1, 1+27+4 = 32 tq -> 500 kbit, SP 87.5 %
  FDCAN1->NBTP = (3u << FDCAN_NBTP_NSJW_Pos) | (0u << FDCAN_NBTP_NBRP_Pos) |
                 (26u << FDCAN_NBTP_NTSEG1_Pos) | (3u << FDCAN_NBTP_NTSEG2_Pos);

  for (uint32_t a = 0; a < MRAM_SIZE; a += 4) *(volatile uint32_t*)(MRAM + a) = 0;
  // dual-ID std filters -> FIFO0
  volatile uint32_t* fls = (volatile uint32_t*)MRAM_FLS;
  fls[0] = (1u << 30) | (1u << 27) | ((ID_CMD_BASE + motor_id) << 16) |
           (ID_DATA_BASE + motor_id);
  fls[1] = (1u << 30) | (1u << 27) | (ID_BCAST << 16) | ID_BCAST;
  FDCAN1->RXGFC = (2u << FDCAN_RXGFC_LSS_Pos) | (2u << FDCAN_RXGFC_ANFS_Pos) |
                  (2u << FDCAN_RXGFC_ANFE_Pos) | FDCAN_RXGFC_RRFS | FDCAN_RXGFC_RRFE;
  FDCAN1->TXBC = 0;  // FIFO mode

  FDCAN1->CCCR &= ~FDCAN_CCCR_INIT;
  while (FDCAN1->CCCR & FDCAN_CCCR_INIT) {}
}

static void can_send(uint32_t id, const uint8_t* d, uint32_t len) {
  if (FDCAN1->TXFQS & FDCAN_TXFQS_TFQF) return;
  uint32_t idx = (FDCAN1->TXFQS >> FDCAN_TXFQS_TFQPI_Pos) & 3u;
  volatile uint32_t* e = (volatile uint32_t*)(MRAM_TXB + idx * MRAM_ELEM);
  uint8_t b[8] = {0};
  memcpy(b, d, len);
  e[0] = id << 18;
  e[1] = len << 16;
  e[2] = rd32(b);
  e[3] = rd32(b + 4);
  FDCAN1->TXBAR = 1u << idx;
}

static void can_tx_flush(void) {
  uint32_t t0 = ms;
  while (FDCAN1->TXBRP && ms - t0 < 20) {}
}

static int can_recv(uint32_t* id, uint8_t* d, uint32_t* len) {
  if (!(FDCAN1->RXF0S & FDCAN_RXF0S_F0FL)) return 0;
  uint32_t idx = (FDCAN1->RXF0S >> FDCAN_RXF0S_F0GI_Pos) & 3u;
  volatile uint32_t* e = (volatile uint32_t*)(MRAM_RF0 + idx * MRAM_ELEM);
  *id = (e[0] >> 18) & 0x7FFu;
  uint32_t dlc = (e[1] >> 16) & 0xFu;
  *len = dlc > 8 ? 8 : dlc;
  wr32(d, e[2]);
  wr32(d + 4, e[3]);
  FDCAN1->RXF0A = idx;
  return 1;
}

static void reply(const uint8_t* d, uint32_t len) {
  can_send(ID_RSP_BASE + motor_id, d, len);
}

// ---------------- flash ----------------
static void flash_unlock(void) {
  if (FLASH->CR & FLASH_CR_LOCK) {
    FLASH->KEYR = 0x45670123u;
    FLASH->KEYR = 0xCDEF89ABu;
  }
  FLASH->SR = FLASH->SR;  // clear stale error flags (rc_w1)
}

static int flash_wait(void) {
  while (FLASH->SR & FLASH_SR_BSY) {}
  uint32_t err = FLASH->SR & (FLASH_SR_OPERR | FLASH_SR_PROGERR | FLASH_SR_WRPERR |
                              FLASH_SR_PGAERR | FLASH_SR_SIZERR | FLASH_SR_PGSERR |
                              FLASH_SR_MISERR | FLASH_SR_FASTERR);
  FLASH->SR = FLASH->SR;
  return err ? -1 : 0;
}

static int flash_erase_page(uint32_t page) {
  FLASH->CR = FLASH_CR_PER | (page << FLASH_CR_PNB_Pos);
  FLASH->CR |= FLASH_CR_STRT;
  int r = flash_wait();
  FLASH->CR = 0;
  return r;
}

static int flash_program_dw(uint32_t addr, uint32_t lo, uint32_t hi) {
  FLASH->CR = FLASH_CR_PG;
  *(volatile uint32_t*)addr = lo;
  __ISB();
  *(volatile uint32_t*)(addr + 4) = hi;
  int r = flash_wait();
  FLASH->CR = 0;
  return r;
}

static void flash_lock(void) { FLASH->CR = FLASH_CR_LOCK; }

// ---------------- CRC-32 (zlib/IEEE), hardware unit ----------------
static uint32_t crc32(const uint8_t* p, uint32_t n) {
  CRC->CR = (3u << CRC_CR_REV_IN_Pos) | CRC_CR_REV_OUT | CRC_CR_RESET;
  for (uint32_t i = 0; i + 4 <= n; i += 4) CRC->DR = rd32(p + i);
  CRC->CR = (1u << CRC_CR_REV_IN_Pos) | CRC_CR_REV_OUT;
  for (uint32_t i = n & ~3u; i < n; i++) *(volatile uint8_t*)&CRC->DR = p[i];
  return CRC->DR ^ 0xFFFFFFFFu;
}

// ---------------- config page ----------------
// record: magic, (1 | id << 8 | flags << 16), reserved 0xFFFFFFFF, crc32 of
// the first 12 bytes. Only the first 16 bytes of the page are used.
static void cfg_load(void) {
  const uint32_t* c = (const uint32_t*)CFG_ADDR;
  uint32_t w[4] = {c[0], c[1], c[2], c[3]};
  uint8_t id = (w[1] >> 8) & 0xFF;
  cfg_valid = w[0] == CFG_MAGIC && (w[1] & 0xFF) == 1 && id < ID_UNASSIGNED &&
              crc32((const uint8_t*)w, 12) == w[3];
  motor_id = cfg_valid ? id : ID_UNASSIGNED;
  cfg_flags = cfg_valid ? (w[1] >> 16) & 0xFF : 0;
  int blank = (w[0] & w[1] & w[2] & w[3]) == 0xFFFFFFFFu;
  if (!cfg_valid && !blank) {  // torn/garbage record: blank it so the app reads cleanly
    flash_unlock();
    flash_erase_page((CFG_ADDR - FLASH_BASE) / FLASH_PAGE);
    flash_lock();
  }
}

static uint8_t cfg_store(uint8_t id, uint8_t flags) {
  uint32_t w[4] = {CFG_MAGIC, 1u | ((uint32_t)id << 8) | ((uint32_t)flags << 16),
                   0xFFFFFFFFu, 0};
  w[3] = crc32((const uint8_t*)w, 12);
  flash_unlock();
  uint8_t st = flash_erase_page((CFG_ADDR - FLASH_BASE) / FLASH_PAGE) ? ST_FLASH : ST_OK;
  if (st == ST_OK && id != ID_UNASSIGNED &&
      (flash_program_dw(CFG_ADDR, w[0], w[1]) || flash_program_dw(CFG_ADDR + 8, w[2], w[3])))
    st = ST_FLASH;
  flash_lock();
  return st;
}

// ---------------- commands ----------------
static int stay;

static uint8_t state_flags(void) {
  return (app_valid() ? 1 : 0) | (stay ? 2 : 0) | (cfg_valid ? 4 : 0) |
         ((cfg_flags & CFG_TERM) ? 8 : 0);
}

static void send_info(uint8_t op) {
  uint8_t r[8] = {op, BL_VERSION, motor_id, state_flags()};
  wr32(r + 4, *(const uint32_t*)UID_BASE);
  reply(r, 8);
}

static uint8_t do_erase(uint32_t size, uint8_t* npages) {
  *npages = 0;
  if (size == 0 || size > APP_SIZE) return ST_RANGE;
  uint32_t first = (APP_BASE - FLASH_BASE) / FLASH_PAGE;
  uint32_t n = (size + FLASH_PAGE - 1) / FLASH_PAGE;
  uint8_t st = ST_OK;
  flash_unlock();
  // vector page first: from here on the app counts as invalid
  for (uint32_t i = 0; i < n; i++) {
    if (flash_erase_page(first + i)) { st = ST_FLASH; break; }
    *npages = i + 1;
  }
  flash_lock();
  return st;
}

static uint8_t do_commit(uint32_t off, uint32_t crc) {
  if (blk_bad) return ST_LOST;
  if (blk_len == 0 || (blk_len & 7) || (off & 7) || off > APP_SIZE ||
      blk_len > APP_SIZE - off)
    return ST_RANGE;
  if (crc32(blk, blk_len) != crc) return ST_CRC;
  uint8_t st = ST_OK;
  flash_unlock();
  for (uint32_t i = 0; i < blk_len; i += 8) {
    uint32_t a = APP_BASE + off + i;
    uint32_t lo = rd32(blk + i), hi = rd32(blk + i + 4);
    volatile const uint32_t* f = (volatile const uint32_t*)a;
    if (f[0] == lo && f[1] == hi) continue;  // already written (retried block)
    if (f[0] != 0xFFFFFFFFu || f[1] != 0xFFFFFFFFu) { st = ST_NOT_ERASED; break; }
    if (flash_program_dw(a, lo, hi) || f[0] != lo || f[1] != hi) { st = ST_FLASH; break; }
  }
  flash_lock();
  return st;
}

__attribute__((noreturn)) static void run_app(void) {
  can_tx_flush();
  MAGIC_ADDR = MAGIC_RUN;
  NVIC_SystemReset();
}

// identity in 3 frames: UID bytes 0-5, 6-11, then id / flags / versions
static void send_identity(void) {
  const uint8_t* u = (const uint8_t*)UID_BASE;
  uint8_t r[8] = {OP_DISCOVER, 0};
  memcpy(r + 2, u, 6);
  reply(r, 8);
  r[1] = 1;
  memcpy(r + 2, u + 6, 6);
  reply(r, 8);
  uint8_t r2[8] = {OP_DISCOVER, 2, motor_id, state_flags(), BL_VERSION, 0, 0, 0};
  reply(r2, 8);
}

// broadcast: DISCOVER [nonce] / SETCFG [uid hash u32, id, flags]
static void handle_bcast(const uint8_t* b, uint32_t len) {
  if (b[0] == OP_DISCOVER && len >= 2) {
    uint8_t k[13];
    memcpy(k, (const uint8_t*)UID_BASE, 12);
    k[12] = b[1];
    disc_due = ms + (crc32(k, 13) & 63u) * SLOT_MS;
    disc_pending = 1;
  } else if (b[0] == OP_SETCFG && len >= 7 && rd32(b + 1) == uid_hash) {
    uint8_t r[4] = {OP_SETCFG, ST_RANGE, b[5], b[6]};
    if (b[5] <= ID_UNASSIGNED) {
      r[1] = cfg_store(b[5], b[6]);
      if (r[1] == ST_OK) motor_id = b[5];
    }
    reply(r, 4);
    if (r[1] != ST_OK) return;
    if (app_valid()) run_app();
    can_tx_flush();
    MAGIC_ADDR = MAGIC_STAY;  // reboot to pick up the new identity
    NVIC_SystemReset();
  }
}

static void handle_cmd(const uint8_t* b, uint32_t len) {
  uint8_t r[8] = {b[0], ST_OK};
  switch (b[0]) {
    case OP_PING:
      blk_len = 0; blk_bad = 0;
      send_info(OP_PING);
      return;
    case OP_ERASE:
      if (len < 5) { r[1] = ST_RANGE; break; }
      r[1] = do_erase(rd32(b + 1), &r[2]);
      reply(r, 3);
      return;
    case OP_COMMIT: {
      if (len < 8) { r[1] = ST_RANGE; break; }
      uint32_t off = rd24(b + 1);
      r[1] = do_commit(off, rd32(b + 4));
      r[2] = blk_len; r[3] = blk_len >> 8;
      r[4] = off; r[5] = off >> 8; r[6] = off >> 16;
      blk_len = 0; blk_bad = 0;
      reply(r, 7);
      return;
    }
    case OP_CRC: {
      uint32_t off = len >= 7 ? rd24(b + 1) : 0, n = len >= 7 ? rd24(b + 4) : 0;
      if (len < 7 || off > APP_SIZE || n > APP_SIZE - off) { r[1] = ST_RANGE; break; }
      wr32(r + 2, crc32((const uint8_t*)(APP_BASE + off), n));
      reply(r, 6);
      return;
    }
    case OP_RUN:
      if (!app_valid()) { r[1] = ST_NOAPP; break; }
      reply(r, 2);
      run_app();
    default:
      r[1] = ST_BADOP;
  }
  reply(r, 2);
}

void SysTick_Handler(void) { ms++; }

static void main_loop(int stay_requested) {
  // caches off: CPU reads of freshly erased/programmed flash must not hit stale lines
  FLASH->ACR &= ~(FLASH_ACR_ICEN | FLASH_ACR_DCEN);
  FLASH->ACR |= FLASH_ACR_ICRST | FLASH_ACR_DCRST;
  FLASH->ACR &= ~(FLASH_ACR_ICRST | FLASH_ACR_DCRST);
  RCC->AHB1ENR |= RCC_AHB1ENR_CRCEN;

  SysTick->LOAD = 16000u - 1;  // HSI16 -> 1 ms
  SysTick->VAL = 0;
  SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk |
                  SysTick_CTRL_ENABLE_Msk;

  uid_hash = crc32((const uint8_t*)UID_BASE, 12);
  cfg_load();
  can_init();
  stay = stay_requested || !app_valid();
  send_info(OP_PING);

  uint32_t t_boot = ms, t_act = ms, t_ann = ms;
  for (;;) {
    uint32_t id, len;
    uint8_t b[8];
    if (FDCAN1->IR & FDCAN_IR_RF0L) { FDCAN1->IR = FDCAN_IR_RF0L; blk_bad = 1; }
    while (can_recv(&id, b, &len)) {
      if (id == ID_BCAST) {
        if (len >= 1) handle_bcast(b, len);
        continue;
      }
      t_act = ms;
      if (id == ID_DATA_BASE + motor_id) {
        if (blk_len + len > BLOCK_MAX) blk_bad = 1;
        else { memcpy(blk + blk_len, b, len); blk_len += len; }
      } else if (len >= 1) {
        stay = 1;
        handle_cmd(b, len);
      }
    }
    uint32_t now = ms;
    if (disc_pending && (int32_t)(now - disc_due) >= 0) {
      disc_pending = 0;
      send_identity();
    }
    if (!stay && now - t_boot >= BOOT_WINDOW_MS) run_app();
    if (stay && now - t_act >= IDLE_TIMEOUT_MS && app_valid()) run_app();
    if (stay && now - t_act >= ANNOUNCE_MS && now - t_ann >= ANNOUNCE_MS) {
      t_ann = now;
      send_info(OP_PING);
    }
    if (stay) GPIOC->ODR = (GPIOC->ODR & ~(1u << 6)) | (((now >> 7) & 1u) << 6);
  }
}

__attribute__((noreturn)) void Reset_Handler(void) {
  uint32_t m = MAGIC_ADDR;
  MAGIC_ADDR = 0;
  if (m == MAGIC_RUN && app_valid()) start_app();

  uint32_t *s = &_sidata, *d = &_sdata;
  while (d < &_edata) *d++ = *s++;
  for (d = &_sbss; d < &_ebss;) *d++ = 0;

  main_loop(m == MAGIC_STAY);
  for (;;) {}
}

static void Default_Handler(void) { for (;;) {} }

// flash double-ECC error (torn write): drop it so reads just return garbage
static void NMI_Handler(void) {
  if (FLASH->ECCR & FLASH_ECCR_ECCD) FLASH->ECCR |= FLASH_ECCR_ECCD;
  else for (;;) {}
}

__attribute__((section(".isr_vector"), used))
void (* const vectors[16])(void) = {
    (void (*)(void))&_estack, Reset_Handler, NMI_Handler, Default_Handler,
    Default_Handler, Default_Handler, Default_Handler, 0, 0, 0, 0,
    Default_Handler, Default_Handler, 0, Default_Handler, SysTick_Handler,
};
