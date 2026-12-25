
#include <assert.h>
#include <stdio.h>
#include "hashtab.h"
#include "mem.h"
#include "utils.h"

u32 hash_init_val = 0;

/*
 * My best guess at if you are big-endian or little-endian.  This may
 * need adjustment.
 */
#if (defined(__BYTE_ORDER) && defined(__LITTLE_ENDIAN__) &&             \
     __BYTE_ORDER == __LITTLE_ENDIAN__) ||                              \
  (defined(i386) || defined(__i386__) || defined(__i486__) ||           \
   defined(__i586__) || defined(__i686__) || defined(vax) || defined(MIPSEL))
# define HASH_LITTLE_ENDIAN 1
# define HASH_BIG_ENDIAN 0
#elif (defined(__BYTE_ORDER) && defined(__BIG_ENDIAN__) &&              \
       __BYTE_ORDER == __BIG_ENDIAN__) ||                               \
  (defined(sparc) || defined(POWERPC) || defined(mc68000) || defined(sel))
# define HASH_LITTLE_ENDIAN 0
# define HASH_BIG_ENDIAN 1
#else
# define HASH_LITTLE_ENDIAN 0
# define HASH_BIG_ENDIAN 0
#endif

#ifdef HASH_LITTLE_ENDIAN
#define  _hashlittle hash
#else
#define _hashbig hash
#endif

#define rot(x,k) (((x)<<(k)) | ((x)>>(32-(k))))

/*
  -----------------------------------------------------------------------------
  mix -- mix 3 32-bit values reversibly.

  This is reversible, so any information in (a,b,c) before mix() is
  still in (a,b,c) after mix().

  If four pairs of (a,b,c) inputs are run through mix(), or through
  mix() in reverse, there are at least 32 bits of the output that
  are sometimes the same for one pair and different for another pair.
  This was tested for:
  * pairs that differed by one bit, by two bits, in any combination
  of top bits of (a,b,c), or in any combination of bottom bits of
  (a,b,c).
  * "differ" is defined as +, -, ^, or ~^.  For + and -, I transformed
  the output delta to a Gray code (a^(a>>1)) so a string of 1's (as
  is commonly produced by subtraction) look like a single 1-bit
  difference.
  * the base values were pseudorandom, all zero but one bit set, or
  all zero plus a counter that starts at zero.

  Some k values for my "a-=c; a^=rot(c,k); c+=b;" arrangement that
  satisfy this are
  4  6  8 16 19  4
  9 15  3 18 27 15
  14  9  3  7 17  3
  Well, "9 15 3 18 27 15" didn't quite get 32 bits diffing
  for "differ" defined as + with a one-bit base and a two-bit delta.  I
  used http://burtleburtle.net/bob/hash/avalanche.html to choose
  the operations, constants, and arrangements of the variables.

  This does not achieve avalanche.  There are input bits of (a,b,c)
  that fail to affect some output bits of (a,b,c), especially of a.  The
  most thoroughly mixed value is c, but it doesn't really even achieve
  avalanche in c.

  This allows some parallelism.  Read-after-writes are good at doubling
  the number of bits affected, so the goal of mixing pulls in the opposite
  direction as the goal of parallelism.  I did what I could.  Rotates
  seem to cost as much as shifts on every machine I could lay my hands
  on, and rotates are much kinder to the top and bottom bits, so I used
  rotates.
  -----------------------------------------------------------------------------
*/
#define mix(a,b,c) {                            \
    a -= c;  a ^= rot(c, 4);  c += b;           \
    b -= a;  b ^= rot(a, 6);  a += c;           \
    c -= b;  c ^= rot(b, 8);  b += a;           \
    a -= c;  a ^= rot(c,16);  c += b;           \
    b -= a;  b ^= rot(a,19);  a += c;           \
    c -= b;  c ^= rot(b, 4);  b += a;           \
  }

/*
  -----------------------------------------------------------------------------
  final -- final mixing of 3 32-bit values (a,b,c) into c

  Pairs of (a,b,c) values differing in only a few bits will usually
  produce values of c that look totally different.  This was tested for
  * pairs that differed by one bit, by two bits, in any combination
  of top bits of (a,b,c), or in any combination of bottom bits of
  (a,b,c).
  * "differ" is defined as +, -, ^, or ~^.  For + and -, I transformed
  the output delta to a Gray code (a^(a>>1)) so a string of 1's (as
  is commonly produced by subtraction) look like a single 1-bit
  difference.
  * the base values were pseudorandom, all zero but one bit set, or
  all zero plus a counter that starts at zero.

  These constants passed:
  14 11 25 16 4 14 24
  12 14 25 16 4 14 24
  and these came close:
  4  8 15 26 3 22 24
  10  8 15 26 3 22 24
  11  8 15 26 3 22 24
  -----------------------------------------------------------------------------
*/
#define final(a,b,c) {                          \
    c ^= b; c -= rot(b,14);                     \
    a ^= c; a -= rot(c,11);                     \
    b ^= a; b -= rot(a,25);                     \
    c ^= b; c -= rot(b,16);                     \
    a ^= c; a -= rot(c,4);                      \
    b ^= a; b -= rot(a,14);                     \
    c ^= b; c -= rot(b,24);                     \
  }

/*
  -----------------------------------------------------------------------------
  hashlittle() -- hash a variable-length key into a 32-bit value
  k       : the key (the unaligned variable-length array of bytes)
  length  : the length of the key, counting by bytes
  initval : can be any 4-byte value
  Returns a 32-bit value.  Every bit of the key affects every bit of
  the return value.  Two keys differing by one or two bits will have
  totally different hash values.

  The best hash table sizes are powers of 2.  There is no need to do
  mod a prime (mod is sooo slow!).  If you need less than 32 bits,
  use a bitmask.  For example, if you need only 10 bits, do
  h = (h & hashmask(10));
  In which case, the hash table should have hashsize(10) elements.

  If you are hashing n strings (uint8_t **)k, do it like this:
  for (i=0, h=0; i<n; ++i) h = hashlittle( k[i], len[i], h);

  By Bob Jenkins, 2006.  bob_jenkins@burtleburtle.net.  You may use this
  code any way you wish, private, educational, or commercial.  It's free.

  Use for hash table lookup, or anything where one collision in 2^^32 is
  acceptable.  Do NOT use for cryptographic purposes.
  -----------------------------------------------------------------------------
*/
uint32_t _hashlittle(const void *key,    /* The key */
                     size_t length)      /* Length of the key */
{

  uint32_t a,b,c;                                          /* internal state */
  union { const void *ptr; size_t i; } u;     /* needed for Mac Powerbook G4 */

  /* Set up the internal state */
  a = b = c = 0xdeadbeef + ((uint32_t)length) + hash_init_val;

  u.ptr = key;
  if (HASH_LITTLE_ENDIAN && ((u.i & 0x3) == 0)) {
    const uint32_t *k = (const uint32_t *)key;         /* read 32-bit chunks */

    /*------ all but last block: aligned reads and affect 32 bits of (a,b,c) */
    while (length > 12) {
      a += k[0];
      b += k[1];
      c += k[2];
      mix(a,b,c);
      length -= 12;
      k += 3;
    }

    /*----------------------------- handle the last (probably partial) block */
    /*
     * "k[2]&0xffffff" actually reads beyond the end of the string, but
     * then masks off the part it's not allowed to read.  Because the
     * string is aligned, the masked-off tail is in the same word as the
     * rest of the string.  Every machine with memory protection I've seen
     * does it on word boundaries, so is OK with this.  But VALGRIND will
     * still catch it and complain.  The masking trick does make the hash
     * noticably faster for short strings (like English words).
     */
#ifndef VALGRIND

    switch(length) {
    case 12: c+=k[2]; b+=k[1]; a+=k[0]; break;
    case 11: c+=k[2]&0xffffff; b+=k[1]; a+=k[0]; break;
    case 10: c+=k[2]&0xffff; b+=k[1]; a+=k[0]; break;
    case 9 : c+=k[2]&0xff; b+=k[1]; a+=k[0]; break;
    case 8 : b+=k[1]; a+=k[0]; break;
    case 7 : b+=k[1]&0xffffff; a+=k[0]; break;
    case 6 : b+=k[1]&0xffff; a+=k[0]; break;
    case 5 : b+=k[1]&0xff; a+=k[0]; break;
    case 4 : a+=k[0]; break;
    case 3 : a+=k[0]&0xffffff; break;
    case 2 : a+=k[0]&0xffff; break;
    case 1 : a+=k[0]&0xff; break;
    case 0 : return c;              /* zero length strings require no mixing */
    }

#else /* make valgrind happy */
    const uint8_t *k8 = (const uint8_t *)k;
    switch(length) {
    case 12: c+=k[2]; b+=k[1]; a+=k[0]; break;
    case 11: c+=((uint32_t)k8[10])<<16; FALL_THROUGH;
    case 10: c+=((uint32_t)k8[9])<<8; FALL_THROUGH;
    case 9 : c+=k8[8]; FALL_THROUGH;
    case 8 : b+=k[1]; a+=k[0]; break;
    case 7 : b+=((uint32_t)k8[6])<<16; FALL_THROUGH;
    case 6 : b+=((uint32_t)k8[5])<<8; FALL_THROUGH;
    case 5 : b+=k8[4]; FALL_THROUGH;
    case 4 : a+=k[0]; break;
    case 3 : a+=((uint32_t)k8[2])<<16; FALL_THROUGH;
    case 2 : a+=((uint32_t)k8[1])<<8; FALL_THROUGH;
    case 1 : a+=k8[0]; break;
    case 0 : return c;
    }

#endif /* !valgrind */

  }
  else if (HASH_LITTLE_ENDIAN && ((u.i & 0x1) == 0)) {
    const uint16_t *k = (const uint16_t *)key;         /* read 16-bit chunks */
    const uint8_t *k8;

    /*--------------- all but last block: aligned reads and different mixing */
    while (length > 12) {
      a += k[0] + (((uint32_t)k[1])<<16);
      b += k[2] + (((uint32_t)k[3])<<16);
      c += k[4] + (((uint32_t)k[5])<<16);
      mix(a,b,c);
      length -= 12;
      k += 6;
    }

    /*----------------------------- handle the last (probably partial) block */
    k8 = (const uint8_t *)k;
    switch(length) {
    case 12: c+=k[4]+(((uint32_t)k[5])<<16);
      b+=k[2]+(((uint32_t)k[3])<<16);
      a+=k[0]+(((uint32_t)k[1])<<16);
      break;
    case 11: c+=((uint32_t)k8[10])<<16; FALL_THROUGH;
    case 10: c+=k[4];
      b+=k[2]+(((uint32_t)k[3])<<16);
      a+=k[0]+(((uint32_t)k[1])<<16);
      break;
    case 9 : c+=k8[8]; FALL_THROUGH;
    case 8 : b+=k[2]+(((uint32_t)k[3])<<16);
      a+=k[0]+(((uint32_t)k[1])<<16);
      break;
    case 7 : b+=((uint32_t)k8[6])<<16; FALL_THROUGH;
    case 6 : b+=k[2];
      a+=k[0]+(((uint32_t)k[1])<<16);
      break;
    case 5 : b+=k8[4]; FALL_THROUGH;
    case 4 : a+=k[0]+(((uint32_t)k[1])<<16);
      break;
    case 3 : a+=((uint32_t)k8[2])<<16; FALL_THROUGH;
    case 2 : a+=k[0];
      break;
    case 1 : a+=k8[0];
      break;
    case 0 : return c;                     /* zero length requires no mixing */
    }

  }
  else {                        /* need to read the key one byte at a time */
    const uint8_t *k = (const uint8_t *)key;

    /*--------------- all but the last block: affect some 32 bits of (a,b,c) */
    while (length > 12) {
      a += k[0];
      a += ((uint32_t)k[1])<<8;
      a += ((uint32_t)k[2])<<16;
      a += ((uint32_t)k[3])<<24;
      b += k[4];
      b += ((uint32_t)k[5])<<8;
      b += ((uint32_t)k[6])<<16;
      b += ((uint32_t)k[7])<<24;
      c += k[8];
      c += ((uint32_t)k[9])<<8;
      c += ((uint32_t)k[10])<<16;
      c += ((uint32_t)k[11])<<24;
      mix(a,b,c);
      length -= 12;
      k += 12;
    }

    /*-------------------------------- last block: affect all 32 bits of (c) */
    switch(length) {
    case 12: c+=((uint32_t)k[11])<<24; FALL_THROUGH;
    case 11: c+=((uint32_t)k[10])<<16; FALL_THROUGH;
    case 10: c+=((uint32_t)k[9])<<8; FALL_THROUGH;
    case 9 : c+=k[8]; FALL_THROUGH;
    case 8 : b+=((uint32_t)k[7])<<24; FALL_THROUGH;
    case 7 : b+=((uint32_t)k[6])<<16; FALL_THROUGH;
    case 6 : b+=((uint32_t)k[5])<<8; FALL_THROUGH;
    case 5 : b+=k[4]; FALL_THROUGH;
    case 4 : a+=((uint32_t)k[3])<<24; FALL_THROUGH;
    case 3 : a+=((uint32_t)k[2])<<16; FALL_THROUGH;
    case 2 : a+=((uint32_t)k[1])<<8; FALL_THROUGH;
    case 1 : a+=k[0];
      break;
    case 0 : return c;
    }
  }

  final(a,b,c);
  return c;
}

uint32_t _hashbig(const void *key,    /* The key */
                  size_t length)      /* Length of the key */
{
  uint32_t a,b,c;
  union { const void *ptr; size_t i; } u; /* to cast key to (size_t) happily */

  /* Set up the internal state */
  a = b = c = 0xdeadbeef + ((uint32_t)length) + hash_init_val;

  u.ptr = key;
  if (HASH_BIG_ENDIAN && ((u.i & 0x3) == 0)) {
    const uint32_t *k = (const uint32_t *)key;         /* read 32-bit chunks */

    /*------ all but last block: aligned reads and affect 32 bits of (a,b,c) */
    while (length > 12) {
      a += k[0];
      b += k[1];
      c += k[2];
      mix(a,b,c);
      length -= 12;
      k += 3;
    }

    /*----------------------------- handle the last (probably partial) block */
    /*
     * "k[2]<<8" actually reads beyond the end of the string, but
     * then shifts out the part it's not allowed to read.  Because the
     * string is aligned, the illegal read is in the same word as the
     * rest of the string.  Every machine with memory protection I've seen
     * does it on word boundaries, so is OK with this.  But VALGRIND will
     * still catch it and complain.  The masking trick does make the hash
     * noticably faster for short strings (like English words).
     */
#ifndef VALGRIND

    switch(length) {
    case 12: c+=k[2]; b+=k[1]; a+=k[0]; break;
    case 11: c+=k[2]&0xffffff00; b+=k[1]; a+=k[0]; break;
    case 10: c+=k[2]&0xffff0000; b+=k[1]; a+=k[0]; break;
    case 9 : c+=k[2]&0xff000000; b+=k[1]; a+=k[0]; break;
    case 8 : b+=k[1]; a+=k[0]; break;
    case 7 : b+=k[1]&0xffffff00; a+=k[0]; break;
    case 6 : b+=k[1]&0xffff0000; a+=k[0]; break;
    case 5 : b+=k[1]&0xff000000; a+=k[0]; break;
    case 4 : a+=k[0]; break;
    case 3 : a+=k[0]&0xffffff00; break;
    case 2 : a+=k[0]&0xffff0000; break;
    case 1 : a+=k[0]&0xff000000; break;
    case 0 : return c;              /* zero length strings require no mixing */
    }

#else  /* make valgrind happy */
    const uint8_t  *k8 = (const uint8_t *)k;
    switch(length) {
    case 12: c+=k[2]; b+=k[1]; a+=k[0]; break;
    case 11: c+=((uint32_t)k8[10])<<8; FALL_THROUGH;
    case 10: c+=((uint32_t)k8[9])<<16; FALL_THROUGH;
    case 9 : c+=((uint32_t)k8[8])<<24; FALL_THROUGH;
    case 8 : b+=k[1]; a+=k[0]; break;
    case 7 : b+=((uint32_t)k8[6])<<8; FALL_THROUGH;
    case 6 : b+=((uint32_t)k8[5])<<16; FALL_THROUGH;
    case 5 : b+=((uint32_t)k8[4])<<24; FALL_THROUGH;
    case 4 : a+=k[0]; break;
    case 3 : a+=((uint32_t)k8[2])<<8; FALL_THROUGH;
    case 2 : a+=((uint32_t)k8[1])<<16; FALL_THROUGH;
    case 1 : a+=((uint32_t)k8[0])<<24; break;
    case 0 : return c;
    }

#endif /* !VALGRIND */

  }
  else {                        /* need to read the key one byte at a time */
    const uint8_t *k = (const uint8_t *)key;

    /*--------------- all but the last block: affect some 32 bits of (a,b,c) */
    while (length > 12) {
      a += ((uint32_t)k[0])<<24;
      a += ((uint32_t)k[1])<<16;
      a += ((uint32_t)k[2])<<8;
      a += ((uint32_t)k[3]);
      b += ((uint32_t)k[4])<<24;
      b += ((uint32_t)k[5])<<16;
      b += ((uint32_t)k[6])<<8;
      b += ((uint32_t)k[7]);
      c += ((uint32_t)k[8])<<24;
      c += ((uint32_t)k[9])<<16;
      c += ((uint32_t)k[10])<<8;
      c += ((uint32_t)k[11]);
      mix(a,b,c);
      length -= 12;
      k += 12;
    }

    /*-------------------------------- last block: affect all 32 bits of (c) */
    switch(length) {
    case 12: c+=k[11]; FALL_THROUGH;
    case 11: c+=((uint32_t)k[10])<<8; FALL_THROUGH;
    case 10: c+=((uint32_t)k[9])<<16; FALL_THROUGH;
    case 9 : c+=((uint32_t)k[8])<<24; FALL_THROUGH;
    case 8 : b+=k[7]; FALL_THROUGH;
    case 7 : b+=((uint32_t)k[6])<<8; FALL_THROUGH;
    case 6 : b+=((uint32_t)k[5])<<16; FALL_THROUGH;
    case 5 : b+=((uint32_t)k[4])<<24; FALL_THROUGH;
    case 4 : a+=k[3]; FALL_THROUGH;
    case 3 : a+=((uint32_t)k[2])<<8; FALL_THROUGH;
    case 2 : a+=((uint32_t)k[1])<<16; FALL_THROUGH;
    case 1 : a+=((uint32_t)k[0])<<24;
      break;
    case 0 : return c;
    }
  }

  final(a,b,c);
  return c;
}

/*
 *Table of primes and multiplicative inverses.
 *
 * Note that these are not minimally reduced inverses.  Unlike when generating
 * code to divide by a constant, we want to be able to use the same algorithm
 * all the time.  All of these inverses (are implied to) have bit 32 set.
 *
 * For the record, here's the function that computed the table; it's a
 * vastly simplified version of the function of the same name from gcc.
 */

#if 0
static uint32_t ceil_log2 (uint32_t x) {
  int i;
  for (i = 31; i >= 0 ; --i)
    if (x > (1u << i))
      return i+1;
  abort ();
}

static uint32_t choose_multiplier (uint32_t d, uint32_t *mlp, uint8_t *shiftp) {
  unsigned long long mhigh;
  double nx;
  int lgup, post_shift;
  int pow, pow2;
  int n = 32, precision = 32;

  lgup = ceil_log2 (d);
  pow = n + lgup;
  pow2 = n + lgup - precision;

  nx = ldexp (1.0, pow) + ldexp (1.0, pow2);
  mhigh = nx / d;

  *shiftp = lgup - 1;
  *mlp = mhigh;
  return mhigh >> 32;
}
#endif

typeof(hash_primes[0]) hash_primes[30] = {
  {          7, 0x24924925, 0x9999999b,  2 },
  {         13, 0x3b13b13c, 0x745d1747,  3 },
  {         31, 0x08421085, 0x1a7b9612,  4 },
  {         61, 0x0c9714fc, 0x15b1e5f8,  5 },
  {        127, 0x02040811, 0x0624dd30,  6 },
  {        251, 0x05197f7e, 0x073260a5,  7 },
  {        509, 0x01824366, 0x02864fc8,  8 },
  {       1021, 0x00c0906d, 0x014191f7,  9 },
  {       2039, 0x0121456f, 0x0161e69e, 10 },
  {       4093, 0x00300902, 0x00501908, 11 },
  {       8191, 0x00080041, 0x00180241, 12 },
  {      16381, 0x000c0091, 0x00140191, 13 },
  {      32749, 0x002605a5, 0x002a06e6, 14 },
  {      65521, 0x000f00e2, 0x00110122, 15 },
  {     131071, 0x00008001, 0x00018003, 16 },
  {     262139, 0x00014002, 0x0001c004, 17 },
  {     524287, 0x00002001, 0x00006001, 18 },
  {    1048573, 0x00003001, 0x00005001, 19 },
  {    2097143, 0x00004801, 0x00005801, 20 },
  {    4194301, 0x00000c01, 0x00001401, 21 },
  {    8388593, 0x00001e01, 0x00002201, 22 },
  {   16777213, 0x00000301, 0x00000501, 23 },
  {   33554393, 0x00001381, 0x00001481, 24 },
  {   67108859, 0x00000141, 0x000001c1, 25 },
  {  134217689, 0x000004e1, 0x00000521, 26 },
  {  268435399, 0x00000391, 0x000003b1, 27 },
  {  536870909, 0x00000019, 0x00000029, 28 },
  { 1073741789, 0x0000008d, 0x00000095, 29 },
  { 2147483647, 0x00000003, 0x00000007, 30 },
  /* Avoid "decimal constant so large it is unsigned" for 4294967291.  */
  { 0xfffffffb, 0x00000006, 0x00000008, 31 }
};

/*
 * The following function returns an index into the above table of the
 * nearest prime number which is greater than N, and near a power of two.
 */
u32 hash_prime_index(u32 n) {
  u32 low = 0;
  u32 high = sizeof(hash_primes) / sizeof(hash_primes[0]);

  while (low != high) {
    u32 mid = low + (high - low) / 2;
    if (n > hash_primes[mid].prime)
      low = mid + 1;
    else
      high = mid;
  }

  /* If we've run out of primes, abort.  */
  if (n > hash_primes[low].prime) {
    perror("panic: out of highest allowable prime: 2147483647\n");
    exit(0);
  }

  return low;
}

inline static u32 MOD(u32 x, u32 y, u32 inv, u32 shift) {
  /*
   * The multiplicative inverses computed above are for 32-bit types, and
   * requires that we are able to compute a highpart multiply
   */
#ifdef UNSIGNED_64BIT_TYPE
  if (sizeof(u32) * CHAR_BIT <= 32) {
    u32 t1, t2, t3, t4, q, r;
    t1 = ((UNSIGNED_64BIT_TYPE)x * inv) >> 32;
    t2 = x - t1;
    t3 = t2 >> 1;
    t4 = t1 + t3;
    q  = t4 >> shift;
    r  = x - (q * y);
    return r;
  }
#endif
  /* Otherwise just use the native division routine */
  return x % y;
}

inline static u32 hash_mod(u32 h, typeof(&hash_primes[0]) p) {
  return 0 + MOD(h, p->prime, p->inv, p->shift);
}

inline static u32 hash_mod2(u32 h, typeof(&hash_primes[0]) p) {
  return 1 + MOD(h, p->prime - 2, p->inv_m2, p->shift);
}

#define EMPTY    0
#define OCCUPIED 1
#define ERASED   2

static_assert(EMPTY == 0, "");

/* This is used when hash value is already cached */
inline void *hashtab_qfind(struct hashtab_t *ht, void *k, u32 i) {
  assert(ht->table);
  typeof(&hash_primes[0]) p = hash_primes + ht->idx;
  for (u32 j = hash_mod(i, p), step = hash_mod2(i, p);;) {
    i8 *e = ht->table + j * (ht->esz + 1);
    switch (*e) {
    case EMPTY:
      return NULL;
    case OCCUPIED:
      if (ht->cmp(e + 1, k) == 0)
        return e + 1;
    }
    j += step;
    if (j >= p->prime)
      j -= p->prime;
  }
}

void *hashtab_find(struct hashtab_t *ht, void *k) {
  if (unlikely(ht->table == NULL))
    return NULL;
  return hashtab_qfind(ht, k, ht->hash(k));
}

static void *hashtab_insert2(struct hashtab_t *ht, void *k) {
  typeof(&hash_primes[0]) p = hash_primes + ht->idx;
  u32 i = ht->hash(k), j = hash_mod(i, p), step = hash_mod2(i, p);
  for (i8 *slot = NULL;;) {
    i8 *e = ht->table + j * (ht->esz + 1);
    switch (*e) {
    case EMPTY:
      if (slot == NULL) {
        slot = e;
        ++ ht->usz;
      }
      *slot = OCCUPIED;
      memcpy(slot + 1, k, ht->esz);
      ++ ht->sz;
      return slot + 1;
    case OCCUPIED:
      if (ht->cmp(e + 1, k) == 0)
        return NULL;
      break;
    default:
      assert(*e == ERASED);
      if (slot == NULL)
        slot = e;
      break;
    }
    j += step;
    if (j >= p->prime)
      j -= p->prime;
  }
}

static void hashtab_resize(struct hashtab_t *ht) {
  if (ht->table != NULL) {
    u32 osz = hash_primes[ht->idx].prime;
    void *ot = ht->table;
    ht->idx = hash_prime_index(ht->sz << 1);
    ht->table = CALLOC(hash_primes[ht->idx].prime, ht->esz + 1);
    ht->sz = 0;
    ht->usz = 0;
    for (i8 *e = ot; osz > 0; -- osz) {
      if (*e == OCCUPIED)
        hashtab_insert2(ht, e + 1);
      e += ht->esz + 1;
    }
    FREE(ot);
  }
  else {
    assert(ht->sz == 0);
    assert(ht->usz == 0);
    ht->idx = 0;
    ht->table = CALLOC(hash_primes[0].prime, ht->esz + 1);
  }
}

void *hashtab_insert(struct hashtab_t *ht, void *k) {
  if (ht->table == NULL || hashtab_need_magnify(ht->idx, ht->sz, ht->usz))
    hashtab_resize(ht);
  return hashtab_insert2(ht, k);
}

/*
 * return 0 on success; or non-zero under failure
 */
i32 hashtab_erase(struct hashtab_t *ht, void *k, void *wri) {
  if (unlikely(ht->table == NULL))
    return 1;
  if (hashtab_need_shrink(ht->idx, ht->sz, ht->usz))
    hashtab_resize(ht);
  typeof(&hash_primes[0]) p = hash_primes + ht->idx;
  for (u32 i = ht->hash(k), j = hash_mod(i, p), step = hash_mod2(i, p);;) {
    i8 *e = ht->table + j * (ht->esz + 1);
    switch (*e) {
    case EMPTY:
      return 1;
    case OCCUPIED:
      if (ht->cmp(e + 1, k) == 0) {
        /*
         * The hash table implementation is open addressing and using double
         * hashing to reduce collision.  Therefore a tombstone should be used
         * to mark deletion of elements.  This is also true for the table
         * implementation.
         */
        *e = ERASED;
        if (wri) memcpy(wri, e + 1, ht->esz);
        if (ht->free)
          ht->free(e + 1);
        -- ht->sz;
        return 0;
      }
#ifndef NDEBUG
      break;
    default:
      assert(*e == ERASED);
#endif
    }
    j += step;
    if (j >= p->prime)
      j -= p->prime;
  }
}

void hashtab_erase_item(struct hashtab_t *ht, void *k) {
  assert(*(i8 *)(k - 1) == OCCUPIED);
  *(i8 *)(k - 1) = ERASED;
  if (ht->free)
    ht->free(k);
  -- ht->sz;
}

void hashtab_init(struct hashtab_t *ht, size_t esz,
                  i32 (*cmp)(const void *, const void *),
                  u32 (*hash)(const void *),
                  void (*free)(void *),
                  u32 sz)
{
  ht->sz = 0;
  ht->usz = 0;
  ht->esz = esz;
  if (sz == 0) {
    ht->idx = 0;
    ht->table = NULL;
  }
  else {
    ht->idx = hash_prime_index(sz);
    ht->table = CALLOC(hash_primes[ht->idx].prime, ht->esz + 1);
  }
  ht->cmp = cmp;
  ht->hash = hash;
  ht->free = free;
}

void hashtab_kill(struct hashtab_t *ht) {
  assert(ht);
  if (ht->sz && ht->free) {
    i8 *e = ht->table;
    for (u32 i = hash_primes[ht->idx].prime; i > 0; -- i) {
      if (*e == OCCUPIED)
        ht->free(e + 1);
      e += ht->esz + 1;
    }
  }
  if (ht->table != NULL) {
    FREE(ht->table);
    ht->table = NULL;
  }
  ht->idx = 0;
  ht->sz = 0;
  ht->usz = 0;
}

void hashtab_clear(struct hashtab_t *ht) {
  assert(ht);
  if (ht->sz && ht->free) {
    i8 *e = ht->table;
    for (u32 i = hash_primes[ht->idx].prime; i > 0; -- i) {
      if (*e == OCCUPIED)
        ht->free(e + 1);
      e += ht->esz + 1;
    }
  }
  ht->sz = 0;
  ht->usz = 0;
  if (ht->table)
    memset(ht->table, 0, hash_primes[ht->idx].prime * (ht->esz + 1));
}

i32 hashtab_iterate
(struct hashtab_t *ht, i32 (*dof)(void *, void *), void *info)
{
  if (ht->sz) {
    i8 *e = ht->table;
    for (u32 i = hash_primes[ht->idx].prime; i > 0; -- i) {
      if (*e == OCCUPIED) {
        i32 j = dof(info, e + 1);
        if (j != 0)
          return j;
      }
      e += ht->esz + 1;
    }
  }
  return 0;
}

void hashtabx_init(struct hashtabx_t *ht, size_t esz,
                   i32 (*cmp)(const void *, const void *),
                   u32 (*hash)(const void *),
                   void (*free)(void *),
                   u32 sz)
{
  ht->sz = 0;
  ht->usz = 0;
  ht->esz = esz;
  if (sz == 0) {
    ht->idx = 0;
    ht->table = NULL;
  }
  else {
    ht->idx = hash_prime_index(sz);
    ht->table = CALLOC(hash_primes[ht->idx].prime,
                       ht->esz + 1 + 2 * sizeof(intptr_t));
  }
  ht->cmp = cmp;
  ht->hash = hash;
  ht->free = free;
}

void hashtabx_kill(struct hashtabx_t *ht) {
  assert(ht);
  if (ht->sz && ht->free) {
    i8 *e = ht->table;
    for (u32 i = hash_primes[ht->idx].prime; i > 0; -- i) {
      if (*e == OCCUPIED)
        ht->free(e + 1 + 2 * sizeof(intptr_t));
      e += ht->esz + 1 + 2 * sizeof(intptr_t);
    }
  }
  if (ht->table != NULL) {
    FREE(ht->table);
    ht->table = NULL;
  }
  ht->idx = 0;
  ht->sz = 0;
  ht->usz = 0;
}

void hashtabx_clear(struct hashtabx_t *ht) {
  assert(ht);
  if (ht->sz && ht->free) {
    i8 *e = ht->table;
    for (u32 i = hash_primes[ht->idx].prime; i > 0; -- i) {
      if (*e == OCCUPIED)
        ht->free(e + 1 + 2 * sizeof(intptr_t));
      e += ht->esz + 1 + 2 * sizeof(intptr_t);
    }
  }
  ht->sz = 0;
  ht->usz = 0;
  if (ht->table)
    memset(ht->table, 0,
           hash_primes[ht->idx].prime * (ht->esz + 1 + 2 * sizeof(intptr_t)));
}

i32 hashtabx_iterate
(struct hashtabx_t *ht, i32 (*dof)(void *, void *), void *info)
{
  if (ht->sz) {
    i8 *e = ht->table;
    for (u32 i = hash_primes[ht->idx].prime; i > 0; -- i) {
      if (*e == OCCUPIED) {
        i32 j = dof(info, e + 1 + 2 * sizeof(intptr_t));
        if (j != 0)
          return j;
      }
      e += ht->esz + 1 + 2 * sizeof(intptr_t);
    }
  }
  return 0;
}

void *hashtabx_find
(struct hashtabx_t *ht, void *k,
 i32 (*cond)(void *info, const void *), void *info)
{
  if (unlikely(ht->table == NULL))
    return NULL;
  typeof(&hash_primes[0]) p = hash_primes + ht->idx;
  for (u32 i = ht->hash(k), j = hash_mod(i, p), step = hash_mod2(i, p);;) {
    i8 *e = ht->table + j * (ht->esz + 1 + 2 * sizeof(intptr_t));
    switch (*e) {
    case EMPTY:
      return NULL;
    case OCCUPIED:
      if (ht->cmp(e + 1 + 2 * sizeof(intptr_t), k) == 0) {
        i32 m = cond ? cond(info, e + 1 + 2 * sizeof(intptr_t)) : 0;
        if (m == 0)
          return e + 1 + 2 * sizeof(intptr_t);
        if (m < 0)
          return NULL;
        for (i8 *f = e;;) { // along `next' direction
          intptr_t x = *cast(intptr_t *, f + 1 + sizeof(intptr_t));
          if (x == 0) {
            for (;;) { // along `prev' direction
              x = *cast(intptr_t *, e + 1);
              if (x == 0)
                return NULL;
              e += x;
              assert(*e == OCCUPIED);
              m = cond ? cond(info, e + 1 + 2 * sizeof(intptr_t)) : 0;
              if (m == 0)
                return e + 1 + 2 * sizeof(intptr_t);
              if (m < 0)
                return NULL;
            }
          }
          f += x;
          assert(*f == OCCUPIED);
          m = cond ? cond(info, f + 1 + 2 * sizeof(intptr_t)) : 0;
          if (m == 0)
            return f + 1 + 2 * sizeof(intptr_t);
          if (m < 0)
            return NULL;
        }
      }
    }
    j += step;
    if (j >= p->prime)
      j -= p->prime;
  }
}

static void *hashtabx_insert2
(struct hashtabx_t *ht, void *k,
 i32 (*cond)(void *info, const void *), void *info)
{
  typeof(&hash_primes[0]) p = hash_primes + ht->idx;
  u32 i = ht->hash(k), j = hash_mod(i, p), step = hash_mod2(i, p);
  bool pending = true;
  for (i8 *slot = NULL, *f = NULL;;) {
    i8 *e = ht->table + j * (ht->esz + 1 + 2 * sizeof(intptr_t));
    switch (*e) {
    case EMPTY:
      if (slot == NULL) {
        slot = e;
        ++ ht->usz;
      }
      *slot = OCCUPIED;
      memcpy(slot + 1 + 2 * sizeof(intptr_t), k, ht->esz);
      ++ ht->sz;
      if (f != NULL) {
        *cast(intptr_t *, slot + 1) = f - slot;
        *cast(intptr_t *, f + 1 + sizeof(intptr_t)) = slot - f;
      }
      else *cast(intptr_t *, slot + 1) = 0;
      *cast(intptr_t *, slot + 1 + sizeof(intptr_t)) = 0;
      return slot + 1 + 2 * sizeof(intptr_t);
    case OCCUPIED:
      if (ht->cmp(e + 1 + 2 * sizeof(intptr_t), k) == 0) {
        if (pending) {
          i32 k = cond ? cond(info, e + 1 + 2 * sizeof(intptr_t)) : 0;
          if (k < 0)
            return NULL;
          if (k == 0)
            pending = false;
        }
        f = e;
      }
      break;
    default:
      assert(*e == ERASED);
      if (slot == NULL)
        slot = e;
      break;
    }
    j += step;
    if (j >= p->prime)
      j -= p->prime;
  }
}

static void hashtabx_resize(struct hashtabx_t *ht) {
  if (ht->table != NULL) {
    u32 osz = hash_primes[ht->idx].prime;
    void *ot = ht->table;
    ht->idx = hash_prime_index(ht->sz << 1);
    ht->table = CALLOC(hash_primes[ht->idx].prime,
                       ht->esz + 1 + 2 * sizeof(intptr_t));
    ht->sz = 0;
    ht->usz = 0;
    for (i8 *e = ot; osz > 0; -- osz) {
      if (*e == OCCUPIED)
        hashtabx_insert2(ht, e + 1 + 2 * sizeof(intptr_t), NULL, NULL);
      e += ht->esz + 1 + 2 * sizeof(intptr_t);
    }
    FREE(ot);
  }
  else {
    assert(ht->sz == 0);
    assert(ht->usz == 0);
    ht->idx = 0;
    ht->table = CALLOC(hash_primes[0].prime,
                       ht->esz + 1 + 2 * sizeof(intptr_t));
  }
}

void *hashtabx_insert
(struct hashtabx_t *ht, void *k,
 i32 (*cond)(void *info, const void *), void *info)
{
  if (ht->table == NULL || hashtab_need_magnify(ht->idx, ht->sz, ht->usz))
    hashtabx_resize(ht);
  return hashtabx_insert2(ht, k, cond, info);
}

static void hashtabx_join(void *e) {
  void *prev = e + *(intptr_t *)(e + 1);
  void *next = e + *(intptr_t *)(e + 1 + sizeof(intptr_t));
  if (prev != e) {
    if (next != e) {
      *cast(intptr_t *, prev + 1 + sizeof(intptr_t)) = next - prev;
      *cast(intptr_t *, next + 1) = prev - next;
    }
    else *cast(intptr_t *, prev + 1 + sizeof(intptr_t)) = 0;
  }
  else if (next != e)
    *cast(intptr_t *, next + 1) = 0;
}

/*
 * return 0 on success; or non-zero under failure
 */
i32 hashtabx_erase
(struct hashtabx_t *ht, void *k, void *wri,
 i32 (*cond)(void *info, const void *), void *info)
{
  if (unlikely(ht->table == NULL))
    return 1;
  if (hashtab_need_shrink(ht->idx, ht->sz, ht->usz))
    hashtabx_resize(ht);
  typeof(&hash_primes[0]) p = hash_primes + ht->idx;
  for (u32 i = ht->hash(k), j = hash_mod(i, p), step = hash_mod2(i, p);;) {
    i8 *e = ht->table + j * (ht->esz + 1 + 2 * sizeof(intptr_t));
    switch (*e) {
    case EMPTY:
      return 1;
    case OCCUPIED:
      if (ht->cmp(e + 1 + 2 * sizeof(intptr_t), k) == 0) {
        i32 k = cond ? cond(info, e + 1 + 2 * sizeof(intptr_t)) : 0;
        if (k < 0)
          return 1;
        if (k == 0) {
          *e = ERASED;
          if (wri) memcpy(wri, e + 1 + 2 * sizeof(intptr_t), ht->esz);
          if (ht->free)
            ht->free(e + 1 + 2 * sizeof(intptr_t));
          -- ht->sz;
          hashtabx_join(e);
          return 0;
        }
      }
#ifndef NDEBUG
      break;
    default:
      assert(*e == ERASED);
#endif
    }
    j += step;
    if (j >= p->prime)
      j -= p->prime;
  }
}

void hashtabx_erase_item(struct hashtabx_t *ht, void *k) {
  assert(*(i8 *)(k - (1 + 2 * sizeof(intptr_t))) == OCCUPIED);
  *(i8 *)(k - (1 + 2 * sizeof(intptr_t))) = ERASED;
  if (ht->free)
    ht->free(k);
  -- ht->sz;
  hashtabx_join(k - (1 + 2 * sizeof(intptr_t)));
}

#undef ERASED
#undef OCCUPIED
#undef EMPTY
